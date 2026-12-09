"""One ROS CLI extension shared by all exported model names."""
import argparse
from contextlib import contextmanager, ExitStack
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from uuid import uuid4
from zipfile import BadZipFile

from ros2cli.command import CommandExtension

from .registry import (activate, atomic_text, available_name, data_root, install, lock,
                       resolve)


def options(parser):
    parser.add_argument('--ansicht', action='store_true', help='Nur RViz mit Gelenkreglern.')
    parser.add_argument(
        '--ohne-rviz',
        action='store_true',
        help='Diagnose ohne grafische Sitzung.')
    parser.add_argument(
        '--domain',
        type=int,
        default=int(
            os.environ.get(
                'ROBOT_IMPORT_ROS_DOMAIN',
                '61')))


class ModelCommand(CommandExtension):
    """Startet das exportierte STEP-Robotermodell."""

    def add_arguments(self, parser, cli_name, *, argv=None):
        options(parser)

    def main(self, *, parser, args):
        return run(args, self.NAME.removesuffix('.step'))


def read_session(path):
    try:
        return json.loads(path.read_text())
    except FileNotFoundError:
        return {}


def request_stop(root, expected=None):
    state = root / 'session.json'
    with lock(root / 'session-state.lock'):
        info = read_session(state)
        if info and (expected is None or info['id'] == expected):
            atomic_text(root / 'stop-session', info['id'])


@contextmanager
def session(root, stem, revision, args):
    mutex = root / 'session.lock'
    state = root / 'session.json'
    stop_file = root / 'stop-session'
    deadline = time.monotonic() + 15
    while True:
        try:
            with lock(root / 'session-state.lock'):
                ownership = lock(mutex, blocking=False)
                ownership.__enter__()
                identifier = uuid4().hex
                try:
                    atomic_text(state, json.dumps({
                        'id': identifier, 'name': stem, 'revision': revision.name,
                        'domain': args.domain, 'view': args.ansicht,
                        'rviz': not args.ohne_rviz, 'ready': False,
                    }))
                except BaseException:
                    ownership.__exit__(*sys.exc_info())
                    raise
            break
        except BlockingIOError:
            info = read_session(state)
            same = (info.get('name') == stem and info.get('revision') == revision.name
                    and info.get('domain') == args.domain and info.get('view') == args.ansicht
                    and info.get('rviz') == (not args.ohne_rviz))
            if same and info.get('ready'):
                yield None
                return
            if info and not same:
                request_stop(root, info['id'])
            if time.monotonic() > deadline:
                raise RuntimeError('Die laufende Robotersitzung reagiert nicht.')
            time.sleep(.15)
    try:
        yield identifier
    finally:
        with lock(root / 'session-state.lock'):
            state.unlink(missing_ok=True)
            stop_file.unlink(missing_ok=True)
            ownership.__exit__(None, None, None)


def interrupted(_signum, _frame):
    raise KeyboardInterrupt


def stop_process(process):
    for sig, timeout in ((signal.SIGINT, 12), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        if process.poll() is not None:
            return
        try:
            if sig == signal.SIGINT:
                process.send_signal(sig)
            else:
                os.killpg(process.pid, sig)
            process.wait(timeout=timeout)
            return
        except ProcessLookupError:
            process.wait()
            return
        except subprocess.TimeoutExpired:
            continue
    raise RuntimeError('ROS-Launch konnte nicht beendet werden.')


def report_ready(stem, revision, log, session_id, diagnostics=None):
    pairs = (diagnostics or {}).get('collision_diagnostics', {}).get('colliding_link_pairs', [])
    info = {'command': f'ros2 {stem}.step', 'revision': revision.name, 'session_id': session_id,
            'log': str(log) if log else None, 'collisions_at_zero': pairs}
    print('ROBOT_IMPORT_READY ' + json.dumps(info, ensure_ascii=True), flush=True)


def verify_export(revision, diagnostics, log):
    """Only publish a new command after the simulator verifies its starting pose."""
    if diagnostics.get('profile') == 'view' and not diagnostics.get('joints'):
        return
    if diagnostics.get('profile') == 'view':
        raise RuntimeError('Bewegliche Modelle brauchen die MoveIt-Startprüfung. '
                           'Bitte ohne --ansicht exportieren.')
    check = diagnostics.get('collision_diagnostics', {})
    if check.get('status') != 'checked':
        raise RuntimeError(f'MoveIt konnte die CAD-Nullstellung nicht prüfen. Log: {log}')
    if check.get('zero_state_valid') is True:
        return
    labels = json.loads((revision / 'model.json').read_text())['bodies']
    pairs = ', '.join(f'{labels.get(a, a)} ↔ {labels.get(b, b)}'
                      for a, b in check.get('colliding_link_pairs', [])[:4])
    reason = f'Kollision in der CAD-Nullstellung · {pairs}.' if pairs else (
        'MoveIt hat die CAD-Nullstellung als ungültig gemeldet.')
    raise RuntimeError(f'{reason} Feste und bewegte Teile im Importer prüfen, '
                       f'insbesondere Flansch und Werkzeug. Log: {log}')


def watch(process, root, revision, stem, session_id, ready, log, registered):
    deadline = time.monotonic() + 70
    announced = False
    while True:
        if (root / 'stop-session').exists() and (root / 'stop-session').read_text() == session_id:
            return 0
        result = process.poll()
        if result is not None:
            if not announced or result:
                raise RuntimeError(f'ROS-Launch beendet (Code {result}). Log: {log}')
            return 0
        if not announced and ready.is_file():
            diagnostics = json.loads(ready.read_text())
            if not isinstance(diagnostics, dict):
                raise RuntimeError(f'Startprüfung lieferte keinen Modellzustand. Log: {log}')
            if registered is not None:
                verify_export(revision, diagnostics, log)
                with lock(root / 'registry.lock'):
                    activate(root, stem, revision)
                registered()
            with lock(root / 'session-state.lock'):
                state = root / 'session.json'
                info = read_session(state)
                atomic_text(state, json.dumps({**info, 'ready': True, 'log': str(log),
                                               'diagnostics': diagnostics}))
            announced = True
            report_ready(stem, revision, log, session_id, diagnostics)
        if not announced and time.monotonic() > deadline:
            raise RuntimeError(f'ROS-Start wurde nicht rechtzeitig bereit. Log: {log}')
        time.sleep(.15)


def launch(root, revision, stem, args, registered=None):
    if not 0 <= args.domain <= 232:
        raise ValueError('ROS-Domain muss zwischen 0 und 232 liegen.')
    if not args.ohne_rviz and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        raise ValueError('Keine grafische Sitzung für RViz verfügbar.')
    with session(root, stem, revision, args) as session_id:
        if session_id is None:
            info = read_session(root / 'session.json')
            if registered is not None:
                verify_export(revision, info['diagnostics'], info.get('log'))
                with lock(root / 'registry.lock'):
                    activate(root, stem, revision)
                registered()
            report_ready(stem, revision, info.get('log'), info.get('id'), info.get('diagnostics'))
            return 0
        logs = root / 'logs'
        logs.mkdir(exist_ok=True)
        log = logs / f'{stem}-{session_id}.log'
        ready = logs / f'{session_id}.ready'
        env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain),
                   ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                   ROS_LOG_DIR=str(logs / session_id),
                   AMENT_PREFIX_PATH=str(revision / 'prefix') + os.pathsep +
                   os.environ.get('AMENT_PREFIX_PATH', ''))
        cmd = ['ros2', 'launch', 'robot_import_bringup', 'imported_model.launch.py',
               f'model_dir:={revision}', f'model_name:={stem}', f'view_only:={
                   str(
                       args.ansicht).lower()}',
               f'rviz:={str(not args.ohne_rviz).lower()}', f'ready_file:={ready}']
        with log.open('wb') as stream:
            process = subprocess.Popen(cmd, env=env, stdout=stream, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            try:
                return watch(process, root, revision, stem, session_id, ready, log, registered)
            finally:
                stop_process(process)
                ready.unlink(missing_ok=True)


def run(args, stem=None):
    root = data_root()
    previous = signal.signal(signal.SIGTERM, interrupted)
    try:
        if getattr(args, 'stop', False):
            request_stop(root, args.session_id)
            return 0
        if stem is None:
            with ExitStack() as transaction:
                transaction.enter_context(lock(root / 'registration-flow.lock', blocking=False))
                with lock(root / 'registry.lock'):
                    revision = install(args.bundle, root)
                    stem = available_name(
                        root, args.name or args.bundle.stem, revision, args.update)
                result = launch(root, revision, stem, args, transaction.close)
            return result
        with lock(root / 'registry.lock'):
            revision = resolve(root, stem)
        return launch(root, revision, stem, args)
    except KeyboardInterrupt:
        return 130
    except BlockingIOError:
        print('Ein Modell wird gerade registriert oder wird noch ausgeführt.', file=sys.stderr)
        return 1
    except (OSError, ValueError, RuntimeError, BadZipFile, KeyError, TypeError,
            SyntaxError, AttributeError, OverflowError) as exc:
        print(f'ROS-Modell konnte nicht gestartet werden: {exc}', file=sys.stderr)
        return 1
    finally:
        signal.signal(signal.SIGTERM, previous)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--bundle', type=Path, help='Portables Roboter-Modellpaket.')
    source.add_argument('--stop', action='store_true', help='Laufende Importsitzung beenden.')
    parser.add_argument('--name')
    parser.add_argument('--session-id', help='Nur diese exakte Sitzung beenden.')
    parser.add_argument(
        '--update',
        action='store_true',
        help='Ein Modell derselben STEP ersetzen.')
    options(parser)
    return run(parser.parse_args())
