"""Drive the course GUI against a real mock ROS/MoveIt session."""
import argparse
import math
import os
from pathlib import Path
import selectors
import subprocess
from tempfile import TemporaryDirectory
import time
import tkinter as tk

from moveit_msgs.msg import DisplayRobotState
import rclpy

from robot_import_bringup.axis_control import Axes, closest_equivalent_angle, seconds
from robot_import_bringup.model_command import stop_process
from robot_import_bringup.recorder import ImportedRecorder
from robot_import_bringup.registry import activate, data_root, install
from robot_import_bringup.runtime import load_configuration


def until(root, check, message, timeout=20):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        root.update()
        if check():
            return
        time.sleep(.025)
    raise AssertionError(message())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bundle', type=Path)
    parser.add_argument('--domain', default='149')
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--expect-collision', action='store_true')
    modes.add_argument('--exercise-equivalent', action='store_true')
    args = parser.parse_args()
    with TemporaryDirectory(prefix='operator-gui-') as directory:
        os.environ.update(XDG_DATA_HOME=directory, ROS_DOMAIN_ID=args.domain,
                          ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        commands = data_root() / 'commands'
        os.environ['PYTHONPATH'] = str(commands) + os.pathsep + os.environ.get('PYTHONPATH', '')
        if args.expect_collision:
            # Previously registered exports still open and explain why planning is blocked.
            activate(data_root(), 'gui_test', install(args.bundle.resolve(), data_root()))
            command = ['ros2', 'gui_test.step']
        else:
            command = ['ros2', 'run', 'robot_import_bringup', 'robot-import-model',
                       '--bundle', str(args.bundle.resolve()), '--name', 'gui_test']
        backend = subprocess.Popen(command + ['--domain', args.domain, '--ohne-rviz'],
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                   text=True, start_new_session=True)
        try:
            with selectors.DefaultSelector() as selector:
                selector.register(backend.stdout, selectors.EVENT_READ)
                assert selector.select(72), 'Backend did not reach readiness'
                line = backend.stdout.readline()
                assert line.startswith('ROBOT_IMPORT_READY '), (line, backend.stdout.read())
            revision = next((data_root() / 'revisions').iterdir())
            rclpy.init()
            root = tk.Tk()
            node = rclpy.create_node('operator_gui_test')
            recorder = ImportedRecorder(node, root, revision, standalone=False)
            gui = Axes(root, node, load_configuration(revision, True), 'SCARA', recorder)
            root.after(25, gui.update)
            try:
                if args.expect_collision:
                    exercise_collision(root, gui)
                elif args.exercise_equivalent:
                    exercise_equivalent(root, gui)
                else:
                    exercise(root, gui)
            finally:
                gui.cancel()
                recorder.close()
                node.destroy_node()
                rclpy.try_shutdown()
                root.destroy()
        finally:
            stop_process(backend)


def exercise_collision(root, gui):
    status = gui.status.get
    until(root, lambda: gui.plan_button.instate(['!disabled']) and gui.feedback_seen, status)
    next(iter(gui.axes.values())).entry.set('7,5')
    gui.plan_button.invoke()
    until(root, lambda: gui.operation is None, status)
    assert 'Ausgangsstellung kollidiert' in status() and 'Sockel ↔ Körper 2' in status(), status()
    assert 'Flansch' in status() and '99999' not in status(), status()
    assert not gui.table.get_children() and gui.execute_button.instate(['disabled'])
    print(status(), flush=True)


def exercise_equivalent(root, gui):
    status = gui.status.get
    assert math.isclose(closest_equivalent_angle(math.radians(255), 0., -math.tau, math.tau),
                        math.radians(-105))
    assert math.isclose(closest_equivalent_angle(.5, 0., -.8, .8), .5)
    assert math.isclose(closest_equivalent_angle(0., 0., 0., math.tau), 0.)
    until(root, lambda: gui.plan_button.instate(['!disabled']) and gui.feedback_seen, status)
    first, second = gui.axes.values()
    first.entry.set('180')
    second.entry.set('44.656489')
    gui.plan_button.invoke()
    until(root, lambda: gui.operation is None, status)
    assert 'Zielstellung kollidiert' in status() and gui.trajectory is None, status()
    print('Blocked A1 = 180° with the collision check.', flush=True)

    first.entry.set('255')
    gui.allow_equivalent.set(False)
    gui.plan_button.invoke()
    until(root, lambda: gui.operation is None, status)
    assert gui.trajectory is None and 'keinen kollisionsfreien Weg' in status(), status()
    print('The original 255° joint route was rejected in exact-angle mode.', flush=True)

    gui.allow_equivalent.set(True)
    gui.plan_button.invoke()
    until(root, lambda: gui.trajectory is not None, status)
    assert first.entry.get() == '255' and '255° → -105°' in gui.path_note.get()
    series = gui.trajectory.joint_trajectory
    endpoint = dict(zip(series.joint_names, series.points[-1].positions))
    assert math.isclose(math.degrees(endpoint[first.name]), -105., abs_tol=.003)
    assert math.isclose(math.degrees(endpoint[second.name]), 44.656489, abs_tol=.003)
    assert abs(gui.actual[first.name]) < 1e-4
    duration = seconds(series.points[-1])
    print(f'Collision-checked equivalent plan at original 20% scaling: {duration:.1f} s.',
          flush=True)

    gui.execute_button.invoke()
    until(root, lambda: status() == 'Virtuelle Ausführung abgeschlossen.', status,
          timeout=duration + 25)
    assert all(abs(gui.actual[name] - value) < .001 for name, value in endpoint.items())
    print('Virtual execution reached both equivalent final axes at the requested scaling.',
          flush=True)


def exercise(root, gui):
    status = gui.status.get
    until(root, lambda: gui.plan_button.instate(['!disabled']) and gui.feedback_seen, status)
    assert gui.execute_button.instate(['disabled'])
    axis = next(iter(gui.axes.values()))
    seen = []
    subscribed = gui.node.create_subscription(
        DisplayRobotState, '/kurs/goal_preview', seen.append, 2)
    until(root, lambda: gui.preview.get_subscription_count()
          > 0, lambda: 'RViz goal topic not discovered')
    axis.entry.set('99999')
    gui.plan_button.invoke()
    assert 'zwischen' in status() and gui.trajectory is None
    target = min(7.5, axis.upper / 2)
    assert target > 1
    axis.entry.set(str(target).replace('.', ','))
    until(root, lambda: seen and not seen[-1].hide, status)
    assert abs(seen[-1].state.joint_state.position[0] * axis.factor - target) < .001
    gui.show_target.set(False)
    gui.schedule_preview()
    until(root, lambda: seen[-1].hide, status)
    gui.show_target.set(True)
    gui.node.destroy_subscription(subscribed)
    gui.plan_button.invoke()
    until(root, lambda: gui.trajectory is not None, status)
    assert gui.execute_button.instate(['!disabled'])
    assert 'Tempo und Beschleunigung' in gui.detail.get()
    assert len(gui.table.get_children()) > 1
    assert abs(gui.actual[axis.name]) < 1e-4, 'Planning must not move the robot'
    axis.entry.set('5')
    assert gui.execute_button.instate(['disabled']) and not gui.table.get_children()
    axis.entry.set(str(target))

    gui.recorder.show()
    assert gui.recorder.view.window.winfo_exists()
    gui.recorder.view.start()
    gui.plan_button.invoke()
    until(root, lambda: gui.execute_button.instate(['!disabled']), status)
    gui.execute_button.invoke()
    until(root, lambda: status() == 'Virtuelle Ausführung abgeschlossen.', status)
    until(root, lambda: abs(gui.actual[axis.name] * axis.factor - target) < .02, status)
    gui.recorder.stop()
    assert gui.recorder.saved_path.is_file()
    assert any(frame['payload']['planned_positions'] for frame in gui.recorder.recording.frames)
    gui.recorder.view.window.destroy()
    gui.recorder.show()
    assert gui.recorder.view.window.winfo_exists()
    assert 'Nächstgelegener Wegpunkt' in gui.progress.get()
    gui.current_button.invoke()
    assert abs(float(axis.entry.get()) - target) < .02

    manual_file = gui.recorder.saved_path
    gui.reset_button.invoke()
    until(root, lambda: gui.operation is None and abs(gui.actual[axis.name]) < 1e-4,
          status, timeout=30)
    assert status() == 'Virtuelle Ausführung abgeschlossen.'
    assert gui.recorder.saved_path != manual_file and gui.recorder.saved_path.is_file()

    gui.scaling[0].set(1)
    gui.scaling[1].set(1)
    axis.entry.set(str(min(30, axis.upper / 2)))
    gui.plan_button.invoke()
    until(root, lambda: gui.execute_button.instate(['!disabled']), status)
    gui.execute_button.invoke()
    until(root, lambda: gui.goal is not None or not gui.operation, status)
    assert gui.operation == 'execute'
    gui.cancel_button.invoke()
    until(root, lambda: gui.operation is None, status)
    assert status() == 'Auftrag beendet.'
    assert gui.execute_button.instate(['disabled'])
    print('Limits, decimal comma, RViz target, plan invalidation, execute, live axes, '
          'manual and automatic recorder, waypoint details, home and cancel: OK', flush=True)


if __name__ == '__main__':
    main()
