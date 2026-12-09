"""Start the installed ROS import backend from the standalone application."""
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
from threading import Lock, Thread
import unicodedata


def backend():
    if sys.platform == "win32":
        distro = os.environ.get("ROBOT_IMPORT_WSL_DISTRO", "RoboterImport")
        wsl = shutil.which("wsl.exe")
        if wsl:
            return [wsl, "--distribution", distro, "--exec"], [
                "bash", "-lc",
                'cfg="${XDG_CONFIG_HOME:-$HOME/.config}/roboter-import/ros-setup"; '
                'setup="$ROBOT_IMPORT_ROS_SETUP"; '
                'if [ -z "$setup" ] && [ -r "$cfg" ]; then IFS= read -r setup < "$cfg"; fi; '
                'if [ -n "$setup" ]; then . "$setup" || exit; fi; '
                'exec ros2 run robot_import_bringup robot-import-model "$@"',
                "robot-import",
            ]
        return [], []
    configured = os.environ.get("ROBOT_IMPORT_ROS_SETUP")
    setup_file = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config") / "roboter-import/ros-setup"
    if not configured and setup_file.is_file():
        configured = setup_file.read_text().strip()
    setup = Path(configured) if configured else Path(__file__).resolve().parents[2] / "ros2_ws/install/setup.bash"
    if setup.is_file():
        return [], ["bash", "--noprofile", "--norc", "-c",
                    'setup=$1; shift; . "$setup" && exec ros2 run robot_import_bringup robot-import-model "$@"',
                    "robot-import", str(setup)]
    if not configured and shutil.which("ros2"):
        return [], ["ros2", "run", "robot_import_bringup", "robot-import-model"]
    return [], []


def suggested_name(filename):
    return Path(filename).stem


def command_stem(label):
    """Prepare a CLI name using the portable model registry's naming rules."""
    ascii_label = unicodedata.normalize("NFKD", label.strip().lower()).encode("ascii", "ignore").decode()
    ascii_label = re.sub(r"\.(step|stp)$", "", ascii_label)
    stem = re.sub(r"[^a-z0-9]+", "_", ascii_label).strip("_")
    if not stem or not stem[0].isalpha():
        stem = "modell_" + stem
    return stem[:63].rstrip("_")


class WineSession:
    """Track a Linux backend request via its files on the shared Wine drive."""

    def __init__(self, bridge, request):
        self.temporary = TemporaryDirectory(prefix="robot-import-ros-")
        self.directory = Path(self.temporary.name)
        self.result = None
        self.lock = Lock()
        (self.directory / "request.json").write_text(json.dumps(request), encoding="utf-8")
        try:
            subprocess.run(["start.exe", "/unix", bridge, str(self.directory)],
                           check=True, timeout=15,
                           creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        except BaseException:
            self.temporary.cleanup()
            raise

    def poll(self):
        with self.lock:
            if self.result is None:
                finished = self.directory / "finished.json"
                if finished.is_file():
                    self.result = json.loads(finished.read_text(encoding="utf-8"))
                    self.temporary.cleanup()
            return None if self.result is None else self.result["code"]

    def wait(self, timeout=None):
        deadline = float("inf") if timeout is None else time.monotonic() + timeout
        while self.poll() is None:
            if time.monotonic() >= deadline:
                raise TimeoutError("Die Wine-Verbindung zu ROS 2 antwortet nicht.")
            time.sleep(.15)
        return self.result["code"]

    def ready(self):
        deadline = time.monotonic() + 95
        ready = self.directory / "ready.json"
        while time.monotonic() < deadline:
            if ready.is_file():
                info = json.loads(ready.read_text(encoding="utf-8"))
                Thread(target=self.wait, daemon=True).start()
                return info
            if self.poll() is not None:
                raise RuntimeError("\n".join(self.result["output"]) or "ROS 2 wurde vorzeitig beendet.")
            time.sleep(.15)
        self.temporary.cleanup()
        raise TimeoutError("Das Ubuntu-ROS-Backend meldet keinen Startstatus.")


def wine_bridge():
    return os.environ.get("ROBOT_IMPORT_WINE_BRIDGE") if sys.platform == "win32" else None


def stop(session_id):
    if bridge := wine_bridge():
        session = WineSession(bridge, dict(operation="stop", session_id=session_id))
        if session.wait(timeout=20):
            raise RuntimeError("\n".join(session.result["output"]))
        return
    wrapper, command = backend()
    if not command:
        raise RuntimeError("Das ROS-Backend ist nicht verfügbar.")
    result = subprocess.run(wrapper + command + ["--stop", "--session-id", session_id],
                            capture_output=True, timeout=20,
                            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    if result.returncode:
        raise RuntimeError(result.stderr.decode("utf-8", "replace").strip())


def start(bundle, label, update=False):
    if bridge := wine_bridge():
        try:
            session = WineSession(bridge, dict(operation="start", bundle=str(bundle),
                                               label=label, update=update))
            return session, session.ready()
        except (OSError, RuntimeError, subprocess.SubprocessError) as error:
            raise RuntimeError(f"{error}\nModellpaket gespeichert unter: {bundle}") from error
    wrapper, command = backend()
    if not command:
        hint = (" Unter Wine Roboter-Import über start-wine.sh öffnen. Unter Windows wird das WSL2-Kursbackend benötigt."
                if sys.platform == "win32" else " Unter Ubuntu Roboter-Import über start_robot_import.sh öffnen.")
        raise RuntimeError(f"ROS-Backend fehlt.{hint}\nModellpaket gespeichert unter: {bundle}")
    env = os.environ.copy()
    creation_flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    if sys.platform == "win32":
        # Convert the actual ZIP path inside the same registered distribution.
        conversion = subprocess.run(wrapper + ["wslpath", "-a", "-u", str(bundle)],
                                    capture_output=True, timeout=20, creationflags=creation_flags)
        if conversion.returncode:
            raise RuntimeError(f"WSL-Kursdistribution fehlt oder Datei nicht erreichbar. ZIP: {bundle}")
        bundle_path = conversion.stdout.decode("utf-8").strip()
        if not bundle_path.startswith("/"):
            raise RuntimeError(f"WSL lieferte keinen gültigen Modellpfad. ZIP: {bundle}")
    else:
        bundle_path = str(bundle)
        if getattr(sys, "frozen", False) or "APPIMAGE" in env:
            for name in ("PYTHONHOME", "PYTHONPATH", "QT_PLUGIN_PATH", "QML2_IMPORT_PATH", "LD_LIBRARY_PATH"):
                env.pop(name, None)
    args = wrapper + command + ["--bundle", bundle_path, "--name", label]
    if update:
        args.append("--update")
    process = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               env=env, text=True, encoding="utf-8", errors="replace", creationflags=creation_flags)
    messages = []
    try:
        for line in process.stdout:
            if line.startswith("ROBOT_IMPORT_READY "):
                info = json.loads(line.removeprefix("ROBOT_IMPORT_READY "))
                if re.fullmatch(r"ros2 [a-z][a-z0-9_]*\.step", info["command"]):
                    Thread(target=process.wait, daemon=True).start()
                    return process, info
            messages.append(line.rstrip().replace("\x00", ""))
        process.wait()
    except Exception:
        process.terminate()
        raise
    finally:
        process.stdout.close()
    raise RuntimeError("\n".join(messages[-4:] + [f"Modellpaket gespeichert unter: {bundle}"]))
