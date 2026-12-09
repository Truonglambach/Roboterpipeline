"""Relay a Wine importer request to the ROS installation on the Ubuntu host."""
import json
import os
from pathlib import Path
import subprocess
import sys


def windows_path(path):
    wine = os.environ.get("WINELOADER") or "wine"
    return Path(subprocess.check_output([wine, "winepath", "-u", path], text=True,
                                        timeout=15).rstrip("\r\n")).resolve(strict=True)


def write_result(directory, filename, data):
    temporary = directory / (filename + ".tmp")
    temporary.write_text(json.dumps(data), encoding="utf-8")
    temporary.replace(directory / filename)


def main():
    directory = windows_path(sys.argv[1])
    setup = Path(os.environ["ROBOT_IMPORT_ROS_SETUP"])
    output = []
    code = 1
    try:
        request = json.loads((directory / "request.json").read_text(encoding="utf-8"))
        args = ["bash", "--noprofile", "--norc", "-c",
                'setup=$1; shift; . "$setup" && exec ros2 run robot_import_bringup robot-import-model "$@"',
                "robot-import", str(setup)]
        if request["operation"] == "start":
            args += ["--bundle", str(windows_path(request["bundle"])), "--name", request["label"]]
            if request["update"]:
                args.append("--update")
        elif request["operation"] == "stop":
            args += ["--stop", "--session-id", request["session_id"]]
        else:
            raise ValueError("Unbekannter ROS-Aufruf.")
        with subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              text=True, errors="replace") as process:
            for line in process.stdout:
                if line.startswith("ROBOT_IMPORT_READY "):
                    if directory.exists():
                        write_result(directory, "ready.json",
                                     json.loads(line.removeprefix("ROBOT_IMPORT_READY ")))
                else:
                    output = (output + [line.strip()])[-4:]
            code = process.wait()
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as error:
        output.append(str(error))
    finally:
        if directory.exists():
            write_result(directory, "finished.json", dict(code=code, output=output))


if __name__ == "__main__":
    main()
