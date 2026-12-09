"""Run the Variant B test suite and record evidence in a new local run directory."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
import time


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def fingerprint(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def run(directory, name, command, cwd, timeout):
    log = directory / f"{name}.log"
    started = time.monotonic()
    with log.open("wb") as stream:
        stream.write((json.dumps(command, ensure_ascii=False) + "\n\n").encode("utf-8"))
        stream.flush()
        try:
            result = subprocess.run(command, cwd=cwd, stdout=stream, stderr=subprocess.STDOUT,
                                    timeout=timeout, check=False)
            exit_code = result.returncode
        except subprocess.TimeoutExpired:
            exit_code = 124
            stream.write(f"\nTimeout after {timeout} seconds\n".encode())
        except OSError as error:
            exit_code = 2
            stream.write(f"\nCould not start: {error}\n".encode("utf-8"))
    return dict(command=command, exit_code=exit_code, seconds=round(time.monotonic()-started, 3),
                log=log.name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--label", default=None, help="E.g. wine, windows-native or linux")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "local/variant-b/test-runs")
    args = parser.parse_args()
    target = args.output_dir.resolve()
    target.mkdir(parents=True, exist_ok=True)
    clock = datetime.now(timezone.utc)
    directory = target / f"{clock:%Y%m%dT%H%M%S}-{clock.microsecond:06d}-{os.getpid()}"
    directory.mkdir()
    report = {
        "started_utc": clock.isoformat(),
        "environment": args.label or platform.system(),
        "platform": platform.platform(),
        "python": platform.python_version(),
        "source_sha256": {file.name: fingerprint(file) for file in sorted(HERE.glob("*.py"))},
        "windows_exe": "Not run. This suite uses the source application's Python entry points.",
        "checks": {},
    }
    checks = report["checks"]
    tests = [sys.executable, str(HERE / "test_workflow.py"), "--verbose", "--durations", "0"]
    checks["workflow"] = run(directory, "workflow", tests, ROOT, 180)
    report["exit_code"] = 0 if all(check["exit_code"] == 0 for check in checks.values()) else 1
    (directory / "summary.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                                            encoding="utf-8")
    for name, result in checks.items():
        print(f"{name}: exit {result['exit_code']}, {result['seconds']} s")
    print(directory)
    return report["exit_code"]


if __name__ == "__main__":
    raise SystemExit(main())
