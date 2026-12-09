"""Start the full graphical ROS session from the two-axis Stäubli teaching workflow."""
import argparse
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import time
import tkinter as tk
from unittest.mock import patch
from zipfile import ZipFile

from app import Assistant, RosStartDialog
from check_course_steps import enter_axis, finish_job, select


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    os.environ.update(XDG_DATA_HOME=str(output), ROBOT_IMPORT_ROS_DOMAIN="137")
    project = Path(__file__).resolve().parents[2]
    source = project / "docs/lehre/Staeubli_Scara.stp"
    bundle = output / "Stäubli Modell.zip"
    root = tk.Tk()
    with TemporaryDirectory() as profile:
        app = Assistant(root, Path(profile))
        try:
            app.import_step(str(source))
            finish_job(app)
            app.learning_toggle.invoke()
            app.start_base()
            select(app, "1.1.1")
            for identifier, point in (("1.1.2", (0, 0, 325)),
                                      ("1.1.3", (110, .01171523, 345))):
                app.start_joint()
                app.tree.selection_set((identifier, "1.1.4") if identifier == "1.1.3" else identifier)
                root.update()
                app.guide_button.invoke()
                root.update()
                if not app.cad_reference:
                    app.measure_choice.current(next(i for i, (_, (pivot, _), _)
                                                    in enumerate(app.study_candidates)
                                                    if abs(pivot[0]-point[0]) < .02))
                    app.select_study_candidate()
                enter_axis(app, "Drehgelenk", point, (0, 0, 1))
                assert app.learning_checked, app.status.get()
                app.put(app.limits, (-100, 100, 25))
                app.save_joint_button.invoke()
            assert len(app.joints) == 2 and len(app.owners) == 9
            assert set(app.owners.values()) == {"base", "body_1", "body_2"}
            app.put(app.limits, (-105, 100, 25))
            with patch("app.messagebox.askyesno", return_value=False) as edits:
                app.ros_export_button.invoke()
                edits.assert_called_once()
            assert not app.job and not bundle.exists()
            app.load_joint()
            preview = []

            def choose_start_name():
                dialog = next(child for child in root.winfo_children() if isinstance(child, RosStartDialog))
                dialog.name.set("  ")
                preview.append((dialog.command.get(), dialog.continue_button.instate(["disabled"])))
                dialog.name.set("KR 16 Demo")
                preview.append((dialog.command.get(), dialog.continue_button.instate(["disabled"])))
                dialog.continue_button.invoke()

            with (patch.object(app, "select_collision_exceptions",
                               return_value=(("base", "body_1"), ("body_1", "body_2"))),
                  patch("app.filedialog.asksaveasfilename", return_value=str(bundle)),
                  patch("app.messagebox.showerror", side_effect=AssertionError)):
                started = time.monotonic()
                root.after(150, choose_start_name)
                app.ros_export_button.invoke()
                while app.job is not None and time.monotonic() - started < 85:
                    root.update()
                    time.sleep(.025)
                assert app.job is None, app.status.get()
            assert preview == [("", True), ("ros2 kr_16_demo.step", False)], preview
            assert "ros2 kr_16_demo.step" in app.status.get(), app.status.get()
            assert root.clipboard_get() == "ros2 kr_16_demo.step"
            print(f"{app.status.get()} ({time.monotonic()-started:.3f}s)", flush=True)
            with ZipFile(bundle) as archive:
                assert archive.read("source.step") == source.read_bytes()
                assert archive.testzip() is None

            # Give RViz, the axis panel and the session recorder a chance to initialize.
            time.sleep(2)
            app.ros_stop_button.invoke()
            finish_job(app)
            assert app.ros_session.wait(timeout=20) == 0
            assert not (output / "RoboterImport/session.json").exists()
            cli = subprocess.run(
                ["bash", "--noprofile", "--norc", "-c", 'source "$1" && exec ros2 kr_16_demo.step --help',
                 "robot-import", str(project / "ros2_ws/install/setup.bash")],
                capture_output=True, text=True, timeout=15, check=True,
            )
            assert "ros2 kr_16_demo.step" in cli.stdout, cli.stdout
            print("Der Startbefehl steht auch in einem neuen ROS-Terminal zur Verfügung.", flush=True)
        finally:
            app.close()


if __name__ == "__main__":
    main()
