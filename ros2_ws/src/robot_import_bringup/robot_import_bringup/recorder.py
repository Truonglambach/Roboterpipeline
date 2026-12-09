"""Use the existing experiment timeline with the exported model's joint metadata."""
import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import tkinter as tk
from tkinter import filedialog, ttk
from uuid import uuid4

import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import yaml

from .experiment_recording import Recording
from .recorder_window import RecorderWindow

from .model_command import stop_process
from .registry import data_root
from .runtime import CONTROLLER, load_configuration, rviz_configuration


def positions(names, values, axes):
    return {name: value for name, value in zip(names, values)
            if name in axes and math.isfinite(value)}


class ImportedRecorder:
    def __init__(self, node, root, revision, *, standalone=True):
        self.node, self.root, self.revision = node, root, revision
        config = load_configuration(revision, True)
        self.axes = {joint.get("name"): ("mm" if joint.get("type") == "prismatic" else "°")
                     for joint in config["robot"].findall("joint") if joint.get("type") != "fixed"}
        self.directory = data_root() / "recordings" / revision.name
        self.recording, self.saved_path = Recording(), None
        self.notice = "Bereit zur Aufnahme."
        self.auto = not standalone
        self.automatic_run = self.replay_requested = False
        self.supports_auto = not standalone
        self.replay = None
        self.measured, self.reference = {}, {}
        self.measured_time = self.reference_time = -math.inf
        self.measured_stamp = self.reference_stamp = None
        self.subscriptions = [
            node.create_subscription(JointState, "/joint_states", self.on_state, qos_profile_sensor_data),
            node.create_subscription(JointTrajectoryControllerState, f"/{CONTROLLER}/controller_state",
                                     self.on_reference, qos_profile_sensor_data)]
        self.view = None
        if standalone:
            self.show()
            self.view.window.protocol("WM_DELETE_WINDOW", root.quit)

    def show(self):
        if self.view is None or not self.view.window.winfo_exists():
            self.view = ImportedWindow(self)
        self.view.window.lift()

    def on_state(self, msg):
        self.measured = positions(msg.name, msg.position, self.axes)
        self.measured_time = time.monotonic()
        self.measured_stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec

    def on_reference(self, msg):
        self.reference = positions(msg.joint_names, msg.reference.positions, self.axes)
        self.reference_time = time.monotonic()
        self.reference_stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec

    def start(self, automatic=False):
        if self.recording.active:
            return
        if self.recording.frames and self.saved_path is None:
            self.persist()
            if self.saved_path is None:
                return
        self.recording, self.saved_path = Recording(), None
        now = time.monotonic()
        self.automatic_run = automatic
        self.recording.start(dict(mode="importierte Simulation", model_revision=self.revision.name,
                                  recorded_utc=datetime.now(timezone.utc).isoformat(),
                                  joint_units={axis: "m" if unit == "mm" else "rad"
                                               for axis, unit in self.axes.items()}), now)
        self.sample(now)
        self.notice = "Aufnahme läuft."

    def sample(self, now):
        actual = self.measured if now - self.measured_time < 1 else {}
        target = self.reference if now - self.reference_time < 1 else {}
        self.recording.sample(dict(positions=actual, planned_positions=target,
                                   joint_stamp_ns=self.measured_stamp if actual else None,
                                   reference_stamp_ns=self.reference_stamp if target else None), now)

    def finish_automatic(self):
        if self.automatic_run:
            self.stop()

    def stop(self):
        self.automatic_run = False
        if self.recording.active:
            now = time.monotonic()
            self.sample(now)
            self.recording.stop(now, "Aufnahme beendet")
            self.persist()

    def persist(self):
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            if self.saved_path is None:
                name = datetime.now(timezone.utc).strftime('versuch_%Y%m%d_%H%M%S_%f.json')
                destination = self.directory / name
            else:
                destination = self.saved_path
            self.recording.save(destination)
            self.saved_path = destination
            self.notice = 'Gespeichert: '+str(destination)
        except (OSError, ValueError) as error:
            self.notice = 'Aufnahme bleibt im Speicher; Speichern fehlgeschlagen: '+str(error)

    def tick(self):
        now = time.monotonic()
        if self.recording.active:
            self.sample(now)
        if self.view is not None and self.view.window.winfo_exists():
            self.view.tick(now)

    def show_replay(self):
        try:
            if self.replay and self.replay.revision.name != self.recording.metadata.get("model_revision"):
                self.replay.close()
                self.replay = None
            if self.replay and self.replay.rviz.poll() is not None:
                self.replay.close()
                self.replay = None
            if self.replay is None:
                from .registry import REVISION
                revision = self.recording.metadata.get("model_revision", "")
                if not REVISION.fullmatch(revision):
                    raise ValueError("Keine Modellrevision in der Aufnahme.")
                self.replay = Replay(self.node, data_root() / "revisions" / revision)
            self.show()
            self.view.draw(self.view.scale.get())
        except (OSError, ValueError, RuntimeError) as error:
            self.notice = f"3D-Wiedergabe: {error}"

    def close(self):
        try:
            self.stop()
        finally:
            if self.replay:
                self.replay.close()


class Replay:
    def __init__(self, node, revision):
        self.node, self.revision = node, revision
        namespace = "/kurswiedergabe_" + uuid4().hex[:12]
        self.publisher = node.create_publisher(JointState, namespace + "/joint_states", 10)
        self.temporary = tempfile.TemporaryDirectory(prefix="robot-import-replay-")
        self.rsp = self.rviz = None
        try:
            config = load_configuration(revision, True)
            self.names = {joint.get("name") for joint in config["robot"].findall("joint")
                          if joint.get("type") != "fixed"}
            self.env = dict(os.environ)
            self.env["AMENT_PREFIX_PATH"] = str(revision / "prefix") + ":" + self.env.get("AMENT_PREFIX_PATH", "")
            previous = os.environ.get("AMENT_PREFIX_PATH")
            os.environ["AMENT_PREFIX_PATH"] = self.env["AMENT_PREFIX_PATH"]
            try:
                view = rviz_configuration(config)
            finally:
                if previous is None:
                    os.environ.pop("AMENT_PREFIX_PATH", None)
                else:
                    os.environ["AMENT_PREFIX_PATH"] = previous
            view["Visualization Manager"]["Displays"][1]["Description Topic"]["Value"] = namespace + "/robot_description"
            directory = Path(self.temporary.name)
            rviz_file, params = directory / "replay.rviz", directory / "publisher.yaml"
            rviz_file.write_text(yaml.safe_dump(view))
            params.write_text(yaml.safe_dump({"/**": {"ros__parameters": {
                "robot_description": config["parameters"]["robot_description"]}}}))
            remaps = ["-r", f"/tf:={namespace}/tf", "-r", f"/tf_static:={namespace}/tf_static"]
            self.rsp = subprocess.Popen(
                ["ros2", "run", "robot_state_publisher", "robot_state_publisher", "--ros-args",
                 "--params-file", str(params), "-r", f"__ns:={namespace}", *remaps],
                env=self.env, start_new_session=True)
            self.rviz = subprocess.Popen(
                ["ros2", "run", "rviz2", "rviz2", "-d", str(rviz_file), "--ros-args",
                 "-r", f"__ns:={namespace}", *remaps], env=self.env, start_new_session=True)
        except Exception:
            self.close()
            raise

    def show(self, actual):
        msg = JointState()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name = sorted(self.names)
        msg.position = [actual.get(name, 0.) for name in msg.name]
        self.publisher.publish(msg)

    def close(self):
        self.node.destroy_publisher(self.publisher)
        for process in (self.rviz, self.rsp):
            if process:
                stop_process(process)
        self.temporary.cleanup()


def export_mcap(record, destination):
    import rosbag2_py
    from rclpy.serialization import serialize_message

    with tempfile.TemporaryDirectory(dir=destination.parent) as temp:
        path = Path(temp) / "aufnahme"
        writer = rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                    rosbag2_py.ConverterOptions("", ""))
        channels = (("positions", "/joint_states"), ("planned_positions", "/kurs/soll_gelenke"))
        for index, (_, topic) in enumerate(channels):
            writer.create_topic(rosbag2_py.TopicMetadata(
                id=index, name=topic, type="sensor_msgs/msg/JointState", serialization_format="cdr"))
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=2, name="/kurs/modell", type="std_msgs/msg/String", serialization_format="cdr"))
        base_ns = int(datetime.fromisoformat(record.metadata["recorded_utc"]).timestamp() * 10**9)
        writer.write("/kurs/modell", serialize_message(String(data=json.dumps(record.metadata))), base_ns)
        for frame in record.frames:
            stamp = base_ns + round(frame["t"] * 10**9)
            for key, topic in channels:
                values = frame["payload"].get(key, {})
                if values:
                    msg = JointState(name=list(values), position=list(values.values()))
                    source_key = "joint_stamp_ns" if key == "positions" else "reference_stamp_ns"
                    header = frame["payload"].get(source_key) or stamp
                    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(header, 10**9)
                    writer.write(topic, serialize_message(msg), stamp)
        writer.close()
        if destination.exists():
            raise ValueError("Der MCAP-Zielordner existiert bereits.")
        path.rename(destination)


class ImportedWindow(RecorderWindow):
    GRAPH_LABEL = "Achsen des Robotermodells · Drehung in °, Hub in mm."
    def __init__(self, recorder):
        self.ALLOW_AUTO = recorder.supports_auto
        super().__init__(recorder)
        ttk.Button(self.window, text="MCAP exportieren …", command=self.mcap).pack(pady=(0, 8))

    def mcap(self):
        def operation():
            record = self.recorder.recording
            if not record.frames:
                raise ValueError("Zuerst eine Aufnahme erstellen.")
            filename = filedialog.asksaveasfilename(parent=self.window, defaultextension=".mcap",
                                                   filetypes=[("MCAP-Archivordner", "*.mcap")])
            if filename:
                export_mcap(record, Path(filename))
                self.recorder.notice = f"MCAP-Aufnahme gespeichert: {filename}"
        self.file_operation(operation)

    def draw(self, elapsed):
        from itertools import cycle

        record = self.recorder.recording
        snapshot = record.snapshot_at(elapsed)
        metadata = record.metadata.get("joint_units")
        axes = ({name: "mm" if unit == "m" else "°" for name, unit in metadata.items()}
                if isinstance(metadata, dict) else self.recorder.axes)
        samples = record.frames[::max(1, len(record.frames)//600)]
        self.canvas.delete("all")
        width, height = max(100, self.canvas.winfo_width()), max(100, self.canvas.winfo_height())
        duration = max(.001, record.duration)
        present = [unit for unit in ("°", "mm") if unit in axes.values()]
        markers = ("positions", "planned_positions")

        def x(t):
            return 65 + (width - 72) * t / duration

        for index, unit in enumerate(present):
            names = [name for name in axes if axes[name] == unit]
            factor = 1000 if unit == "mm" else 180 / math.pi
            top = index * height / len(present)
            bottom = (index + 1) * height / len(present) - 7
            scale = [value * factor for frame in samples for key in markers
                     for value in positions(frame["payload"].get(key, {}).keys(),
                                            frame["payload"].get(key, {}).values(), names).values()]
            low, high = (min(scale), max(scale)) if scale else (-1, 1)
            margin = max((high - low) / 10, .01)
            low, high = low - margin, high + margin

            def y(value):
                return bottom - (bottom - top - 24) * (value - low) / (high - low)

            for value in (low, (low + high) / 2, high):
                self.canvas.create_line(65, y(value), width, y(value), fill="#d5dce4")
                self.canvas.create_text(4, y(value), text=f"{value:.2f} {unit}", anchor="w")
            for axis, (name, color) in enumerate(zip(names, cycle(self.COLORS))):
                self.canvas.create_text(68 + axis * 84, top + 8, text=name.removeprefix("joint_"),
                                        fill=color, anchor="w")
                for key, dash in zip(markers, (None, (4, 3))):
                    points = []
                    for frame in samples:
                        value = frame["payload"].get(key, {}).get(name)
                        if isinstance(value, (int, float)) and math.isfinite(value):
                            points.extend((x(frame["t"]), y(value * factor)))
                        elif points:
                            if len(points) >= 4:
                                self.canvas.create_line(*points, fill=color, dash=dash)
                            points = []
                    if len(points) >= 4:
                        self.canvas.create_line(*points, fill=color, dash=dash)
        self.canvas.create_line(x(elapsed), 20, x(elapsed), height, fill="#182d43")
        actual = snapshot["payload"].get("positions", {}) if snapshot else {}
        self.details.set(f"t = {elapsed:.2f} s · Durchgezogen Ist · Gestrichelt Soll")
        if (self.recorder.replay is not None and snapshot and
                self.recorder.replay.revision.name == record.metadata.get("model_revision")):
            self.recorder.replay.show(actual)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("revision", type=Path)
    args = parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    root = tk.Tk()
    root.withdraw()
    node = Node("kurs_versuchsrekorder")
    recorder = ImportedRecorder(node, root, args.revision)

    def update():
        deadline = time.monotonic() + .015
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0)
        recorder.tick()
        root.after(100, update)

    def stop(_signal, _frame):
        root.after_idle(root.quit)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    root.after(100, update)
    try:
        root.mainloop()
    finally:
        recorder.close()
        node.destroy_node()
        rclpy.try_shutdown()
        root.destroy()


if __name__ == "__main__":
    main()
