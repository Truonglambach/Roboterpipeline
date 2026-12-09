"""Check imported-axis recording, JSON/MCAP and isolated RViz playback."""
import argparse
import os
from pathlib import Path
import time
import tkinter as tk

import rclpy
import rosbag2_py
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState
from std_msgs.msg import Header

from robot_import_bringup.experiment_recording import Recording
from robot_import_bringup.recorder import ImportedRecorder, export_mcap
from robot_import_bringup.runtime import CONTROLLER


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("revision", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "RoboterImport/revisions").mkdir(parents=True)
    (args.output / "RoboterImport/revisions" / args.revision.name).symlink_to(args.revision)
    os.environ.update(XDG_DATA_HOME=str(args.output), ROS_DOMAIN_ID="143",
                      ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    root = tk.Tk()
    root.withdraw()
    rclpy.init()
    node = rclpy.create_node("imported_recorder_abnahme")
    recorder = ImportedRecorder(node, root, args.revision)
    names = list(recorder.axes)
    assert set(recorder.axes.values()) == {"mm", "°"}
    actual, desired = [0.08, .02, .006], [.10, .02, .007]
    state = node.create_publisher(JointState, "/joint_states", 10)
    reference = node.create_publisher(JointTrajectoryControllerState, f"/{CONTROLLER}/controller_state", 10)
    reference_msg = JointTrajectoryControllerState(joint_names=list(reversed(names)))
    reference_msg.reference.positions = list(reversed(desired))

    def publish():
        stamp = node.get_clock().now().to_msg()
        state.publish(JointState(header=Header(stamp=stamp),
                                 name=names, position=actual))
        reference_msg.header.stamp = stamp
        reference.publish(reference_msg)
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=.012)
        root.update()

    try:
        until = time.monotonic() + 8
        while not (recorder.measured and recorder.reference) and time.monotonic() < until:
            publish()
        recorder.start()
        for _ in range(8):
            publish()
            recorder.tick()
        recorder.stop()
        record = Recording.load(recorder.saved_path)
        payload = record.frames[-1]["payload"]
        assert payload["positions"] == dict(zip(names, actual)), payload
        assert payload["planned_positions"] == dict(zip(names, desired)), payload
        assert payload["joint_stamp_ns"] and payload["reference_stamp_ns"]
        target = args.output / "record.mcap"
        export_mcap(record, target)
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(target), storage_id="mcap"),
                    rosbag2_py.ConverterOptions("", ""))
        topics = set()
        while reader.has_next():
            topic, data, stamp, _ = reader.read_next_ext()
            topics.add(topic)
            if topic == "/joint_states":
                sample = deserialize_message(data, JointState)
                assert dict(zip(sample.name, sample.position)) == dict(zip(names, actual)) and stamp > 0
        assert topics == {"/joint_states", "/kurs/soll_gelenke", "/kurs/modell"}
        recorder.show_replay()
        assert recorder.replay is not None, recorder.notice
        for _ in range(30):
            recorder.replay.show(payload["positions"])
            rclpy.spin_once(node, timeout_sec=.07)
        assert recorder.replay.rviz.poll() is None and recorder.replay.rsp.poll() is None
        live = node.get_publishers_info_by_topic("/joint_states")
        assert len(live) == 1 and live[0].node_name == node.get_name(), live
        print(f"JSON frames={len(record.frames)}; MCAP topics={sorted(topics)}; independent RViz playback")
    finally:
        recorder.close()
        node.destroy_node()
        rclpy.try_shutdown()
        root.destroy()


if __name__ == "__main__":
    main()
