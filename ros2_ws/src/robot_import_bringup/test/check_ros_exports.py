"""Integration check using actual exported bundles on an isolated local ROS domain."""
import argparse
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import selectors
import subprocess
import time
from zipfile import ZipFile

import rclpy
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetMotionPlan, GetStateValidity
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time

from robot_import_bringup.model_command import stop_process


REGISTRAR = ["ros2", "run", "robot_import_bringup", "robot-import-model"]


def ready(process):
    with selectors.DefaultSelector() as selector:
        selector.register(process.stdout, selectors.EVENT_READ)
        if not selector.select(80):
            raise AssertionError("No readiness message within 80 seconds")
        line = process.stdout.readline()
        assert line.startswith("ROBOT_IMPORT_READY "), (line, process.stdout.read())
        return json.loads(line.removeprefix("ROBOT_IMPORT_READY "))


def start(command):
    return subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, start_new_session=True)


def await_result(node, future, timeout=15):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    assert future.done() and future.result() is not None, "ROS request timed out"
    return future.result()


def observe(node, names, predicate):
    values = {}
    subscription = node.create_subscription(
        JointState, "/joint_states", lambda msg: values.update(zip(msg.name, msg.position)), 10)
    deadline = time.monotonic() + 8
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if set(values) == set(names) and predicate(values):
                return values
        raise AssertionError((names, values))
    finally:
        node.destroy_subscription(subscription)


def lookup(node, buffer, parent, child):
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        if buffer.can_transform(parent, child, Time()):
            return buffer.lookup_transform(parent, child, Time()).transform
        rclpy.spin_once(node, timeout_sec=.1)
    raise AssertionError(f"No TF: {parent} -> {child}")


def probe_motion(node, manifest, allow_collisions):
    specs = {f"joint_{name}": joint for name, joint in manifest["joints"].items()
             if joint["kind"] != "fixed"}
    listener = TransformListener((buffer := Buffer()), node)
    try:
        if not specs:
            assert not node.get_publishers_info_by_topic("/joint_states")
            return "static"
        observe(node, specs, lambda values: all(abs(value) < 1e-8 for value in values.values()))
        initial = {}
        for name, joint in specs.items():
            parent, child = joint["parent"], joint["child"]
            transform = lookup(node, buffer, parent, child).translation
            parent_pivot = manifest["joints"].get(parent, {}).get("pivot_mm", (0, 0, 0))
            expected = [(a - b) / 1000 for a, b in zip(joint["pivot_mm"], parent_pivot)]
            assert math.dist((transform.x, transform.y, transform.z), expected) < .0001
            initial[name] = expected
        validity = node.create_client(GetStateValidity, "/check_state_validity")
        assert validity.wait_for_service(timeout_sec=7)
        state = RobotState(joint_state=JointState(name=list(specs), position=[0.] * len(specs)))
        check = await_result(node, validity.call_async(GetStateValidity.Request(robot_state=state,
                                                                                group_name="robot")))
        if not check.valid:
            contacts = sorted({tuple(sorted((contact.contact_body_1, contact.contact_body_2)))
                               for contact in check.contacts})
            assert allow_collisions, contacts
            return {"collisions_at_zero": contacts}

        name, joint = next(iter(specs.items()))
        target = min(.1 if joint["kind"] == "revolute" else .008,
                     joint["upper"] * (1 if joint["kind"] == "revolute" else .001) * .5)
        if not target:
            target = max(-.1 if joint["kind"] == "revolute" else -.008,
                         joint["lower"] * (1 if joint["kind"] == "revolute" else .001) * .5)
        goals = {**dict.fromkeys(specs, 0.), name: target}
        plan = node.create_client(GetMotionPlan, "/plan_kinematic_path")
        assert plan.wait_for_service(timeout_sec=7)
        request = GetMotionPlan.Request()
        request.motion_plan_request.group_name = "robot"
        request.motion_plan_request.start_state = state
        request.motion_plan_request.num_planning_attempts = 2
        request.motion_plan_request.allowed_planning_time = 3.
        request.motion_plan_request.max_velocity_scaling_factor = .5
        request.motion_plan_request.max_acceleration_scaling_factor = .5
        request.motion_plan_request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=key, position=value, tolerance_above=1e-5,
                            tolerance_below=1e-5, weight=1.) for key, value in goals.items()])]
        motion = await_result(node, plan.call_async(request)).motion_plan_response
        assert motion.error_code.val == MoveItErrorCodes.SUCCESS, motion.error_code
        action = ActionClient(node, ExecuteTrajectory, "/execute_trajectory")
        assert action.wait_for_server(timeout_sec=7)
        goal = await_result(node, action.send_goal_async(ExecuteTrajectory.Goal(trajectory=motion.trajectory)))
        assert goal.accepted
        outcome = await_result(node, goal.get_result_async()).result
        assert outcome.error_code.val == MoveItErrorCodes.SUCCESS, outcome
        actual = observe(node, specs, lambda values: abs(values[name]-target) < .0001)
        transform = lookup(node, buffer, joint["parent"], joint["child"])
        if joint["kind"] == "prismatic":
            expected = [offset + target * direction for offset, direction in zip(initial[name], joint["axis"])]
            assert math.dist((transform.translation.x, transform.translation.y, transform.translation.z),
                             expected) < .0001
        else:
            assert abs(2 * math.acos(min(1., abs(transform.rotation.w))) - abs(target)) < .002
        return {"actual": actual, "target": target}
    finally:
        listener.unregister()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", default="126")
    parser.add_argument("--rviz", action="store_true")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("bundles", type=Path, nargs="+")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    os.environ.update(XDG_DATA_HOME=str(args.output.resolve()), ROS_DOMAIN_ID=args.domain,
                      ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    commands = args.output.resolve() / "RoboterImport/commands"
    os.environ["PYTHONPATH"] = str(commands) + os.pathsep + os.environ.get("PYTHONPATH", "")
    flags = ["--domain", args.domain] + ([] if args.rviz else ["--ohne-rviz"])
    rclpy.init()
    node = rclpy.create_node("robot_import_acceptance")
    names = []
    try:
        for index, bundle in enumerate(args.bundles):
            with ZipFile(bundle) as archive:
                manifest = json.loads(archive.read("model.json"))
                assert sha256(archive.read("source.step")).hexdigest() == manifest["source_sha256"]
            name = f"kursmodell_{index + 1}"
            started = time.monotonic()
            process = start(REGISTRAR + ["--bundle", str(bundle.resolve()), "--name", name, *flags])
            try:
                status = ready(process)
                seconds = time.monotonic() - started
                assert status["command"] == f"ros2 {name}.step"
                root = args.output / "RoboterImport"
                mesh_root = next((root / "revisions" / status["revision"] / "prefix/share").glob("kursmodell_*"))
                for mesh in (mesh_root / "meshes").glob("*.stl"):
                    with ZipFile(bundle) as archive:
                        portable = archive.read("meshes/" + mesh.name)
                        runtime = mesh.read_bytes()
                        assert runtime[:84] == portable[:84] and len(runtime) == len(portable)
                        assert all(runtime[offset+12:offset+50] == portable[offset+12:offset+50]
                                   for offset in range(84, len(runtime), 50))
                result = probe_motion(node, manifest, allow_collisions=True)
                print(json.dumps(dict(bundle=bundle.name, startup_s=round(seconds, 3),
                                      outcome=result, **status)), flush=True)
                names.append(name)
            finally:
                stop_process(process)
        for name in dict.fromkeys((names[0], names[-1])):
            process = start(["ros2", f"{name}.step", "--ansicht", *flags])
            try:
                assert ready(process)["command"] == f"ros2 {name}.step"
                print(f"Restart {name}.step OK", flush=True)
            finally:
                stop_process(process)
        if len(names) >= 2:
            a = start(["ros2", f"{names[0]}.step", "--ansicht", *flags])
            try:
                first_session = ready(a)
                same = start(["ros2", f"{names[0]}.step", "--ansicht", *flags])
                try:
                    assert ready(same)["session_id"] == first_session["session_id"]
                    assert same.wait(timeout=8) == 0
                finally:
                    stop_process(same)
                b = start(["ros2", f"{names[-1]}.step", "--ansicht", *flags])
                try:
                    assert ready(b)["session_id"] != first_session["session_id"]
                    assert a.wait(timeout=15) == 0
                    print(f"Live switch {names[0]}.step → {names[-1]}.step OK", flush=True)
                finally:
                    stop_process(b)
            finally:
                stop_process(a)
        bad = args.output / "invalid.zip"
        bad.write_bytes(b"corrupt")
        assert subprocess.run(REGISTRAR + ["--bundle", str(bad), "--name", names[0], *flags],
                              timeout=15).returncode == 1
        assert not (args.output / "RoboterImport/session.json").exists()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
