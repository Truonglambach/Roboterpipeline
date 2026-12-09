"""Data-only imported model configuration and bounded ROS readiness probe.

Acceleration defaults are software simulation settings (rad/s² and m/s²),
not measured hardware limits. Position-only mock control retains URDF effort=0;
no effort command, physical dynamics, or automatic collision exclusions are used.
"""

import argparse
import json
import math
from pathlib import Path
import struct
import time
import xml.etree.ElementTree as ET



CONTROLLER = 'imported_model_controller'


def load_configuration(model_dir, view_only=False):
    """Return model-derived parameters without changing installed model data."""
    directory = Path(model_dir)
    if not directory.is_absolute() or not directory.is_dir():
        raise ValueError('model_dir must be an absolute existing directory')
    robot = ET.parse(directory / 'robot.urdf').getroot()
    semantic = ET.parse(directory / 'robot.srdf').getroot()
    if robot.tag != 'robot' or semantic.tag != 'robot' or (
            robot.get('name') != semantic.get('name')):
        raise ValueError('URDF and SRDF must describe the same robot')
    # Model archives are data. Never load a supplied hardware plugin.
    if robot.find('ros2_control') is not None or robot.find('.//gazebo') is not None:
        raise ValueError('Runtime model must not contain hardware or simulator plugins')
    links = [link.get('name') for link in robot.findall('link')]
    joints = robot.findall('joint')
    if not links or None in links or len(set(links)) != len(links):
        raise ValueError('URDF links must have unique nonempty names')
    by_child = {}
    names = set()
    moving = []
    limits = {}
    for joint in joints:
        name, kind = joint.get('name'), joint.get('type')
        parent, child = joint.find('parent'), joint.find('child')
        if (not name or name in names or parent is None or child is None or
                parent.get('link') not in links or child.get('link') not in links or
                child.get('link') in by_child):
            raise ValueError('Invalid or duplicate URDF joint: ' + str(name))
        names.add(name)
        by_child[child.get('link')] = joint
        if kind == 'fixed':
            continue
        if kind not in {'revolute', 'prismatic', 'continuous'} or joint.find('mimic') is not None:
            raise ValueError('Unsupported imported joint: ' + name)
        limit = joint.find('limit')
        if limit is None:
            raise ValueError('Missing velocity limit: ' + name)
        velocity = float(limit.get('velocity', 'nan'))
        item = {'has_velocity_limits': True, 'max_velocity': velocity,
                'has_acceleration_limits': True,
                'max_acceleration': 0.1 if kind == 'prismatic' else 1.0}
        if kind != 'continuous':
            lower, upper = (float(limit.get(key, 'nan')) for key in ('lower', 'upper'))
            if not (math.isfinite(lower) and math.isfinite(upper) and lower < upper
                    and lower <= 0 <= upper):
                raise ValueError('Joint limits must contain CAD zero: ' + name)
            item.update(has_position_limits=True, min_position=lower, max_position=upper)
        if not math.isfinite(velocity) or velocity <= 0:
            raise ValueError('Velocity must be finite and positive: ' + name)
        moving.append(name)
        limits[name] = item
    roots = set(links) - set(by_child)
    if len(roots) != 1:
        raise ValueError('URDF must contain exactly one root link')
    root = roots.pop()
    for link in links:
        visited = set()
        cursor = link
        while cursor != root:
            if cursor in visited or cursor not in by_child:
                raise ValueError('Disconnected or cyclic URDF tree')
            visited.add(cursor)
            cursor = by_child[cursor].find('parent').get('link')

    # Keep the exported SRDF, and provide root-to-tip groups for each moving branch.
    groups = {group.get('name') for group in semantic.findall('group')}
    if moving and 'robot' not in groups:
        group = ET.SubElement(semantic, 'group', name='robot')
        for name in moving:
            ET.SubElement(group, 'joint', name=name)
        groups.add('robot')
    parents = {joint.find('parent').get('link') for joint in joints}
    if len(set(links) - parents) > 1:
        for tip in sorted(set(links) - parents):
            path = []
            cursor = tip
            while cursor != root:
                joint = by_child[cursor]
                if joint.get('name') in moving:
                    path.append(joint.get('name'))
                cursor = joint.find('parent').get('link')
            group_name = 'branch_' + tip
            if path and group_name not in groups:
                group = ET.SubElement(semantic, 'group', name=group_name)
                for name in reversed(path):
                    ET.SubElement(group, 'joint', name=name)
                groups.add(group_name)

    simulation = bool(moving) and not view_only
    if simulation:
        control = ET.SubElement(robot, 'ros2_control', name='ImportedMockSystem', type='system')
        hardware = ET.SubElement(control, 'hardware')
        ET.SubElement(hardware, 'plugin').text = 'mock_components/GenericSystem'
        ET.SubElement(hardware, 'param', name='calculate_dynamics').text = 'false'
        for name in moving:
            joint = ET.SubElement(control, 'joint', name=name)
            command = ET.SubElement(joint, 'command_interface', name='position')
            if limits[name].get('has_position_limits'):
                for label in ('min', 'max'):
                    ET.SubElement(command, 'param', name=label).text = str(
                        limits[name][label + '_position'])
            state = ET.SubElement(joint, 'state_interface', name='position')
            ET.SubElement(state, 'param', name='initial_value').text = '0.0'
            ET.SubElement(joint, 'state_interface', name='velocity')
    # STL has no reliable per-link color. Distinguish the moving bodies in RViz.
    colors = ('0.48 0.53 0.59 1', '0.27 0.62 0.84 1', '0.81 0.53 0.25 1',
              '0.33 0.72 0.60 1', '0.64 0.52 0.79 1')
    for index, link in enumerate(robot.findall('link')):
        for visual in link.findall('visual'):
            if visual.find('material') is None:
                material = ET.SubElement(visual, 'material', name=f'imported_{index}')
                ET.SubElement(material, 'color', rgba=colors[index % len(colors)])
    description = ET.tostring(robot, encoding='unicode')
    parameters = {
        'robot_description': description,
        'robot_description_semantic': ET.tostring(semantic, encoding='unicode'),
        'robot_description_planning': {'joint_limits': limits},
        'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl',
        'ompl': {
            'planning_plugins': ['ompl_interface/OMPLPlanner'],
            'request_adapters': [
                'default_planning_request_adapters/ResolveConstraintFrames',
                'default_planning_request_adapters/ValidateWorkspaceBounds',
                'default_planning_request_adapters/CheckStartStateBounds',
                'default_planning_request_adapters/CheckStartStateCollision'],
            'response_adapters': [
                'default_planning_response_adapters/AddTimeOptimalParameterization',
                'default_planning_response_adapters/ValidateSolution',
                'default_planning_response_adapters/DisplayMotionPath'],
            'planner_configs': {'RRTConnectkConfigDefault': {'type': 'geometric::RRTConnect'}},
            **{group: {'planner_configs': ['RRTConnectkConfigDefault'],
                       'longest_valid_segment_fraction': 0.005} for group in sorted(groups)}},
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
        'moveit_simple_controller_manager': {
            'controller_names': [CONTROLLER],
            CONTROLLER: {'type': 'FollowJointTrajectory', 'action_ns': 'follow_joint_trajectory',
                         'default': True, 'joints': moving}},
        'moveit_manage_controllers': False,
        'publish_robot_description': True, 'publish_robot_description_semantic': True,
        'publish_planning_scene': True, 'publish_geometry_updates': True,
        'publish_state_updates': True, 'publish_transforms_updates': True,
        'trajectory_execution.allowed_start_tolerance': 0.01,
        'trajectory_execution.allowed_execution_duration_scaling': 1.5,
        'trajectory_execution.allowed_goal_duration_margin': 2.0,
    }
    controllers = {
        'controller_manager': {'ros__parameters': {
            'update_rate': 100,
            'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'},
            CONTROLLER: {'type': 'joint_trajectory_controller/JointTrajectoryController'}}},
        'joint_state_broadcaster': {'ros__parameters': {
            'joints': list(moving), 'interfaces': ['position', 'velocity']}},
        CONTROLLER: {'ros__parameters': {
            'joints': list(moving), 'command_interfaces': ['position'],
            'state_interfaces': ['position', 'velocity'],
            'allow_partial_joints_goal': True,
            'constraints': {'stopped_velocity_tolerance': 0.02, 'goal_time': 2.0}}},
    }
    return {'parameters': parameters, 'controllers': controllers, 'root': root,
            'joints': moving, 'simulation': simulation, 'robot': robot,
            'model_dir': str(directory), 'groups': sorted(groups)}


def _mesh_vertices(path):
    """Read STL vertices without applying another unit conversion."""
    with path.open('rb') as stream:
        header = stream.read(84)
        count = struct.unpack('<I', header[80:84])[0] if len(header) == 84 else 0
        if len(header) == 84 and path.stat().st_size == 84 + count * 50:
            for _ in range(count):
                values = struct.unpack('<12fH', stream.read(50))
                yield from (values[3:6], values[6:9], values[9:12])
        else:
            stream.seek(0)
            for line in stream:
                fields = line.split()
                if fields[:1] == [b'vertex'] and len(fields) == 4:
                    yield tuple(float(value) for value in fields[1:])


def rviz_configuration(configuration):
    """Fit all visual STL geometry in its CAD-zero placement, including fixtures."""
    robot = configuration['robot']

    def apply(point, origin):
        xyz, rpy = origin
        x, y, z = point
        for axis, angle in enumerate(rpy):
            c, s = math.cos(angle), math.sin(angle)
            if axis == 0:
                y, z = c*y-s*z, s*y+c*z
            elif axis == 1:
                x, z = c*x+s*z, -s*x+c*z
            else:
                x, y = c*x-s*y, s*x+c*y
        return tuple(v+d for v, d in zip((x, y, z), xyz))

    def origin(element):
        element = element.find('origin')
        return tuple(tuple(float(v) for v in (element.get(key, '0 0 0')
                     if element is not None else '0 0 0').split()) for key in ('xyz', 'rpy'))

    by_child = {j.find('child').get('link'): j for j in robot.findall('joint')}
    lower, upper = [math.inf]*3, [-math.inf]*3
    for link in robot.findall('link'):
        chain = []
        cursor = link.get('name')
        while cursor in by_child:
            joint = by_child[cursor]
            chain.append(origin(joint))
            cursor = joint.find('parent').get('link')
        for visual in link.findall('visual'):
            mesh = visual.find('geometry/mesh')
            if mesh is None:
                continue
            filename = mesh.get('filename', '')
            if filename.startswith('package://'):
                from ament_index_python.packages import get_package_share_directory
                package, relative = filename[len('package://'):].split('/', 1)
                path = Path(get_package_share_directory(package)) / relative
            elif filename.startswith('file://'):
                from urllib.parse import unquote, urlparse
                path = Path(unquote(urlparse(filename).path))
            else:
                path = Path(configuration['model_dir']) / filename
            scale = tuple(float(v) for v in mesh.get('scale', '1 1 1').split())
            for vertex in _mesh_vertices(path):
                point = apply(tuple(a*b for a, b in zip(vertex, scale)), origin(visual))
                for placement in chain:
                    point = apply(point, placement)
                if not all(math.isfinite(value) for value in point):
                    raise ValueError('Nonfinite mesh vertex: ' + str(path))
                lower = [min(a, b) for a, b in zip(lower, point)]
                upper = [max(a, b) for a, b in zip(upper, point)]
    if math.isfinite(lower[0]):
        center = [(a+b)/2 for a, b in zip(lower, upper)]
        # Allow for the narrow horizontal field of view beside the RViz docks.
        distance = max(0.1, math.dist(lower, upper)*2.5)
    else:
        center, distance = [0., 0., 0.], 2.
    displays = [
        {'Class': 'rviz_default_plugins/Grid', 'Name': 'Grid', 'Enabled': True,
         'Cell Size': max(0.01, distance/20)},
        {'Class': 'rviz_default_plugins/RobotModel', 'Name': 'Imported model', 'Enabled': True,
         'Description Source': 'Topic', 'Description Topic': {
             'Value': '/robot_description', 'Depth': 1, 'Durability Policy': 'Transient Local',
             'History Policy': 'Keep Last', 'Reliability Policy': 'Reliable'},
         'Visual Enabled': True, 'Collision Enabled': False}]
    if configuration['simulation']:
        displays.append({'Class': 'moveit_rviz_plugin/RobotState', 'Name': 'Gelenkziel',
                         'Enabled': True, 'Robot Description': 'robot_description',
                         'Robot State Topic': {'Value': '/kurs/goal_preview'}, 'Robot Alpha': 0.45})
        displays.append({'Class': 'moveit_rviz_plugin/MotionPlanning', 'Name': 'MotionPlanning',
                         'Enabled': True, 'Planning Group': 'robot',
                         'Robot Description': 'robot_description',
                         'Planning Scene Topic': '/monitored_planning_scene',
                         'Scene Robot': {'Show Robot Visual': False, 'Show Robot Collision': False},
                         'Planning Request': {'Query Goal State': False, 'Query Start State': False}})
    return {'Panels': [{'Class': 'rviz_common/Displays', 'Name': 'Displays'}],
            'Visualization Manager': {'Class': '', 'Enabled': True, 'Displays': displays,
                'Global Options': {'Fixed Frame': configuration['root'],
                                   'Background Color': '48; 48; 48'},
                'Tools': [{'Class': 'rviz_default_plugins/Interact'},
                          {'Class': 'rviz_default_plugins/MoveCamera'}],
                'Views': {'Current': {'Class': 'rviz_default_plugins/Orbit', 'Distance': distance,
                    'Pitch': 0.5, 'Yaw': 0.8,
                    'Focal Point': dict(zip(('X', 'Y', 'Z'), center))}}},
            'Window Geometry': {'Width': 1200, 'Height': 800}}


class ServiceProbe:
    """Retry a discovered DDS service when its first request gets no answer."""

    def __init__(self, client, request):
        self.client, self.request = client, request
        self.pending = self.response = None
        self.sent = 0.

    def poll(self):
        if self.response is not None:
            return self.response
        now = time.monotonic()
        if self.pending is not None:
            if self.pending.done():
                self.response = self.pending.result()
                self.pending = None
                if self.response is not None:
                    return self.response
            elif now - self.sent >= 1.5:
                self.client.remove_pending_request(self.pending)
                self.pending.cancel()
                self.pending = None
        if self.pending is None and self.client.service_is_ready() and now - self.sent >= .4:
            self.pending = self.client.call_async(self.request)
            self.sent = now
        return None


def wait_ready(model_dir, view_only, timeout, ready_file=''):
    """Verify live ROS data/services; a started process is not readiness."""
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    configuration = load_configuration(model_dir, view_only)
    robot = configuration['robot']
    required_tf = {joint.find('child').get('link') for joint in robot.findall('joint')}
    seen_tf, seen_joints = set(), set()
    description_seen = False
    rclpy.init()
    node = rclpy.create_node('imported_model_readiness')
    transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           reliability=ReliabilityPolicy.RELIABLE)

    def description(message):
        nonlocal description_seen
        description_seen = message.data == configuration['parameters']['robot_description']

    def states(message):
        seen_joints.update(name for name, value in zip(message.name, message.position)
                           if math.isfinite(value))

    def transforms(message):
        seen_tf.update(transform.child_frame_id for transform in message.transforms)

    node.create_subscription(String, '/robot_description', description, transient)
    node.create_subscription(JointState, '/joint_states', states, 10)
    node.create_subscription(TFMessage, '/tf_static', transforms, transient)
    node.create_subscription(TFMessage, '/tf', transforms, 100)
    clients = []
    collision_diagnostics = {'status': 'not_checked'}
    if configuration['simulation']:
        from controller_manager_msgs.srv import ListControllers
        from moveit_msgs.srv import GetPlanningScene, GetStateValidity
        controllers = node.create_client(ListControllers, '/controller_manager/list_controllers')
        scene = node.create_client(GetPlanningScene, '/get_planning_scene')
        validity = node.create_client(GetStateValidity, '/check_state_validity')
        clients = [controllers, scene, validity]
        controller_check = ServiceProbe(controllers, ListControllers.Request())
        scene_check = ServiceProbe(scene, GetPlanningScene.Request())
        request = GetStateValidity.Request()
        request.group_name = 'robot'
        request.robot_state.joint_state.name = configuration['joints']
        request.robot_state.joint_state.position = [0.0] * len(configuration['joints'])
        validity_check = ServiceProbe(validity, request)
    collision_deadline = None
    deadline = time.monotonic() + timeout
    missing = []
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            missing = []
            if not description_seen:
                missing.append('matching robot_description')
            if required_tf - seen_tf:
                missing.append('TF: ' + ', '.join(sorted(required_tf - seen_tf)))
            if set(configuration['joints']) - seen_joints:
                missing.append('joint_states')
            if configuration['joints'] and len(node.get_publishers_info_by_topic('/joint_states')) != 1:
                missing.append('exactly one joint_states publisher')
            if configuration['simulation']:
                if scene.service_is_ready():
                    controllers_response = controller_check.poll()
                    active = ({item.name for item in controllers_response.controller if item.state == 'active'}
                              if controllers_response is not None else set())
                    if not {'joint_state_broadcaster', CONTROLLER} <= active:
                        controller_check.response = None
                        missing.append('active mock controllers')
                else:
                    missing.append('MoveIt planning scene service')
                scene_response = scene_check.poll()
                if scene_response is None:
                    missing.append('MoveIt planning scene response')
                else:
                    if collision_deadline is None:
                        collision_deadline = time.monotonic() + 4.
                    response = validity_check.poll()
                    if response is not None:
                        collision_diagnostics = {
                            'status': 'checked', 'zero_state_valid': response.valid,
                            'colliding_link_pairs': [list(pair) for pair in sorted({
                                tuple(sorted((contact.contact_body_1, contact.contact_body_2)))
                                for contact in response.contacts})]}
                    elif time.monotonic() < collision_deadline:
                        missing.append('CAD-zero collision diagnostics')
                    else:
                        collision_diagnostics = {'status': 'timeout'}
                actions = dict(node.get_action_names_and_types())
                if 'control_msgs/action/FollowJointTrajectory' not in actions.get(
                        '/' + CONTROLLER + '/follow_joint_trajectory', []):
                    missing.append('FollowJointTrajectory action')
                if 'moveit_msgs/action/MoveGroup' not in actions.get('/move_action', []):
                    missing.append('MoveGroup action')
            if not missing:
                result = {'status': 'ready', 'model_dir': str(Path(model_dir).resolve()),
                          'profile': 'simulation' if configuration['simulation'] else 'view',
                          'root': configuration['root'], 'joints': configuration['joints'],
                          'collision_diagnostics': collision_diagnostics,
                          'simulation_acceleration': {'revolute_rad_s2': 1.0, 'prismatic_m_s2': 0.1}}
                if ready_file:
                    target = Path(ready_file)
                    temporary = target.with_name(target.name + '.tmp')
                    temporary.write_text(json.dumps(result) + '\n', encoding='utf-8')
                    temporary.replace(target)
                print('ROBOT_IMPORT_READY ' + json.dumps(result), flush=True)
                return 0
        print('ROBOT_IMPORT_NOT_READY ' + ', '.join(missing), flush=True)
        return 1
    finally:
        for client in clients:
            node.destroy_client(client)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--wait-ready', action='store_true', required=True)
    parser.add_argument('--model-dir', required=True)
    parser.add_argument('--view-only', action='store_true')
    parser.add_argument('--timeout', type=float, default=60.)
    parser.add_argument('--ready-file', default='')
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be finite and positive')
    try:
        return wait_ready(args.model_dir, args.view_only, args.timeout, args.ready_file)
    except KeyboardInterrupt:
        return 130


if __name__ == '__main__':
    raise SystemExit(main())
