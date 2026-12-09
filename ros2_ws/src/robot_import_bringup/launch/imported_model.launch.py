"""Launch an installed imported model, with optional mock control and MoveIt."""

import math
from pathlib import Path
import sys
import tempfile

import yaml
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from robot_import_bringup.runtime import (CONTROLLER, load_configuration,
                                         rviz_configuration)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model_dir', description='Absolute runtime model directory'),
        DeclareLaunchArgument('model_name', default_value='Importierter Roboter'),
        DeclareLaunchArgument('view_only', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('ready_file', default_value='',
                              description='Optional absolute session-owned readiness JSON path'),
        DeclareLaunchArgument('startup_timeout', default_value='60'),
        OpaqueFunction(function=_launch_nodes),
    ])


def _launch_nodes(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    model_dir, ready_file = value('model_dir'), value('ready_file')
    view_only = value('view_only') == 'true'
    timeout = float(value('startup_timeout'))
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError('startup_timeout must be finite and positive')
    if ready_file and not Path(ready_file).is_absolute():
        raise ValueError('ready_file must be an absolute session-owned path')
    configuration = load_configuration(model_dir, view_only)
    temporary = tempfile.TemporaryDirectory(prefix='robot-import-runtime-')
    directory = Path(temporary.name)
    controller_file = directory / 'controllers.yaml'
    controller_file.write_text(yaml.safe_dump(configuration['controllers']), encoding='utf-8')
    parameters = dict(configuration['parameters'])
    # Prevent YAML interpretation of model text, especially colons in mesh URIs.
    for name in ('robot_description', 'robot_description_semantic'):
        parameters[name] = ParameterValue(parameters[name], value_type=str)

    def cleanup(_context):
        if ready_file:
            Path(ready_file).unlink(missing_ok=True)
        temporary.cleanup()
        return []

    if ready_file:
        Path(ready_file).unlink(missing_ok=True)
    actions = [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)]))]

    def fatal_exit(label):
        def callback(event, context):
            if context.is_shutdown:
                return []
            if label == 'RViz' and event.returncode == 0:
                return [EmitEvent(event=Shutdown(reason='RViz closed'))]
            raise RuntimeError(f'{label} exited ({event.returncode}); stopping model session')
        return callback

    def persistent(node, label):
        actions.extend([RegisterEventHandler(OnProcessExit(
            target_action=node, on_exit=fatal_exit(label))), node])

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               output='screen', parameters=[{'robot_description': parameters['robot_description']}])
    persistent(rsp, 'robot_state_publisher')
    if configuration['simulation']:
        manager = Node(package='controller_manager', executable='ros2_control_node', output='screen',
                       parameters=[str(controller_file)],
                       remappings=[('~/robot_description', '/robot_description'),
                                   ('robot_description', '/robot_description')])
        persistent(manager, 'controller_manager')
        broadcaster = Node(package='controller_manager', executable='spawner', output='screen',
            arguments=['joint_state_broadcaster', '--controller-manager-timeout', str(timeout),
                       '--param-file', str(controller_file)])
        controller = Node(package='controller_manager', executable='spawner', output='screen',
            arguments=[CONTROLLER, '--controller-manager-timeout', str(timeout),
                       '--param-file', str(controller_file)])
        move_group = Node(package='moveit_ros_move_group', executable='move_group',
                          output='screen', parameters=[parameters])
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=move_group, on_exit=fatal_exit('move_group'))))

        def spawn_controller(event, context):
            if context.is_shutdown:
                return []
            if event.returncode != 0:
                return fatal_exit('joint_state_broadcaster spawner')(event, context)
            return [controller]

        def start_moveit(event, context):
            if context.is_shutdown:
                return []
            if event.returncode != 0:
                return fatal_exit('trajectory controller spawner')(event, context)
            return [move_group]

        actions.extend([
            RegisterEventHandler(OnProcessExit(target_action=broadcaster, on_exit=spawn_controller)),
            RegisterEventHandler(OnProcessExit(target_action=controller, on_exit=start_moveit)),
            broadcaster])
    elif configuration['joints']:
        publisher = Node(package='joint_state_publisher_gui' if value('rviz') == 'true'
                         else 'joint_state_publisher',
                         executable='joint_state_publisher_gui' if value('rviz') == 'true'
                         else 'joint_state_publisher', output='screen',
                         parameters=[{'robot_description': parameters['robot_description'],
                                      'zeros': {name: 0.0 for name in configuration['joints']}}])
        persistent(publisher, 'joint_state_publisher')

    if value('rviz') == 'true':
        rviz_file = directory / 'model.rviz'
        rviz_file.write_text(yaml.safe_dump(rviz_configuration(configuration)), encoding='utf-8')
        rviz = Node(package='rviz2', executable='rviz2', output='screen',
                    arguments=['-d', str(rviz_file)],
                    parameters=[parameters] if configuration['simulation'] else [],
                    additional_env={'QT_ENABLE_HIGHDPI_SCALING': '0',
                                    'QT_SCREEN_SCALE_FACTORS': '1', 'QT_SCALE_FACTOR': '1'})
        persistent(rviz, 'RViz')
    probe = ExecuteProcess(cmd=[sys.executable, '-m', 'robot_import_bringup.runtime', '--wait-ready',
        '--model-dir', model_dir, '--timeout', str(timeout), '--ready-file', ready_file,
        *(['--view-only'] if view_only else [])], output='screen')

    def readiness_exit(event, context):
        if event.returncode != 0 and not context.is_shutdown:
            return fatal_exit('model readiness check')(event, context)
        if (event.returncode == 0 and not context.is_shutdown and
                value('rviz') == 'true' and configuration['joints']):
            if configuration['simulation']:
                return [ExecuteProcess(
                    cmd=[sys.executable, '-m', 'robot_import_bringup.axis_control', model_dir,
                         '--model-name', value('model_name')], output='screen')]
            return [ExecuteProcess(
                cmd=[sys.executable, '-m', 'robot_import_bringup.recorder', model_dir],
                output='screen')]
        return []

    actions.extend([RegisterEventHandler(OnProcessExit(target_action=probe, on_exit=readiness_exit)),
                    probe])
    return actions
