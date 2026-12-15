import json
from pathlib import Path
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, TimerAction
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _plan(context):
    params = PathJoinSubstitution([
        FindPackageShare('pointcloud_planner'), 'config', 'pcl_cloudslam_params.yaml',
    ])
    if LaunchConfiguration('asm_version').perform(context) == '4':
        return [TimerAction(period=0.2, actions=[Node(
            package='pointcloud_planner', executable='pcl_cloudslam',
            output='screen', parameters=[params],
        )])]

    root = Path.home() / '.ros/rrc_ws/v5'
    root.mkdir(parents=True, exist_ok=True)
    # Retain each run. A failed or cancelled replan must not leave a previous path active.
    motion = root / 'path_map_concave.txt'
    preview = root / 'path_map_concave.preview.txt'
    for link in (motion, preview):
        if link.is_symlink():
            link.unlink()
        elif link.exists():
            raise RuntimeError(f'Unexpected file at V5 output link: {link}')

    calibration = Path(LaunchConfiguration('hand_eye_file').perform(context)).expanduser()
    data = json.loads(calibration.read_text(encoding='utf-8'))
    serial = 'NUA20268A500C031'
    if (data['serial'] != serial or data['translation_unit'] != 'm'
            or data['source'] != 'depth optical'
            or data['destination'] != 'flange at reported zero TCP offset'):
        raise ValueError(f'Wrong Mech-Eye serial, units or hand-eye frames: {calibration}')
    matrix = data['flange_T_camera']
    if len(matrix) != 4 or any(len(row) != 4 for row in matrix):
        raise ValueError('flange_T_camera must be 4x4')
    approved = data.get('accepted') is True and data.get('valid_for_motion') is True
    output = motion if approved else preview
    run = Path(tempfile.mkdtemp(prefix='plan-', dir=root))
    path = run / 'path_planning/path_map_concave.txt'

    def finished(event, context):
        if context.is_shutdown:
            return
        if event.returncode or not path.is_file() or not path.stat().st_size:
            raise RuntimeError(f'V5 planning failed. No path published from {run}')
        output.symlink_to(path)
        return [LogInfo(msg=f'V5 path: {output} -> {path}'),
                EmitEvent(event=Shutdown(reason='V5 planning finished'))]

    # Only this planning launch owns the camera. No robot driver or motion node here.
    camera = Node(
        package='mecheye_ros_interface', executable='start', output='screen',
        parameters=[{'camera_serial': serial, 'save_file': False}],
    )
    planner = Node(
        package='pointcloud_planner', executable='pcl_cloudslam', output='screen',
        parameters=[params, {
            'asm_version': 5, 'v5_output_dir': str(run),
            'roi_max_cluster_size': 1_000_000,
            'flange_T_camera': [float(x) for row in matrix for x in row],
        }],
        remappings=[('/camera/camera/depth/color/points', '/mechmind/point_cloud')],
        on_exit=finished,
    )
    return [LogInfo(msg=f'V5 hand-eye: {calibration}, motion eligible: {approved}'), camera, planner]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('asm_version', default_value='4', choices=['4', '5']),
        DeclareLaunchArgument('hand_eye_file', default_value=str(
            Path.home() / 'Documents/RoboPAUT/hand_eye/UR5_ULTRA-M_20261215_EIH20_v1'
            / 'flange_T_camera.dev.json')),
        OpaqueFunction(function=_plan),
    ])
