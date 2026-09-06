import os
import math

from jinja2 import Environment, FileSystemLoader

from ament_index_python.packages import get_package_share_directory, get_package_prefix

import launch
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution, FindExecutable
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    ExecuteProcess,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def check_px4_build(px4_src_path):
    if not os.path.exists(f'{px4_src_path}/build/px4_sitl_default/build_gz/'):
        print(
            f"Cannot find PX4 build file. Build first with 'make px4_sitl_default gz_500' under {px4_src_path}.")
        return False
    return True


def scan_airframes_directory(px4_build_path):
    """Scan PX4 airframes directory and build vehicle type to autostart ID mapping."""
    airframes_dir = os.path.join(px4_build_path, "ROMFS/px4fmu_common/init.d-posix/airframes")
    vehicle_autostart_map = {}

    if not os.path.exists(airframes_dir):
        print(f"Warning: Airframes directory not found at {airframes_dir}")
        return vehicle_autostart_map

    try:
        for filename in os.listdir(airframes_dir):
            if filename.startswith(tuple('0123456789')) and '_gz_' in filename:
                parts = filename.split('_gz_')
                if len(parts) == 2:
                    autostart_id = parts[0]
                    vehicle_type = parts[1]
                    vehicle_autostart_map[vehicle_type] = autostart_id
    except Exception as e:
        print(f"Error scanning airframes directory: {e}")

    return vehicle_autostart_map


def get_autostart_id(vehicle_type, px4_build_path):
    """Get PX4 autostart ID for vehicle type by scanning airframes directory."""
    vehicle_autostart_map = scan_airframes_directory(px4_build_path)

    if vehicle_type not in vehicle_autostart_map:
        available_types = list(vehicle_autostart_map.keys())
        print(f"ERROR: No airframe file found for vehicle type '{vehicle_type}'")
        print(f"Available vehicle types: {available_types}")
        print(f"Expected airframe file: {{autostart_id}}_gz_{vehicle_type}")
        raise ValueError(f"Unsupported vehicle type: {vehicle_type}")

    return vehicle_autostart_map[vehicle_type]


def create_px4_param_command(px4_target, instance_id, name, value):
    return [f"{px4_target}/build/px4_sitl_default/bin/px4-param",
            "--instance", str(instance_id), "set", name, str(value)]


def launch_setup(context, *args, **kwargs):
    current_package_path = get_package_share_directory('realgazebo')
    current_package_prefix = get_package_prefix('realgazebo')

    px4_target = LaunchConfiguration('px4_target').perform(context)
    unreal_ip = LaunchConfiguration('unreal_ip').perform(context)
    unreal_port = LaunchConfiguration('unreal_port').perform(context)
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    spawn_x = float(LaunchConfiguration('spawn_x').perform(context))
    spawn_y = float(LaunchConfiguration('spawn_y').perform(context))
    spawn_z = float(LaunchConfiguration('spawn_z').perform(context))
    spawn_yaw = float(LaunchConfiguration('spawn_yaw').perform(context))

    if not check_px4_build(px4_target):
        exit(1)

    autostart_id = get_autostart_id('x500', px4_target)
    gazebo_path = f"{px4_target}/Tools/simulation/gz"

    model_path_env = SetEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        f'$GZ_SIM_RESOURCE_PATH:{current_package_path}/models:{gazebo_path}/models:{gazebo_path}/worlds')

    plugin_paths = [
        "$GZ_SIM_SYSTEM_PLUGIN_PATH",
        f"{px4_target}/build/px4_sitl_default/src/modules/simulation/gz_plugins",
        f"{current_package_prefix}/lib/realgazebo"
    ]
    plugin_path_env = SetEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', ':'.join(plugin_paths))

    server_config_env = SetEnvironmentVariable(
        'GZ_SIM_SERVER_CONFIG_PATH',
        f"{px4_target}/src/modules/simulation/gz_bridge/server.config")

    uxrce_dds_synct_param_env = SetEnvironmentVariable('PX4_PARAM_UXRCE_DDS_SYNCT', '0')
    gz_ip_env = SetEnvironmentVariable('GZ_IP', '127.0.0.1')

    # Generate x500 SDF with RealGazebo plugin pointing to Unreal
    env = Environment(loader=FileSystemLoader(os.path.join(current_package_path, 'models')))
    model = env.get_template('x500.sdf.jinja')
    output_model = model.render(unreal_ip=unreal_ip, unreal_port=unreal_port)

    model_save_dir = os.path.join('/tmp', 'models')
    os.makedirs(model_save_dir, exist_ok=True)
    model_file_path = os.path.join(model_save_dir, 'x500.sdf')
    with open(model_file_path, 'w') as f:
        f.write(output_model)
        print('x500.sdf is generated')

    world_file_path = os.path.join(current_package_path, 'worlds', 'flat_world.sdf')
    gz_sim_pkg = get_package_share_directory('ros_gz_sim')

    gz_args = f'--verbose=1 -r -s {world_file_path}' if headless else f'--verbose=1 -r {world_file_path}'
    gazebo_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([gz_sim_pkg, 'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': gz_args}.items()
    )

    spawn_entity = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([gz_sim_pkg, 'launch', 'gz_spawn_model.launch.py'])),
        launch_arguments={
            'world': 'flat',
            'file': model_file_path,
            'entity_name': 'x500_0',
            'x': f'{spawn_x}',
            'y': f'{spawn_y}',
            'z': f'{spawn_z}',
            'R': '0.0',
            'P': '0.0',
            'Y': f'{spawn_yaw}'
        }.items()
    )

    px4_env = {
        'PX4_GZ_STANDALONE': '1',
        'PX4_SYS_AUTOSTART': autostart_id,
        'PX4_UXRCE_DDS_NS': 'vehicle1',
        'PX4_GZ_WORLD': 'flat'
    }
    px4_binary = f"{px4_target}/build/px4_sitl_default/bin/px4"
    px4_process = ExecuteProcess(
        cmd=[px4_binary, '-i', '0'],
        additional_env=px4_env,
    )

    px4_param_processes = [
        ExecuteProcess(cmd=create_px4_param_command(px4_target, 0, 'NAV_DLL_ACT', 0)),
        ExecuteProcess(cmd=create_px4_param_command(px4_target, 0, 'COM_RCL_EXCEPT', 31)),
        ExecuteProcess(cmd=create_px4_param_command(px4_target, 0, 'COM_RC_IN_MODE', 4)),
    ]

    xrce_agent_process = ExecuteProcess(
        cmd=[FindExecutable(name='MicroXRCEAgent'), 'udp4', '-p', '8888'])

    nodes_to_start = [
        model_path_env,
        plugin_path_env,
        server_config_env,
        uxrce_dds_synct_param_env,
        gz_ip_env,
        xrce_agent_process,
        gazebo_node,
        TimerAction(period=5.0, actions=[spawn_entity]),
        TimerAction(period=6.0, actions=[px4_process]),
        TimerAction(period=10.0, actions=px4_param_processes),
    ]

    return nodes_to_start


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            'px4_target',
            default_value='/home/user/realgazebo/RealGazebo-PX4',
            description='PX4-Autopilot 경로 (빌드 완료되어 있어야 함)'
        ),
        DeclareLaunchArgument(
            'unreal_ip',
            default_value='127.0.0.1',
            description='Unreal Engine IP'
        ),
        DeclareLaunchArgument(
            'unreal_port',
            default_value='5005',
            description='Unreal Engine 포트'
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='true',
            description='true면 GUI 없이 실행',
            choices=['true', 'false']
        ),
        DeclareLaunchArgument('spawn_x', default_value='0.0', description='스폰 X (m)'),
        DeclareLaunchArgument('spawn_y', default_value='0.0', description='스폰 Y (m)'),
        DeclareLaunchArgument('spawn_z', default_value='1.0', description='스폰 Z (m, NED)'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0', description='스폰 Yaw (rad)'),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
