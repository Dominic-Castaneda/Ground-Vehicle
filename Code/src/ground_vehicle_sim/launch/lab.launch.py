"""The lab in Gazebo with the vehicle and its software.

ros2 launch ground_vehicle_sim lab.launch.py gui:=true rviz:=true demo:=true
"""
import os

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

ARGS = dict(gui='false', rviz='false', demo='false', scenario='clear', data='/tmp/ground_vehicle', film='')


def setup(ctx):
    a = {k: LaunchConfiguration(k).perform(ctx) for k in ARGS}
    sim, desc = share('ground_vehicle_sim'), share('ground_vehicle_description')
    os.makedirs(a['data'], exist_ok=True)
    urdf = xacro.process_file(desc + '/urdf/ground_vehicle.urdf.xacro').toxml()
    world = open(sim + '/worlds/lab.sdf').read()
    if a['film']:
        world = world.replace('<!-- FILM -->', open(a['film']).read())
    world_file = a['data'] + '/world.sdf'
    open(world_file, 'w').write(world)
    settings = share('ground_vehicle_route') + '/config/vehicle.yaml'
    files = {'route_file': a['data'] + '/route.yaml', 'map_file': a['data'] + '/route_map.npz'}
    clock = {'use_sim_time': True}
    out = [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.pathsep.join([os.path.dirname(sim), os.path.dirname(desc)])),
        SetEnvironmentVariable('PYTHONPATH', sim + '/systems' + os.pathsep + os.environ.get('PYTHONPATH', '')),
        SetEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', sim + '/systems'),
        ExecuteProcess(cmd=['gz', 'sim', '-r', world_file] + ([] if a['gui'] == 'true' else ['-s', '--headless-rendering']), output='log'),
        Node(package='ros_gz_sim', executable='create', output='log', arguments=[
            '-world', 'lab', '-name', 'ground_vehicle', '-string', urdf, '-x', '0.75', '-y', '4.75', '-z', '0.002']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='log', parameters=[{'config_file': sim + '/config/bridge.yaml'}, clock]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log', parameters=[{'robot_description': urdf}, clock]),
        Node(package='ground_vehicle_route', executable='base_driver', name='base_driver', output='screen', parameters=[settings, clock]),
        Node(package='ground_vehicle_route', executable='localizer', name='localizer', output='screen', parameters=[settings, files, clock]),
        Node(package='ground_vehicle_route', executable='route_node', name='route_node', output='screen', parameters=[settings, files, clock]),
    ]
    if a['rviz'] == 'true':
        out.append(Node(package='rviz2', executable='rviz2', output='log', arguments=['-d', sim + '/rviz/vehicle.rviz'], parameters=[clock]))
    if a['demo'] == 'true':
        out.append(Node(package='ground_vehicle_sim', executable='run_scenario.py', output='screen',
                        arguments=[a['scenario'], a['data']], parameters=[clock]))
    return out


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()] + [OpaqueFunction(function=setup)])
