"""bag を再生して Cartographer で地図を作り、最後の最適化をかけて pbstream・pgm・yaml を保存する。

流れ：bag 再生（--clock）→ end_sec に達したら再生を止める → cartographer_node に SIGINT
      → 終了時に全体の最適化（RunFinalOptimization）と pbstream の保存 → pgm/yaml に変換 → 全体を終了

使い方：
  ros2 launch bag_mapping.launch.py [bag:=...] [lua:=...] [start_sec:=0] [end_sec:=1600] [rate:=0.5]
      [laser_x:=0 laser_y:=0 laser_z:=0.2 laser_yaw:=0] [tag:=名前] [out_dir:=~/maps] [rviz:=true]
"""
import os
import shutil
import signal
import datetime

import yaml
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.events import matches_action
from launch.events.process import SignalProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory   

PKG_SHARE = get_package_share_directory('sllidar_ros2')
HOME = os.path.expanduser('~')
DEFAULTS = {
    'bag': f'{HOME}/Documents/ros2_bag_file/tsukuba_bag_1004/slam/rosbag2_2026_10_03-15_09_51',
    'lua': os.path.join(PKG_SHARE, 'config', 'rosbag_cartographer.lua'),
    'rviz_config': os.path.join(PKG_SHARE, 'rviz', 'cartographer.rviz'),
    'odom_topic': '/odrive_odom',
    'start_sec': '0',
    'end_sec': '1600',
    'rate': '0.5',
    'laser_x': '-0.14',
    'laser_y': '0.0',
    'laser_z': '0.4',
    'laser_yaw': '0.0',
    'resolution': '0.05',
    'out_dir': f'{HOME}/maps',
    'tag': '',
    'rviz': 'true',
    'domain_id': '88',
}


def bagStartNs(bag_dir: str) -> int:
    with open(os.path.join(bag_dir, 'metadata.yaml')) as f:
        info = yaml.safe_load(f)['rosbag2_bagfile_information']
    return int(info['starting_time']['nanoseconds_since_epoch'])


def setup(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in DEFAULTS}
    bag = os.path.expanduser(a['bag'])
    lua = os.path.expanduser(a['lua'])
    tag = a['tag'] or datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    out = os.path.join(os.path.expanduser(a['out_dir']), tag)
    os.makedirs(out, exist_ok=False)          # 上書きしない
    shutil.copy(lua, out)                     # 使った設定を残す
    with open(os.path.join(out, 'launch_args.yaml'), 'w') as f:
        yaml.safe_dump(a, f, allow_unicode=True)
    pbstream = os.path.join(out, 'map.pbstream')
    stop_ns = bagStartNs(bag) + int(float(a['end_sec']) * 1e9)
    sim = {'use_sim_time': True}

    static_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', name='base_to_laser',
        arguments=['--x', a['laser_x'], '--y', a['laser_y'], '--z', a['laser_z'],
                   '--yaw', a['laser_yaw'], '--frame-id', 'base_link', '--child-frame-id', 'laser'],
        parameters=[sim])
    carto = Node(
        package='cartographer_ros', executable='cartographer_node', output='screen',
        arguments=['-configuration_directory', os.path.dirname(lua),
                   '-configuration_basename', os.path.basename(lua),
                   '-save_state_filename', pbstream],
        remappings=[('odom', a['odom_topic'])],
        parameters=[sim])
    grid = Node(
        package='cartographer_ros', executable='cartographer_occupancy_grid_node',
        parameters=[sim, {'resolution': float(a['resolution'])}])
    play = ExecuteProcess(
        cmd=['ros2', 'bag', 'play', bag, '--clock', '--topics', '/scan', a['odom_topic'],
             '-r', a['rate'], '--start-offset', a['start_sec']],
        output='screen')
    stopper = Node(
        package='sllidar_ros2', executable='stop_at_clock.py', name='stop_at_clock',
        arguments=[str(stop_ns)], output='screen')
    to_map = Node(   # cwd を出力先にして、yaml の image を相対パス（map.pgm）にする
        package='cartographer_ros', executable='cartographer_pbstream_to_ros_map', output='screen',
        arguments=['-pbstream_filename', pbstream, '-map_filestem', 'map',
                   '-resolution', a['resolution']],
        cwd=out)

    actions = [
        LogInfo(msg=f'output: {out}'),
        static_tf, carto, grid, stopper, play,
        # end_sec に達した → 再生を止める
        RegisterEventHandler(OnProcessExit(target_action=stopper, on_exit=[
            EmitEvent(event=SignalProcess(signal_number=signal.SIGINT,
                                          process_matcher=matches_action(play)))])),
        # 再生が終わった（止めた・最後まで流した）→ Cartographer を止める（終了時に最適化と保存）
        RegisterEventHandler(OnProcessExit(target_action=play, on_exit=[
            LogInfo(msg='playback finished: running final optimization ...'),
            EmitEvent(event=SignalProcess(signal_number=signal.SIGINT,
                                          process_matcher=matches_action(carto)))])),
        # Cartographer が終わった → pbstream を pgm/yaml に変換
        RegisterEventHandler(OnProcessExit(target_action=carto, on_exit=[to_map])),
        # 変換が終わった → 全体を終了
        RegisterEventHandler(OnProcessExit(target_action=to_map, on_exit=[
            LogInfo(msg=f'done: {out}'), Shutdown(reason='mapping finished')])),
    ]
    if a['rviz'].lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2',
                            arguments=['-d', os.path.expanduser(a['rviz_config'])],
                            parameters=[sim]))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in DEFAULTS.items()] + [
            # ほかの ROS ノード（実機など）と混ざらないように分ける
            SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain_id')),
            SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
            OpaqueFunction(function=setup),
        ])
