"""Build a map or localize in one through the installed upper-computer launch."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
from shutil import copyfile
import signal
import subprocess
import time

import yaml

from robocon_core.runtime_assets import standalone_localization_arguments
from robocon_core.slam_profile import (
    COLOR_TOPICS, LIDAR_TOPICS, camera_driver_config, fusion_config_dir, snapshot_fusion_config,
)
from runtime_io import ros_domain_id, state_directory


def launch_command(args, root: Path, fusion: Path | None) -> list[str]:
    command = ['ros2', 'launch', 'robocon_bringup', 'upper_computer.launch.py',
               'with_lio:=true', 'with_camera:=false',
               'with_mid360:=' + str(args.bag is None).lower(),
               'use_sim_time:=' + str(args.bag is not None).lower(),
               'with_rviz:=' + str(args.rviz).lower()]
    state = state_directory(args.state_dir)
    config_dir = root / 'config'
    if args.mode == 'localization':
        if args.map is None:
            raise ValueError('localization requires --map DIRECTORY')
        folder = args.map.resolve()
        arguments = standalone_localization_arguments(folder, config_dir, state, fusion_config=fusion)
        if fusion is not None and args.bag is None:
            arguments['slam_camera_config'] = str(camera_driver_config(config_dir, folder))
        return command + [f'{name}:={value}' for name, value in arguments.items()]

    state.mkdir(parents=True, exist_ok=True)
    command.append(f'checkpoint_path:={state / "checkpoint.json"}')
    if args.output is None:
        raise ValueError('mapping requires --output DIRECTORY')
    args.output = args.output.resolve()
    profile = yaml.safe_load((config_dir / 'mapping_launch.yaml').read_text())
    livox_json = (config_dir / profile['livox_config']).read_bytes()
    network = json.loads(livox_json)
    args.output.mkdir(parents=True, exist_ok=False)
    if fusion is None:
        config = args.output / 'fast_lio.yaml'
        copyfile(config_dir / profile['config'], config)
        command.append(f'lio_config_file:={config}')
    else:
        snapshot = snapshot_fusion_config(fusion, args.output)
        camera_snapshot = args.output / 'd435i.yaml'
        camera_source = (camera_driver_config(config_dir, args.map.resolve()) if args.map
                         else config_dir / profile['camera_config'])
        copyfile(camera_source, camera_snapshot)
        command.append(f'fast_livo2_config_dir:={snapshot}')
        if args.bag is None:
            command.append(f'slam_camera_config:={camera_snapshot}')
    livox_config = args.output / 'livox.json'
    livox_config.write_bytes(livox_json)
    command.append(f'mapping_output:={args.output}')
    command.extend([
        f'livox_config:={livox_config}',
        f'mid360_ip:={network["lidar_configs"][0]["ip"]}',
        f'mid360_host_ip:={network["MID360"]["host_net_info"]["cmd_data_ip"]}',
    ])
    return command


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['mapping', 'localization'])
    parser.add_argument('--output', type=Path, help='New map directory, created by mapping')
    parser.add_argument('--map', type=Path, help='Saved map directory or its parameter snapshot for mapping replay')
    parser.add_argument('--bag', type=Path, help='Replay the selected frontend inputs instead of starting sensor drivers')
    parser.add_argument('--state-dir', type=Path)
    parser.add_argument('--rviz', action='store_true')
    args = parser.parse_args()
    if args.bag is not None:
        args.bag = args.bag.resolve()
        if not (args.bag/'metadata.yaml').is_file():
            parser.error('--bag must name a ROS 2 bag directory')
    root = Path(__file__).resolve().parents[1]
    fusion = fusion_config_dir(root / 'config', args.map.resolve() if args.map else None)
    topics = (*LIDAR_TOPICS, *COLOR_TOPICS) if fusion is not None else LIDAR_TOPICS
    if args.bag is not None and fusion is not None:
        metadata = yaml.safe_load((args.bag / 'metadata.yaml').read_text(encoding='utf-8'))
        recorded = {
            item['topic_metadata']['name']
            for item in metadata['rosbag2_bagfile_information']['topics_with_message_count']
            if item['message_count'] > 0
        }
        missing = sorted(set(topics) - recorded)
        if missing:
            parser.error('FAST-LIVO2 needs recorded input topics: ' + ', '.join(missing))
    command = launch_command(args, root, fusion)
    os.environ['ROS_DOMAIN_ID'] = ros_domain_id()
    if args.mode == 'localization' and args.bag is None:
        from localization_session import supervise_localization
        return supervise_localization(command)
    env = dict(os.environ)
    launch = subprocess.Popen(command, env=env, start_new_session=True)
    player = None
    node = None
    try:
        if args.bag is None:
            return launch.wait()
        import rclpy
        from rclpy.action import ActionClient
        from robocon_interfaces.action import Relocalize
        from robocon_interfaces.msg import LocalizationQuality
        from std_srvs.srv import Trigger
        rclpy.init()
        node = rclpy.create_node('slam_replay_driver')
        commits = {'relocalization': 0, 'static_map': 0}
        if args.mode == 'mapping':
            client = node.create_client(Trigger, '/mapping/save')
            ready = client.wait_for_service(timeout_sec=30.0)
        else:
            def observe_match(quality: LocalizationQuality) -> None:
                if quality.accepted and quality.tf_committed and quality.source in commits:
                    commits[quality.source] += 1

            node.create_subscription(LocalizationQuality, '/localization/quality', observe_match, 50)
            client = ActionClient(node, Relocalize, '/localization/relocalize')
            ready = client.wait_for_server(timeout_sec=30.0)
        if not ready:
            raise RuntimeError('SLAM node did not start')
        if fusion is not None:
            deadline = time.monotonic() + 30
            while not all(node.count_subscribers(topic) for topic in
                          (*COLOR_TOPICS, '/fusion/input/color_rect')):
                if launch.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError('FAST-LIVO2 image input pipeline did not start')
                rclpy.spin_once(node, timeout_sec=0.1)
        player = subprocess.Popen(['ros2', 'bag', 'play', str(args.bag), '--clock', '100',
                                   '--disable-keyboard-controls', '--topics', *topics],
                                  env=env, start_new_session=True)
        while player.poll() is None and launch.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.2)
        if launch.poll() is not None:
            raise RuntimeError(f'SLAM launch ended before replay: {launch.returncode}')
        if player.returncode != 0:
            raise RuntimeError(f'Bag player failed: {player.returncode}')
        time.sleep(2.0)
        if args.mode == 'mapping':
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=60.0)
            if not future.done():
                raise TimeoutError('Map save did not complete')
            response = future.result()
            if not response.success:
                raise RuntimeError(response.message)
            print('Map saved to ' + response.message, flush=True)
        else:
            anchors, updates = commits['relocalization'], commits['static_map']
            print(f'Localization TF commits: {anchors} anchors, {updates} continuous updates', flush=True)
            if not anchors or not updates:
                raise RuntimeError('Replay did not establish and continuously update a map anchor')
        return 0
    except KeyboardInterrupt:
        return 130
    finally:
        for process in [player, launch]:
            if process is not None and process.poll() is None:
                # ROS launch stops its own nodes. Signal the supervisor once so
                # the nodes do not also receive a second SIGINT from this wrapper.
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=75 if process is launch and args.mode == 'mapping' else 10)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=5)
        if node is not None:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
