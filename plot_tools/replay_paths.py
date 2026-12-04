#!/usr/bin/env python3
"""Display saved odometry/reference paths in RViz; publishes visualization only."""
import argparse
import math
from pathlib import Path

from plot_tracking import full_reference, latest_csv, load_json, read_approach, read_tracking, WORKSPACE


def saved_paths(source):
    data = read_tracking(source)
    if data is None:
        raise ValueError('No tracking samples in this CSV; select a completed recorded run')
    metadata = load_json(source.with_suffix('.json'))
    frame = metadata.get('parameters', {}).get('odom_frame', 'odom')
    x, y = full_reference(data, metadata)
    desired = list(zip(x, y))
    approach = read_approach(source)
    actual = list(zip(approach['x'], approach['y'])) if approach is not None else []
    actual.extend(zip(data['x'], data['y']))
    return frame, desired, actual


def make_path(points, frame, stamp):
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path as RosPath
    message = RosPath()
    message.header.frame_id, message.header.stamp = frame, stamp
    for x, y in points:
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError('Non-finite path coordinates')
        pose = PoseStamped()
        pose.header.frame_id, pose.header.stamp = frame, stamp
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.w = 1.0
        message.poses.append(pose)
    return message


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', nargs='?', type=Path, help='Defaults to the newest tracking CSV')
    args = parser.parse_args()
    source = args.csv or latest_csv(WORKSPACE / 'hardware_results')
    try:
        if source is None:
            raise ValueError('No tracking CSV found')
        frame, desired, actual = saved_paths(source)
    except (ValueError, KeyError, OSError) as error:
        parser.error(str(error))

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from nav_msgs.msg import Path as RosPath
    rclpy.init(args=[])
    node = Node('sta_recorded_paths')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    # Deliberately separate from live controller topics; never publishes cmd_vel.
    publishers = [node.create_publisher(RosPath, '/sta_recorded/desired_path', qos),
                  node.create_publisher(RosPath, '/sta_recorded/actual_path', qos)]
    def publish():
        stamp = node.get_clock().now().to_msg()
        for publisher, points in zip(publishers, (desired, actual)):
            publisher.publish(make_path(points, frame, stamp))
    node.create_timer(1.0, publish)
    publish()
    print(f'Recorded CSV: {source.resolve()}', flush=True)
    print(f'Frame: {frame}; reference poses: {len(desired)}; odometry poses: {len(actual)}', flush=True)
    print('Publishing saved visualization paths only. No robot motion. Keep this terminal open.', flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
