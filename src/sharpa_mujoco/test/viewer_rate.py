"""Detect a physics loop running at frame rate or bursting between slow frames."""
import time

import rclpy
from sensor_msgs.msg import JointState


def main():
    rclpy.init()
    node = rclpy.create_node('viewer_rate_check')
    stamps = []

    def sample(msg):
        stamp = msg.header.stamp
        stamps.append(stamp.sec * 1_000_000_000 + stamp.nanosec)

    node.create_subscription(JointState, 'wave/right/joint_states', sample, 256)
    deadline = time.monotonic() + 8
    try:
        while not stamps or stamps[-1] - stamps[0] < 2_000_000_000:
            if time.monotonic() > deadline:
                raise TimeoutError('Missing joint feedback with viewer enabled')
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    # Use publisher timestamps so subscriber scheduling does not affect the intervals.
    intervals = [b - a for a, b in zip(stamps, stamps[1:])]
    rate = len(intervals) * 1e9 / sum(intervals)
    regular = sum(500_000 <= dt <= 4_000_000 for dt in intervals) / len(intervals)
    print(f'Viewer enabled: {rate:.1f} Hz, {regular:.1%} of steps within 0.5–4 ms')
    if rate < 400 or regular < 0.7:
        raise RuntimeError('Joint state updates slowed or bunched up while rendering')


if __name__ == '__main__':
    main()
