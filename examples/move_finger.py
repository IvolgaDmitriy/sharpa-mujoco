"""Bend the simulated right index finger and verify its measured position."""

import time

import rclpy
from sensor_msgs.msg import JointState
from sharpa_mujoco.msg import MitCommand


def main():
    rclpy.init()
    node = rclpy.create_node("move_finger")
    pub = node.create_publisher(MitCommand, "/wave/right/joint_commands", 1)
    target = 0.48  # radians
    sent = False
    reached = False

    def on_state(state):
        nonlocal sent, reached
        if state.header.frame_id != "sim_right" or not pub.get_subscription_count():
            return
        index = state.name.index("index_MCP_FE")
        if not sent:
            command = MitCommand(
                name=state.name,
                q_des=list(state.position),
                dq_des=[0.0] * 22,
                kp=[5.0] * 22,
                kd=[0.2] * 22,
                feed_forward=[0.0] * 22,
            )
            command.q_des[index] = target
            pub.publish(command)
            sent = True
        elif abs(state.position[index] - target) < 0.04:
            print(f"index_MCP_FE measured {state.position[index]:.3f} rad")
            reached = True

    node.create_subscription(JointState, "/wave/right/joint_states", on_state, 1)
    deadline = time.monotonic() + 5
    try:
        while not reached:
            if time.monotonic() >= deadline:
                raise TimeoutError("Check that the right-hand emulator is running and unpaused")
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
