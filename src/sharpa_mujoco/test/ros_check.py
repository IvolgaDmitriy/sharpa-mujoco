"""End-to-end MIT command check and optional Sharpa ROS feedback check."""
import sys
import time
import rclpy
from geometry_msgs.msg import PoseStamped, WrenchStamped
from sensor_msgs.msg import JointState
from sharpa_mujoco.msg import MitCommand
from std_srvs.srv import Trigger

rclpy.init(args=[])
sdk = '--sdk' in sys.argv
if sdk:
    from wave_ros_client import WaveRosClient
    node = WaveRosClient(hand='right', verbose=False)
else:
    node = rclpy.create_node('w01_check')
prefix = 'wave/right/'
latest = {}
for key, kind in [('joint_states', JointState), ('base_pose', PoseStamped),
                  ('tactile/index/force6d', WrenchStamped)]:
    node.create_subscription(kind, prefix + key, lambda msg, k=key: latest.update({k: msg}), 1)
reset = node.create_client(Trigger, prefix + 'reset')


def until(condition, timeout=5):
    end = time.monotonic() + timeout
    while not condition():
        if time.monotonic() >= end:
            raise TimeoutError(f'No expected ROS feedback, received {latest}')
        rclpy.spin_once(node, timeout_sec=0.02)


until(lambda: len(latest) == 3 and reset.service_is_ready())
assert not node.count_subscribers(prefix + 'base_command')
assert latest['base_pose'].pose.orientation.w == 1.
state = latest['joint_states']
assert len(state.position) == len(state.velocity) == len(state.effort) == 22
assert state.name[4] == 'thumb_DIP' and state.name[17] == 'pinky_CMC_FE'
if sdk:
    until(lambda: node.get_joint_states(hand='right') is not None)
    assert node.get_joint_states(hand='right').name == state.name
    print('Sharpa ROS client received W01 feedback')
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0)

pub = node.create_publisher(MitCommand, prefix + 'joint_commands', 1)
until(lambda: pub.get_subscription_count())
types = dict(node.get_topic_names_and_types())
assert types['/wave/right/joint_commands'] == ['sharpa_mujoco/msg/MitCommand']
cmd = MitCommand(name=state.name, kp=[5.] * 22, kd=[0.2] * 22)
cmd.q_des[5] = 0.48
pub.publish(cmd)
until(lambda: abs(latest['joint_states'].position[5] - 0.48) < 0.04)
print('MIT command tracked, index MCP FE', latest['joint_states'].position[5])
for field, value in [('name', ['bad'] * 22), ('dq_des', [float('nan')] * 22),
                     ('kp', [-1.] * 22), ('feed_forward', [float('inf')] * 22)]:
    bad = MitCommand(kp=[5.] * 22, kd=[0.2] * 22)
    setattr(bad, field, value)
    pub.publish(bad)
    end = time.monotonic() + 0.05
    until(lambda: time.monotonic() > end)
    assert abs(latest['joint_states'].position[5] - 0.48) < 0.04

# Test the complete command against measured feedback, including nonzero velocity and torque.
cmd.name = []
cmd.kp[5], cmd.kd[5] = 4., 0.15
cmd.dq_des[5], cmd.feed_forward[5] = 0.3, 0.025
pub.publish(cmd)


def torque_matches():
    msg = latest['joint_states']
    expected = (cmd.kp[5] * (cmd.q_des[5] - msg.position[5]) +
                cmd.kd[5] * (cmd.dq_des[5] - msg.velocity[5]) + cmd.feed_forward[5])
    return abs(msg.effort[5] - expected) < 1e-9


until(torque_matches)
cmd.kp[5] = cmd.kd[5] = 0.
pub.publish(cmd)
until(lambda: latest['joint_states'].effort[5] == 0.025)
until(lambda: latest['joint_states'].effort[5] != 0.025, timeout=2)
print('MIT torque and timeout hold passed')
future = reset.call_async(Trigger.Request())
until(future.done)
assert future.result().success
until(lambda: abs(latest['joint_states'].position[5]) < 0.01)
print('Fixed ROS interface and reset passed')
node.destroy_node()
rclpy.shutdown()
