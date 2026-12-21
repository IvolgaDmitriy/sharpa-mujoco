"""End-to-end fixed-base check, optionally with the unmodified Sharpa ROS client."""
import sys
import time
import rclpy
from geometry_msgs.msg import PoseStamped, WrenchStamped
from sensor_msgs.msg import JointState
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
pub = node.create_publisher(JointState, prefix + 'joint_commands', 1)
reset = node.create_client(Trigger, prefix + 'reset')


def until(condition, timeout=5):
    end = time.monotonic() + timeout
    while not condition():
        if time.monotonic() >= end:
            raise TimeoutError(f'No expected ROS feedback, received {latest}')
        rclpy.spin_once(node, timeout_sec=0.02)


until(lambda: len(latest) == 3 and pub.get_subscription_count() and reset.service_is_ready())
assert not node.count_subscribers(prefix + 'base_command')
assert latest['base_pose'].pose.orientation.w == 1.
state = latest['joint_states']
assert len(state.position) == len(state.velocity) == len(state.effort) == 22
assert state.name[4] == 'thumb_DIP' and state.name[17] == 'pinky_CMC_FE'
target = [0.] * 22
target[5] = 0.48
if sdk:
    until(lambda: node.get_joint_states(hand='right') is not None)
    assert node.check_server_connection()
    node.send_joint_command(target, hand='right')
else:
    pub.publish(JointState(position=target, name=state.name))
until(lambda: abs(latest['joint_states'].position[5] - 0.48) < 0.04)
print('ROS command tracked, index MCP FE', latest['joint_states'].position[5])
for bad in (JointState(position=[0.] * 21), JointState(position=[0.] * 22, name=['bad'] * 22),
            JointState(position=[float('nan')] * 22)):
    pub.publish(bad)
    end = time.monotonic() + 0.1
    until(lambda: time.monotonic() > end)
    assert abs(latest['joint_states'].position[5] - 0.48) < 0.04
future = reset.call_async(Trigger.Request())
until(future.done)
assert future.result().success
until(lambda: abs(latest['joint_states'].position[5]) < 0.01)
print('Fixed ROS interface and reset passed')
node.destroy_node()
rclpy.shutdown()
