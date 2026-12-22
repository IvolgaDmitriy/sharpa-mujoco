# All arrays follow the W01 SDK joint order. Leave name empty or copy joint_states.name.
std_msgs/Header header
string[] name
float64[22] q_des         # rad
float64[22] dq_des        # rad/s
float64[22] kp            # N m/rad
float64[22] kd            # N m s/rad
float64[22] feed_forward  # N m
