# Vehicle geometric center. The header identifies the fixed initial vehicle frame.
std_msgs/Header header
geometry_msgs/Point position           # m
geometry_msgs/Vector3 linear_velocity  # m/s
geometry_msgs/Vector3 body_linear_velocity  # m/s in current vehicle FLU axes
