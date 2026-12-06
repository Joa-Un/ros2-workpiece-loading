Demo usage:
cd /workspace
source install/setup.bash
colcon build
ros2 launch workpiece_bringup kinematic_controller.launch.py

Goal publisher:
cd /workspace
source install/setup.bash
ros2 run goal_publishers goal_pose_publisher.py 



Manual control switching
ros2 control switch_controllers \
  --deactivate potential_field_controller \
  --activate admittance_controller

ros2 control switch_controllers \
  --deactivate admittance_controller \
  --activate potential_field_controller





  Add here a section about each code file

  Workpiece task:
  - Sends target goal pose
  - updates goal_reached_topic
  - Creates and publishes obstacles data
  - control the gripper
  - switches between the two controllers
  - subscribers to goal_reached, wrench and joint_state_subscriber, so the state machine can decide when it can continue
  - listenes to tf_buffer and tf_listener to get the current TCP position from robots tf


CLock:
ros2 run ros_gz_bridge parameter_bridge   /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock