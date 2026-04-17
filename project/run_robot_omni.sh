cd /home/linh/project_huy/project
colcon build --packages-select robot_omni
source install/setup.bash
ros2 launch robot_omni hopistal_gazebo_control.launch.py