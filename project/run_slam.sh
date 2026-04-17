cd /home/linh/project_huy/project
source install/setup.bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true slam_params_file:=/home/linh/project_huy/project/src/nav2_simple_navigation/config/mapper_params.yaml | grep ERROR
