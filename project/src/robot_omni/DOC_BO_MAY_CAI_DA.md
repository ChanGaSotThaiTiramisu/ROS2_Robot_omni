# Update this path to where your models folder actually sits
ĐIỀU 1:
Gõ trên terminal: nano ~/.bashrc
thêm dòng này vào cuối file nhớ thay <path_to_your_pkg> thành của you
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:<path_to_your_pkg>/models

xong đóng terminal đi mở terminal mới
ĐIỀU 2:
vào urdf/omni_base.urdf
sửa dòng <parameters>/home/nhan/Documents/ros/project/src/robot_omni/config/configuration.yaml</parameters> thành đường dẫn của you

ĐIỀU 3:
sudo apt install ros-jazzy-twist-stamper

ĐIỀU 4:
launch file hopistal_gazebo_control.launch.py

ĐIỀU 5:
cd đến đường dẫn workspace gõ, chmod +x *.sh
/////////////////////////////////////////////////////////////



Cách chạy:
Mở terminal trong vscode -> bash1: ./run_robot_omni.sh -> +bash2 ->./run_nav2.sh -> +bash3 -> ./render_map.sh(bắt buộc).

Muốn chức năng nào thì chạy chức năng đó:

+ Điều khiển bằng bàn phím.

+bash -> ./run_keyboard.sh
+ Cho robot đi 1 phòng dựa trên rooms.yaml.
Dùng:

+bash -> ./go_to_room.sh room1

+ Cho robot đi chuỗi phòng (đầu vào là nhiều tên phòng).
Dùng:

+bash -> ./go_to_rooms.sh room1 room3 room7

+ Hủy goal đang chạy + dừng robot + clear path.
Dùng:u

+bash -> ./cancel_goal.sh

+ Kill toàn bộ tiến trình ROS/Gazebo/RViz liên quan.can
Dùng:

+bash -> ./stop.sh
***********************CÓ THỂ CHẠY CHUỖI ĐIỂM TRỰC TIẾP TRÊN RVIZ (KHÔNG CẦN FILE .sh) (muốn biết liên hệ Qui)*****************

Nếu lỗi:
“Permission denied”.

Chạy một lần:
chmod +x go_to_rooms.sh
Rồi dùng:
./go_to_rooms.sh room1 room3 room7
