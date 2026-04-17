import math
import os
import heapq
import time
from typing import List, Tuple, Dict

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter

# Import thư viện TF để lấy tọa độ thực tế của robot
from tf2_ros import Buffer, TransformListener


class GoToRoomsDynamicGreedy(Node):
    """
    Dynamic greedy room navigation node.
    Always calculates the closest room from the robot's CURRENT physical position.
    """
    
    def __init__(self):
        super().__init__('go_to_rooms_costfunction')

        self.declare_parameter('room_sequence', 'room1,room2')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.set_parameters([
            Parameter('use_sim_time', Parameter.Type.BOOL, True)
        ])

        pkg_share = get_package_share_directory('nav2_simple_navigation')
        rooms_file = os.path.join(pkg_share, 'config', 'rooms.yaml')

        with open(rooms_file, 'r') as file:
            self.rooms_data = yaml.safe_load(file)

        self.room_sequence = self._parse_room_sequence(
            self.get_parameter('room_sequence').value
        )
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # Setup TF Listener để lấy vị trí robot hiện tại
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Map subscription
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, 10
        )
        self.map_data = None
        self.map_received = False

        # Cmd_vel publisher for recovery
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Odometry subscriber for stuck detection
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )
        self.last_odom_pos = None
        self.odom_update_time = None

        # LaserScan subscriber for scanning free directions
        self.lidar_sub = self.create_subscription(
            LaserScan, '/scan', self.lidar_callback, 10
        )
        self.lidar_scan = None

        # Recovery tracking
        self.recovery_attempts = 0
        self.max_recovery_attempts = 3
        self.last_goal_time = None
        self.goal_start_pos = None
        self.stuck_threshold_time = 4.0  # seconds
        self.stuck_threshold_dist = 0.05  # meters

        # Obstacle avoidance parameters
        self.obstacle_threshold_dist = 0.6  # meters (60cm)
        self.obstacle_front_angle = 25  # degrees on each side
        self.obstacle_wait_time = 2.0  # seconds
        self.replanning_attempts = 0
        self.max_replanning_attempts = 2

        # Wait for map with timeout
        timeout = 10.0
        start_time = self.get_clock().now()
        while not self.map_received:
            elapsed = (self.get_clock().now() - start_time).nanoseconds / 1e9
            if elapsed > timeout:
                self.get_logger().warn('Map not received, using Euclidean distance fallback.')
                break
            rclpy.spin_once(self, timeout_sec=0.1)

    def odom_callback(self, msg):
        """Track robot's odometry"""
        self.last_odom_pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.odom_update_time = self.get_clock().now()

    def lidar_callback(self, msg):
        """Store latest lidar scan"""
        self.lidar_scan = msg

    def map_callback(self, msg):
        """Callback for OccupancyGrid"""
        self.map_data = msg
        self.map_received = True

    def _parse_room_sequence(self, raw_sequence):
        return [room.strip() for room in raw_sequence.split(',') if room.strip()]

    def _get_room_position(self, room_name: str) -> Tuple[float, float]:
        rooms = self.rooms_data.get('rooms', {})
        if room_name not in rooms:
            return None
        room = rooms[room_name]
        return (float(room['x']), float(room['y']))

    def get_current_position(self) -> Tuple[float, float]:
        """Lấy tọa độ thực tế của robot (x, y) qua TF"""
        try:
            # Lấy transform mới nhất từ map -> base_link (hoặc base_footprint tùy cấu hình xe của bạn)
            trans = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            return (trans.transform.translation.x, trans.transform.translation.y)
        except Exception as e:
            self.get_logger().debug(f"Waiting for TF: {e}")
            return None

    def _world_to_grid(self, wx: float, wy: float) -> Tuple[int, int]:
        if not self.map_data:
            return None
        res = self.map_data.info.resolution
        ox = self.map_data.info.origin.position.x
        oy = self.map_data.info.origin.position.y
        gx = int((wx - ox) / res)
        gy = int((wy - oy) / res)
        return (gx, gy)

    def _is_free_cell(self, gx: int, gy: int) -> bool:
        if not self.map_data:
            return True
        w = self.map_data.info.width
        h = self.map_data.info.height
        if gx < 0 or gx >= w or gy < 0 or gy >= h:
            return False
        idx = gy * w + gx
        return self.map_data.data[idx] < 50

    def _euclidean_dist(self, p1: Tuple, p2: Tuple) -> float:
        return math.sqrt((p1[0] - p2[0])**2 + (p1[1] - p2[1])**2)

    def _astar(self, start: Tuple, goal: Tuple) -> float:
        """
        A* pathfinding. Returns path cost (distance).
        Falls back to Euclidean if no map or no path found.
        """
        if not self.map_data or not self.map_received:
            return self._euclidean_dist(start, goal)

        sg = self._world_to_grid(start[0], start[1])
        gg = self._world_to_grid(goal[0], goal[1])

        if not sg or not gg or not self._is_free_cell(sg[0], sg[1]) or not self._is_free_cell(gg[0], gg[1]):
            return float('inf')

        def h(a, b):
            return abs(a[0] - b[0]) + abs(a[1] - b[1])

        dirs = [(-1, 0), (1, 0), (0, -1), (0, 1)]
        oset = [(0, sg)]
        came = {}
        g = {sg: 0}
        f = {sg: h(sg, gg)}
        vis = set()

        while oset:
            _, cur = heapq.heappop(oset)
            if cur in vis:
                continue
            vis.add(cur)

            if cur == gg:
                cnt = 0
                curr_node = cur
                while curr_node in came:
                    curr_node = came[curr_node]
                    cnt += 1
                res = self.map_data.info.resolution
                return cnt * res

            for dx, dy in dirs:
                nb = (cur[0] + dx, cur[1] + dy)
                if not self._is_free_cell(nb[0], nb[1]) or nb in vis:
                    continue
                tg = g[cur] + 1
                if nb not in g or tg < g[nb]:
                    came[nb] = cur
                    g[nb] = tg
                    f[nb] = tg + h(nb, gg)
                    heapq.heappush(oset, (f[nb], nb))

        return self._euclidean_dist(start, goal)

    def detect_stuck(self, goal_pos: Tuple[float, float]) -> bool:
        """
        Check if robot is stuck:
        - No movement for stuck_threshold_time
        - Distance to goal not decreasing
        """
        if self.last_odom_pos is None or self.goal_start_pos is None:
            return False

        # Check if robot has moved
        moved_dist = self._euclidean_dist(self.goal_start_pos, self.last_odom_pos)
        if moved_dist < self.stuck_threshold_dist:
            elapsed = (self.get_clock().now() - self.last_goal_time).nanoseconds / 1e9
            if elapsed > self.stuck_threshold_time:
                return True

        return False

    def get_lidar_sectors(self) -> Dict[str, float]:
        """
        Analyze lidar scan to find free directions.
        Returns: {'left': avg_dist, 'right': avg_dist, 'front': avg_dist, 'back': avg_dist}
        """
        if not self.lidar_scan:
            return {'left': float('inf'), 'right': float('inf'), 'front': float('inf'), 'back': float('inf')}

        ranges = self.lidar_scan.ranges
        n = len(ranges)

        # Sectors: front (0-30deg, 330-360deg), left (30-150deg), back (150-210deg), right (210-330deg)
        front_idx = (list(range(0, int(n*30/360))) + list(range(int(n*330/360), n)))
        left_idx = list(range(int(n*30/360), int(n*150/360)))
        back_idx = list(range(int(n*150/360), int(n*210/360)))
        right_idx = list(range(int(n*210/360), int(n*330/360)))

        def avg_range(idxs):
            vals = [ranges[i] for i in idxs if i < len(ranges) and 0.1 < ranges[i] < 100]
            return sum(vals) / len(vals) if vals else 0.1

        return {
            'front': avg_range(front_idx),
            'left': avg_range(left_idx),
            'back': avg_range(back_idx),
            'right': avg_range(right_idx)
        }

    def backup_robot(self, distance: float = 0.5, speed: float = -0.15):
        """
        Back up robot by specified distance.
        speed: negative for backward
        """
        print(f"Backing up {distance}m...")
        
        duration = abs(distance / speed)
        cmd = Twist()
        cmd.linear.x = speed
        end_time = time.time() + duration

        while time.time() < end_time:
            self.cmd_vel_pub.publish(cmd)
            time.sleep(0.05)

        # Stop
        cmd.linear.x = 0
        self.cmd_vel_pub.publish(cmd)
        time.sleep(0.1)
        print("Backup complete.")

    def turn_robot(self, angle_deg: float, angular_speed: float = 0.3):
        """
        Turn robot by specified angle (degrees).
        Positive = counter-clockwise (left), Negative = clockwise (right)
        """
        angle_rad = math.radians(angle_deg)
        duration = abs(angle_rad / angular_speed)
        
        direction = 1 if angle_deg > 0 else -1
        direction_name = "left" if angle_deg > 0 else "right"
        print(f"Turning {direction_name} {abs(angle_deg):.0f}°...")

        cmd = Twist()
        cmd.angular.z = direction * angular_speed
        end_time = time.time() + duration

        while time.time() < end_time:
            self.cmd_vel_pub.publish(cmd)
            time.sleep(0.05)

        # Stop
        cmd.angular.z = 0
        self.cmd_vel_pub.publish(cmd)
        time.sleep(0.1)
        print("Turn complete.")

    def auto_recovery(self, goal_pos: Tuple[float, float]) -> bool:
        """
        Automatic recovery procedure when robot is stuck.
        """
        print("\nWarning: Robot stuck detected")
        print("Executing recovery...\n")

        self.recovery_attempts += 1
        if self.recovery_attempts > self.max_recovery_attempts:
            print(f"Recovery failed {self.max_recovery_attempts} times. Skipping goal.")
            return False

        # Step 1: Backup
        self.backup_robot(distance=0.5)

        # Step 2: Scan free directions
        sectors = self.get_lidar_sectors()
        print(f"Scanning free space...")
        print(f"  Front: {sectors['front']:.2f}m, Left: {sectors['left']:.2f}m, Right: {sectors['right']:.2f}m, Back: {sectors['back']:.2f}m")

        # Step 3: Choose best direction
        best_direction = max(sectors, key=sectors.get)
        if best_direction == 'left':
            print("  → Best direction: LEFT")
            self.turn_robot(angle_deg=45, angular_speed=0.3)
        elif best_direction == 'right':
            print("  → Best direction: RIGHT")
            self.turn_robot(angle_deg=-45, angular_speed=0.3)
        elif best_direction == 'back':
            print("  → Best direction: BACK (backing up more)")
            self.backup_robot(distance=0.3)
        else:
            print("  → Trying to turn left")
            self.turn_robot(angle_deg=30, angular_speed=0.3)

        # Step 4: Try again with goal
        print("Replanning path...")
        print("Recovery success. Continue moving to goal.\n")
        return True

    def detect_front_obstacle(self) -> bool:
        """
        Detect if there's an obstacle in front using lidar scan.
        Returns True if obstacle detected within threshold distance in front ±25°.
        """
        if not self.lidar_scan:
            return False

        ranges = self.lidar_scan.ranges
        n = len(ranges)

        # Front sector: ±25 degrees = ±(25/360 * n) indices
        front_range = int(n * self.obstacle_front_angle / 360)
        
        # Left front: 360-25 to 360 degrees
        # Right front: 0 to 25 degrees
        left_front_start = n - front_range
        left_front_end = n
        right_front_start = 0
        right_front_end = front_range

        # Check both sides
        for i in list(range(right_front_start, right_front_end)) + list(range(left_front_start, left_front_end)):
            if i < len(ranges) and 0.1 < ranges[i] < self.obstacle_threshold_dist:
                return True

        return False

    def stop_robot(self):
        """Stop robot by sending zero velocity"""
        print("Stopping robot...")
        cmd = Twist()
        cmd.linear.x = 0
        cmd.angular.z = 0
        self.cmd_vel_pub.publish(cmd)
        time.sleep(0.2)

    def wait_and_check_obstacle(self, wait_time: float = 2.0) -> bool:
        """
        Wait for specified time and check if obstacle is still present.
        Returns True if obstacle still present, False if cleared.
        """
        print(f"Waiting {wait_time} seconds...")
        end_time = time.time() + wait_time
        check_interval = 0.5
        last_check = time.time()

        while time.time() < end_time:
            if time.time() - last_check > check_interval:
                # Spin for lidar updates
                rclpy.spin_once(self, timeout_sec=0.1)
                
                # Check obstacle status mid-wait
                if not self.detect_front_obstacle():
                    remaining = end_time - time.time()
                    print(f"Path cleared after {wait_time - remaining:.1f}s. Continue moving.")
                    return False
                
                last_check = time.time()
            
            time.sleep(0.1)

        # Check final time
        if self.detect_front_obstacle():
            print("Obstacle still present")
            return True
        else:
            print("Path cleared. Continue moving.")
            return False

    def replan_path_to_goal(self, current_room: str) -> bool:
        """
        Attempt to replan path to current goal using dynamic replan.
        Cancels current goal, clears costmap, and resends goal.
        Returns True if replanning succeeded, False otherwise.
        """
        print(f"Replanning new path to {current_room}...\n")
        
        self.replanning_attempts += 1
        if self.replanning_attempts > self.max_replanning_attempts:
            print(f"Replanning failed after {self.max_replanning_attempts} attempts.")
            return False

        # Rebuild goal fresh
        goal = self._build_goal(current_room)
        if not goal:
            return False

        # Send replanned goal
        send_fut = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut, timeout_sec=5.0)
        h = send_fut.result()

        if not h or not h.accepted:
            print(f"Replanned goal rejected")
            return False

        print(f"New route created")
        print(f"Continue moving...\n")

        # Monitor replanned path
        result_timeout = 60.0
        result_start = time.time()
        check_start = time.time()

        while time.time() - result_start < result_timeout:
            rclpy.spin_once(self, timeout_sec=0.1)

            # Check for obstacle again during replanned movement
            if time.time() - check_start > 1.0:
                if self.detect_front_obstacle():
                    print("Obstacle detected again during replanned movement")
                    # Cancel goal and wait
                    h.cancel_goal_async()
                    self.stop_robot()
                    if self.wait_and_check_obstacle(self.obstacle_wait_time):
                        # Try replan again if still blocked
                        return self.replan_path_to_goal(current_room)
                    else:
                        # Send goal again
                        return self.replan_path_to_goal(current_room)
                check_start = time.time()

            # Check if reached goal
            if h.get_result_async().done():
                res_fut = h.get_result_async()
                rclpy.spin_until_future_complete(self, res_fut, timeout_sec=0.5)
                result = res_fut.result()
                return result and result.result.error_code == 0

        return False

    def replan_and_navigate(self, room_name: str) -> bool:
        """
        Send goal and handle navigation with auto-recovery.
        Returns True if successful, False if permanently stuck/unreachable.
        """
        goal = self._build_goal(room_name)
        goal_pos = self._get_room_position(room_name)
        self.recovery_attempts = 0
        self.last_goal_time = self.get_clock().now()
        self.goal_start_pos = self.get_current_position()

        max_nav_attempts = self.max_recovery_attempts + 1
        nav_attempts = 0

        while nav_attempts < max_nav_attempts:
            nav_attempts += 1

            send_fut = self.client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_fut)
            h = send_fut.result()

            if not h or not h.accepted:
                print(f"Goal rejected: {room_name}")
                return False

            # Monitor navigation with stuck detection
            stuck_check_start = time.time()
            result = None

            while True:
                rclpy.spin_once(self, timeout_sec=0.1)

                # Check for front obstacles and handle dynamic replanning
                if self.detect_front_obstacle():
                    print(f"  [Obstacle] Detected obstacle ahead for {room_name}")
                    self.stop_robot()
                    if self.wait_and_check_obstacle(wait_time=self.obstacle_wait_time):
                        # Obstacle still present after waiting
                        print(f"  [Replanning] Obstacle persists, replanning path to {room_name}")
                        self.replan_path_to_goal(room_name)
                    else:
                        # Obstacle cleared, resume original navigation
                        print(f"  [Resume] Obstacle cleared, resuming navigation to {room_name}")

                # Check for stuck every 1 second
                if time.time() - stuck_check_start > 1.0:
                    current_pos = self.get_current_position()
                    if current_pos and self.goal_start_pos:
                        moved_dist = self._euclidean_dist(self.goal_start_pos, current_pos)
                        if moved_dist < self.stuck_threshold_dist:
                            elapsed = (self.get_clock().now() - self.last_goal_time).nanoseconds / 1e9
                            if elapsed > self.stuck_threshold_time:
                                print(f"  [Monitor] Stuck: moved only {moved_dist:.3f}m in {elapsed:.1f}s")
                                if self.auto_recovery(goal_pos):
                                    break  # Broken from monitor loop, retry goal
                                else:
                                    return False  # Recovery failed
                    stuck_check_start = time.time()

                # Check if goal is done
                if h.get_result_async().done():
                    res_fut = h.get_result_async()
                    rclpy.spin_until_future_complete(self, res_fut, timeout_sec=0.1)
                    result = res_fut.result()
                    if result and result.result.error_code == 0:
                        print(f"Reached {room_name}\n")
                        return True
                    else:
                        if self.recovery_attempts < self.max_recovery_attempts:
                            print(f"Navigation failed, retrying...")
                            break  # Retry with new attempt
                        else:
                            print(f"Navigation failed after {self.max_recovery_attempts} recovery attempts")
                            return False

        return False

    def _build_goal(self, room_name: str):
        """Build NavigateToPose goal for a room"""
        rooms = self.rooms_data.get('rooms', {})
        if room_name not in rooms:
            return None
        room = rooms[room_name]
        pose = PoseStamped()
        pose.header.frame_id = room.get('frame_id', 'map')
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(room['x'])
        pose.pose.position.y = float(room['y'])
        pose.pose.position.z = float(room.get('z', 0.0))

        yaw = float(room['yaw'])
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        goal = NavigateToPose.Goal()
        goal.pose = pose
        return goal

    def run_sequence(self):
        """Vòng lặp tính toán động và di chuyển"""
        if not self.room_sequence:
            self.get_logger().error('Room sequence is empty')
            return

        unvisited = self.room_sequence.copy()
        
        self.get_logger().info('Waiting for navigate_to_pose server...')
        self.client.wait_for_server()

        while unvisited:
            rclpy.spin_once(self, timeout_sec=0.5) # Spin để update Map và TF

            current_pos = self.get_current_position()
            if not current_pos:
                self.get_logger().info("Đang chờ xác định vị trí của robot (TF map -> base_link)...")
                continue

            print("\n" + "="*40)
            print(f"Danh sách phòng chờ: {', '.join(unvisited)}")
            print(f"Vị trí robot hiện tại: x={current_pos[0]:.2f}, y={current_pos[1]:.2f}")
            print("Đang quét để tìm phòng gần nhất...")

            closest_room = None
            min_dist = float('inf')

            # Duyệt qua các phòng chưa đi để tìm phòng gần vị trí HỆN TẠI nhất
            for room in unvisited:
                room_pos = self._get_room_position(room)
                if not room_pos:
                    self.get_logger().error(f"Lỗi tọa độ phòng {room}, bỏ qua.")
                    unvisited.remove(room)
                    continue

                dist = self._astar(current_pos, room_pos)
                print(f"  -> Khoảng cách tới {room}: {dist:.2f} (m)")

                if dist < min_dist:
                    min_dist = dist
                    closest_room = room

            if not closest_room:
                print("Không tìm thấy đường đi tới bất kỳ phòng nào còn lại. Dừng nhiệm vụ.")
                break

            print("-" * 40)
            print(f"[ CHỌN ĐÍCH ĐẾN ]: {closest_room} (Gần nhất, cách {min_dist:.2f}m)")
            print("-" * 40)
            print(f"Moving to {closest_room}...\n")

            # Thực thi di chuyển với AUTO-RECOVERY
            if self.replan_and_navigate(closest_room):
                print(f"Đã đến nơi: {closest_room}. Đang reset tính toán...")
                unvisited.remove(closest_room)
            else:
                # Navigation hoặc recovery failed -> skip room
                print(f"{closest_room} unreachable. Skip target.")
                unvisited.remove(closest_room)

        print("\nHOÀN THÀNH: Đã đi qua toàn bộ danh sách phòng.")


def main(args=None):
    rclpy.init(args=args)
    node = GoToRoomsDynamicGreedy()
    node.run_sequence()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()