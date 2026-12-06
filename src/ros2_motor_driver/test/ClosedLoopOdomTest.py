import csv
import math
import time
 
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
 
 
class DriveDistance(Node):
    def __init__(self, target_dist: float, speed: float, log_path: str):
        super().__init__('drive_distance_test')
 
        self.target = target_dist
        self.speed = speed
        self.start_pos = None
        self.done = False
        self.start_time = time.monotonic()
 
        # Latest known RPMs — updated whenever /motor_rpms publishes,
        # used to stamp whatever the most recent reading was onto each odom row.
        self.left_rpm = float('nan')
        self.right_rpm = float('nan')
 
        # --- CSV log setup ---
        self.log_path = log_path
        self.log_file = open(self.log_path, 'w', newline='')
        self.csv_writer = csv.writer(self.log_file)
        self.csv_writer.writerow([
            'elapsed_s', 'cmd_linear_x',
            'left_rpm', 'right_rpm',
            'odom_x', 'odom_y', 'odom_dist_from_start'
        ])
 
        # --- pub/sub ---
        self.cmd_pub = self.create_publisher(
            TwistStamped, '/diff_drive_controller/cmd_vel_unstamped', 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/diff_drive_controller/odom', self.odom_cb, 10)
        self.rpm_sub = self.create_subscription(
            Float64MultiArray, '/motor_rpms', self.rpm_cb, 10)
 
        # Command loop at 10 Hz
        self.cmd_timer = self.create_timer(0.1, self.cmd_cb)
 
        self.get_logger().info(
            f"Starting drive test: target={self.target} m, speed={self.speed} m/s, "
            f"logging to {self.log_path}")
 
    # ------------------------------------------------------------------
    def rpm_cb(self, msg: Float64MultiArray):
        if len(msg.data) >= 2:
            self.left_rpm, self.right_rpm = msg.data[0], msg.data[1]
 
    # ------------------------------------------------------------------
    def odom_cb(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
 
        if self.start_pos is None:
            self.start_pos = (x, y)
            return
 
        dist = math.hypot(x - self.start_pos[0], y - self.start_pos[1])
        elapsed = time.monotonic() - self.start_time
        cmd = 0.0 if self.done else self.speed
 
        # Log every odom message — this is your primary time-series record
        self.csv_writer.writerow([
            f"{elapsed:.3f}", f"{cmd:.3f}",
            f"{self.left_rpm:.2f}", f"{self.right_rpm:.2f}",
            f"{x:.4f}", f"{y:.4f}", f"{dist:.4f}"
        ])
        self.log_file.flush()  # write immediately so nothing is lost if it crashes
 
        if dist >= self.target and not self.done:
            self.done = True
            self.get_logger().info(f"Target reached: odom says {dist:.4f} m "
                                    f"(elapsed {elapsed:.2f}s)")
            self.stop()
 
    # ------------------------------------------------------------------
    def cmd_cb(self):
        if self.done:
            return
        msg = TwistStamped()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = self.speed
        self.cmd_pub.publish(msg)
 
    # ------------------------------------------------------------------
    def stop(self):
        msg = TwistStamped()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = 0.0
        self.cmd_pub.publish(msg)
        self.get_logger().info(f"Log written to {self.log_path} — "
                                f"now measure the physical distance with a tape "
                                f"and compare to the odom_dist_from_start value above.")
 
    def destroy_node(self):
        if not self.log_file.closed:
            self.log_file.close()
        super().destroy_node()
 
 
def main():
    rclpy.init()
 
    # --- edit these for your test ---
    TARGET_DIST = 0.5   # meters
    SPEED = 0.2          # m/s
    LOG_PATH = f"/tmp/drive_test_{int(time.time())}.csv"
 
    node = DriveDistance(TARGET_DIST, SPEED, LOG_PATH)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop()
    finally:
        node.destroy_node()
        rclpy.shutdown()
 
 
if __name__ == '__main__':
    main()

# sudo -E bash -c "source /opt/ros/humble/setup.bash && source ~/Desktop/Ros2_ws/install/setup.bash && python3  src/ros2_motor_driver/test/ClosedLoopOdomTest.py"