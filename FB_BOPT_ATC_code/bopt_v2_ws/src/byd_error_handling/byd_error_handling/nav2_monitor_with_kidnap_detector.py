import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from collections import deque
import subprocess
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile, QoSReliabilityPolicy,QoSHistoryPolicy
import time
import psutil
from std_msgs.msg import String  

class Nav2MonitorWithKidnapDetector(Node):

    def __init__(self):
        super().__init__('nav2_monitor_with_kidnap_detector')

        # KidnapDetector properties
        self.history_length = 5
        self.kidnap_threshold = 1.5
        self.pose_history = deque(maxlen=self.history_length)
        qos_settings = QoSProfile(depth=10)
        qos_settings.reliability = QoSReliabilityPolicy.BEST_EFFORT
        self.pose_sub = self.create_subscription(PoseStamped, '/current_pose', self.pose_callback, qos_settings)
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.state_publisher = self.create_publisher(String, '/state', 10)
        self.stall_detection_duration = 10.0  # Duration in seconds to consider the robot stalled
        self.last_time_moved = self.get_clock().now()
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        # Nav2Monitor properties
        self.action_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        # self.create_timer(1.0, self.check_nav2_status)
        self.detected_kidnap_pose = None
        self.kidnapped_published = False
        self.post_kidnap_distance = 0.0  # Tracks distance moved since last kidnapping detection
        self.resumed_operation_distance = 0.5  # The distance at which we assume the robot has resumed normal operation


    def restart_nav2(self):
        cmd = ["ros2", "launch", "nav2_bringup", "bringup_launch.py", "use_sim_time:=False", "autostart:=True", "map:=src/byd_bopt/byd_bopt_navigation2/map/23_08_1cm_ware_map_final.yaml", "params_file:=src/byd_bopt/byd_bopt_navigation2/param/nav2_params.yaml"]
        cmd_str = ' '.join(cmd)
        subprocess.Popen(['gnome-terminal', '--', 'bash', '-c', cmd_str])
        # Allow some time for nav2 to fully initialize before setting the initial pose.
        # This can be adjusted or improved to be more robust, e.g., by listening for a specific nav2 service or topic to be available.
        time.sleep(20)
        self.publish_last_saved_pose()
    
    def restart_ta(self):
        cmd = ["pgrep", "-af", "byd_task_allocator"]
        process = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        stdout, _ = process.communicate()
        print(stdout)
        pid = int(stdout.split()[0])
        self.kill_process(pid)
        cmd = ["ros2", "run", "nav2_bringup", "byd_task_allocator", "byd_task_allocator"]
        cmd_str = ' '.join(cmd)
        subprocess.Popen(['gnome-terminal', '--', 'bash', '-c', cmd_str])
        



    def publish_last_saved_pose(self):
        if self.pose_history:
            last_saved_pose = self.pose_history[-1]
            initial_pose_msg = PoseWithCovarianceStamped()
            initial_pose_msg.header = last_saved_pose.header  # Use the header from the last saved pose
            initial_pose_msg.pose.pose = last_saved_pose.pose  # Set the pose
            # You may also want to set the covariance, here I'm setting it to zeros for the example
            initial_pose_msg.pose.covariance[0] = 0.5#x_covariance
            initial_pose_msg.pose.covariance[7] = 0.5#y_covariance
            initial_pose_msg.pose.covariance[35] = 0.2#theta_covariance
            self.initial_pose_pub.publish(initial_pose_msg)
            self.get_logger().info("Initial pose set using the last saved pose.")
        else:
            self.get_logger().warn("No last saved pose available to set as initial pose.")

    def stop_robot(self):
        stop_msg = Twist()  # Default Twist message has linear and angular velocities set to 0
        self.cmd_vel_pub.publish(stop_msg)
        self.get_logger().info("Sent stop command to robot.")


    # def check_nav2_status(self):
    #     """Check if nav2 is running."""
    #     for proc in psutil.process_iter(attrs=['pid', 'name']):
    #         try:
    #             if 'nav2' in proc.info['name']:  # Adjust this string based on the exact name of the nav2 process.
    #                 self.stop_robot()
    #                 self.restart_nav2()
    #                 return True
    #         except (psutil.NoSuchProcess, psutil.AccessDenied, psutil.ZombieProcess):
    #             pass
    #     return False
    #     # if not self.action_client.wait_for_server(timeout_sec=0.5):
    #     #     self.stop_robot()
    #     #     self.get_logger().warn('Nav2 seems to have crashed!')
    #     #     self.restart_nav2()

    def kill_process(self, pid):
        try:
            subprocess.Popen(["kill", "-9", str(pid)])
        except Exception as e:
            self.get_logger().error(f"Failed to kill process with PID {pid}: {e}")


    def check_nav2_status(self):
        cmd = ["pgrep", "-af", "/opt/ros/humble/bin/ros2 launch nav2_bringup bringup_launch.py"]
        process = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        stdout, _ = process.communicate()
        # print(stdout)

        # If the return code is non-zero, it means the process wasn't found
        if process.returncode != 0:
            self.stop_robot()
            self.get_logger().warn('Nav2 seems to have crashed or is not running!')
            self.restart_nav2()
            self.restart_ta()
        else:
            # Process was found, if you want to print/log this info, you can do so here
            self.get_logger().info(f'Nav2 is currently running with PID(s): {stdout.decode("utf-8")}')


    def pose_callback(self, msg):
        if self.pose_history:
            last_pose = self.pose_history[-1]
            distance = ((msg.pose.position.x - last_pose.pose.position.x) ** 2 + 
                        (msg.pose.position.y - last_pose.pose.position.y) ** 2) ** 0.5

            if distance > self.kidnap_threshold and not self.kidnapped_published:
                self.get_logger().warn("Potential kidnapping detected!")
                # Construct the PoseWithCovarianceStamped message
                initial_pose_msg = PoseWithCovarianceStamped()
                initial_pose_msg.header = last_pose.header  # Use the header from the last saved pose
                initial_pose_msg.pose.pose = last_pose.pose  # Set the pose
                # You may also want to set the covariance, here I'm setting it to zeros for the example
                initial_pose_msg.pose.covariance[0] = 0.125#x_covariance
                initial_pose_msg.pose.covariance[7] = 0.125#y_covariance
                initial_pose_msg.pose.covariance[35] = 0.1#theta_covariance
                
                
                # Stop the robot and publish the initial pose for 5 seconds
                stop_msg = Twist()
                stop_msg.linear.x = 0.0
                stop_msg.angular.z = 0.0
                state_msg = String()
                state_msg.data = 'auto'  # Set the desired state message

                start_time = self.get_clock().now()
                self.get_logger().info("Publishing old pose")
                published_initial_pose = False

                while (self.get_clock().now() - start_time).nanoseconds < 8e9:  # 5 seconds in nanoseconds
                    self.cmd_vel_pub.publish(stop_msg)
                    self.state_publisher.publish(state_msg)
                    if not published_initial_pose:
                        self.initial_pose_pub.publish(initial_pose_msg)
                        published_initial_pose = True
                self.get_logger().info("Done Publishing old pose")

                self.kidnapped_published = True
                self.post_kidnap_distance = 0.0
            
                # Clear the pose history so that new poses don't overwrite the reference
                self.pose_history.clear()
            
            elif self.kidnapped_published:
                self.post_kidnap_distance += distance
                if self.post_kidnap_distance >= self.resumed_operation_distance:
                    self.kidnapped_published = False
                    self.get_logger().info("Robot is assumed to have resumed normal operation.")
        

            if distance > 0.01:  # Assuming a small threshold like 1cm to consider it a movement
                self.last_time_moved = self.get_clock().now()

            current_time = self.get_clock().now()
            time_since_last_movement = (current_time - self.last_time_moved).nanoseconds / 1e9


            if time_since_last_movement > self.stall_detection_duration:
                self.get_logger().warn("Stall detected!")
                # Take any necessary action upon stall detection here
            
            if self.kidnapped_published == False:
                self.pose_history.append(msg)
        else:
            self.pose_history.append(msg)



def main(args=None):
    rclpy.init(args=args)
    node = Nav2MonitorWithKidnapDetector()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
