import os
import sys
import time
import signal
import psutil
import subprocess
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Float64


# ------------------------------------------------------------
# KILL CHILD PROCESSES
# ------------------------------------------------------------
def kill_child_processes(parent_pid, sig=signal.SIGTERM):
    try:
        parent = psutil.Process(parent_pid)
    except psutil.NoSuchProcess:
        return

    children = parent.children(recursive=True)
    for child in children:
        try:
            child.terminate()
        except Exception:
            pass

    gone, alive = psutil.wait_procs(children, timeout=5)
    for p in alive:
        try:
            p.kill()
        except Exception:
            pass

def run_command_with_retry(command, timeout=45, max_retries=5, delay_between_retries=5):
    """
    Run a command with a timeout and retries. Terminates the process if it hangs.

    :param command: Command to run (list of strings)
    :param timeout: Timeout in seconds for the command
    :param max_retries: Maximum number of retries
    :param delay_between_retries: Delay in seconds between retries
    :return: subprocess.CompletedProcess object
    # Example usage
    command = ["ros2", "run", "your_package", "your_node"]
    try:
        result = run_command_with_retry(command)
        print(result.stdout)
    except Exception as e:
        print(str(e))
    """
    for attempt in range(max_retries):
        process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            output, error = process.communicate(timeout=timeout)
            return subprocess.CompletedProcess(process.args, process.returncode, output, error)
        except subprocess.TimeoutExpired:
            print(f"Command timed out (attempt {attempt + 1}/{max_retries}). Retrying in {delay_between_retries} seconds...")
            process.kill()
            process.wait()  # Ensure the process has terminated before retrying
            time.sleep(delay_between_retries)
    
    # If all retries fail, raise an exception
    raise Exception(f"Command '{' '.join(command)}' failed after {max_retries} retries.")

def kill_process_tree(pid, including_parent=True):
    parent = psutil.Process(pid)
    children = parent.children(recursive=True)
    for child in children:
        child.kill()
    psutil.wait_procs(children)
    if including_parent:
        parent.kill()
        parent.wait()

def clamp(value, minimum, maximum):
    return max(minimum, min(value, maximum))

# ------------------------------------------------------------
# EMERGENCY STOP HELPER
# ------------------------------------------------------------
class StopRobotHelper:
    """
    Publishes 0 velocity commands repeatedly to ensure the robot halts safely.
    Used inside signal handlers.
    """

    def __init__(self, node: Node):
        self.node = node

        # Publishers for stopping robot
        self.cmd_vel_pub = node.create_publisher(Twist, "/cmd_vel", 10)
        self.state_pub = node.create_publisher(String, "/state", 10)
        self.vel_pub = node.create_publisher(Float64, "/velocity", 10)
        self.steer_pub = node.create_publisher(Float64, "/steering_angle", 10)

        # Pre-built zero messages
        self.stop_twist = Twist()
        self.stop_twist.linear.x = 0.0
        self.stop_twist.angular.z = 0.0

        self.state_msg = String()
        self.state_msg.data = "auto"

        self.zero_float = Float64()
        self.zero_float.data = 0.0

    def stop_robot(self, iterations: int = 60, pause: float = 0.01):
        """Send zero velocity commands several times to guarantee stop."""
        logger = self.node.get_logger()
        logger.info("StopRobotHelper: Publishing emergency stop commands...")

        for _ in range(iterations):
            try:
                self.cmd_vel_pub.publish(self.stop_twist)
                self.state_pub.publish(self.state_msg)
                self.vel_pub.publish(self.zero_float)
                self.steer_pub.publish(self.zero_float)
            except Exception as e:
                logger.error(f"StopRobotHelper publishing failed: {e}")
            time.sleep(pause)

        logger.info("StopRobotHelper: Robot stop sequence completed.")


# ------------------------------------------------------------
# SIGNAL HANDLERS
# ------------------------------------------------------------
def create_signal_handlers(stop_helper: StopRobotHelper):
    """
    Registers SIGINT and SIGTERM handlers.
    Ensures robot stops safely and rclpy shuts down properly.
    """

    def _handle(sig, frame):
        logger = stop_helper.node.get_logger()
        logger.warn(f"[Signal] Caught signal {sig}. Initiating safe shutdown...")

        # 1. Stop robot safely
        try:
            stop_helper.stop_robot()
        except Exception as e:
            logger.error(f"Failed during stop_robot: {e}")

        # 2. Kill child processes
        try:
            kill_child_processes(os.getpid())
        except Exception as e:
            logger.error(f"Failed to kill child processes: {e}")

        # 3. Shutdown ROS2
        try:
            import rclpy
            logger.info("Shutting down rclpy...")
            rclpy.shutdown()
        except Exception:
            pass

        # 4. Exit
        logger.info("Exiting cleanly.")
        sys.exit(0)

    # Attach handlers
    signal.signal(signal.SIGINT, _handle)
    signal.signal(signal.SIGTERM, _handle)
