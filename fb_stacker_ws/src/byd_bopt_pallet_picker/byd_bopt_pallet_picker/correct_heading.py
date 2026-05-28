import pickle
import time
import numpy as np
import rclpy
from rclpy.node import Node
import subprocess
import sys
import os

ws_path = os.getenv('WS_PATH')

class HeadingCorrectionNode(Node):
    def __init__(self, correction_distance):
        super().__init__('heading_correction_node')
        self.correction_distance = correction_distance

    def find_nearest_key(self,lookup_table, position):
        nearest_key = None
        min_position_difference = float('inf')

        for key in lookup_table.keys():
            # Calculate the Euclidean distance between the positions
            position_difference = np.sqrt((key[0] - position[0]) ** 2 + (key[1] - position[1]) ** 2)

            # Check if this difference is the smallest we've seen so far
            if position_difference < min_position_difference:
                min_position_difference = position_difference
                nearest_key = key

        print(f"Minimum position difference: {min_position_difference}")
        return nearest_key

    def correct_heading(self):
        # Assuming you have some command-line tool 'correct_heading_tool' that takes the correction distance as an argument.

        with open(ws_path + 'src/task_allocator/byd_task_allocator/lookup_table.pkl', 'rb') as f:
            loaded_lookup_table = pickle.load(f)
        
        position = (0.15, self.correction_distance/2)

        nearest_key = self.find_nearest_key(loaded_lookup_table, position)

        if nearest_key is None:
            print("No solution found within given tolerances.")
        else:
            print("Nearest key:", nearest_key)
            steering_angle = np.rad2deg(loaded_lookup_table[nearest_key][0])
            vel = loaded_lookup_table[nearest_key][1]
            dist = loaded_lookup_table[nearest_key][2] 

        # drive back
        subprocess.run(["ros2", "run", "byd_pose_correction_node_cpp", "precise_control_node", "my_node", "--ros-args", "-p", "initial_velocity:=" + str(-vel), "-p", "initial_steering_angle:=" + str(0.0), "-p", "target_distance:=" + str(0.3)])

        subprocess.run(["ros2", "run", "byd_pose_correction_node_cpp", "precise_control_node", "my_node", "--ros-args", "-p", "initial_velocity:=" + str(vel), "-p", "initial_steering_angle:=" + str(steering_angle), "-p", "target_distance:=" + str(dist)])
        # time.sleep(1)
        subprocess.run(["ros2", "run", "byd_pose_correction_node_cpp", "precise_control_node", "my_node", "--ros-args", "-p", "initial_velocity:=" + str(vel), "-p", "initial_steering_angle:=" + str(-steering_angle), "-p", "target_distance:=" + str(dist)])


def main(args=None):
    rclpy.init(args=args)

    if len(sys.argv) < 2:
        print("Usage: ros2 run <your_package_name> correct_heading correction_distance")
        return

    correction_distance = float(sys.argv[1])

    heading_correction_node = HeadingCorrectionNode(correction_distance)
    heading_correction_node.correct_heading()

    # while rclpy.ok():
    #     rclpy.spin_once(heading_correction_node)

    heading_correction_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
