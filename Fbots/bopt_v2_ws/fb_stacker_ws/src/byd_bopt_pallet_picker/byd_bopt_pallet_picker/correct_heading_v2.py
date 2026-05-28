import pickle
import time
import numpy as np
import rclpy
from rclpy.node import Node
import subprocess
import sys
import os
import json

ws_path = os.getenv('WS_PATH')

class HeadingCorrectionNode(Node):
    def __init__(self, correction_distance):
        super().__init__('heading_correction_node')
        self.correction_distance = correction_distance

    def find_nearest_key(self,lookup_table, position): #update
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

        with open(ws_path + 'src/load_transporter_node/resource/lookup_table_1.36.pkl', 'rb') as f:
            loaded_lookup_table = pickle.load(f)
        backup_distance = 0.8 # adjust if robot going too far back, the farther back it is the lesser the steering angle required to correct
        position = (backup_distance, self.correction_distance)
        #If you want left-right motion uncomment belowleft-right motion uncomment below and comment above
        # position = (backup_distance/2, self.correction_distance/2)

        nearest_key = self.find_nearest_key(loaded_lookup_table, position)

        if nearest_key is None: 
            print("No solution found within given tolerances.")
        else:
            print("Nearest key:", nearest_key)
            steering_angle = np.rad2deg(loaded_lookup_table[nearest_key][0])
            vel = loaded_lookup_table[nearest_key][1]
            dist = loaded_lookup_table[nearest_key][2] 
        print('steering_angle', steering_angle)
        print('dist', dist)

        arcs_params = [backup_distance, 0.0, -0.2] + [dist, steering_angle, vel]
        #If you want left-right motion uncomment below and comment above
        #arcs_params = [backup_distance, 0.0, -0.2] + [dist, steering_angle, vel] + [dist, -steering_angle, vel]

        # Convert the arcs_params list to a string format suitable for the ROS 2 command
        arcs_param_str = json.dumps(arcs_params)

        # Construct the command as a list
        cmd = [
            "ros2", "run", "byd_pose_correction_node_cpp", "precise_control_node_v2",
            "--ros-args",
            "-p", "initial_velocity:=0.1",
            "-p", f"arcs:={arcs_param_str}"
        ]

        # Run the command
        result = subprocess.run(cmd, capture_output=True, text=True)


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
