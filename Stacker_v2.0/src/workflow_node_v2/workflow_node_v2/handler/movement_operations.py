import pickle
import subprocess
from workflow_node_v2.byd_states.current_location import get_current_pose
from workflow_node_v2.handler.helpers import find_path_and_angles_between_points, filter_points_within_radius, find_left_or_right_dock, generate_spline_path, drive_rs_path, generate_rs_path, run_command_with_retry

# movement_operations.py
def movement_operation(handler) -> bool:
    """
    Perform movement to the 'movement' location configured in handler.
    Uses handler.G_loaded, handler.movement, handler.left_easy_dock, etc.
    Return True on success, False on failure.
    """
    # example usage:
    movement_id = handler.movement
    G = handler.G_loaded
    point1 = get_current_pose()[:2]
    point2 = handler.dock_location[:2] #smart selection of easy dock 
    path_coords_with_quaternions, path_in_nodes = find_path_and_angles_between_points(G, point1, point2)
    path_coords_with_quaternions = filter_points_within_radius(point1, path_coords_with_quaternions, 2.0)
    path_coords_with_quaternions = filter_points_within_radius(point2, path_coords_with_quaternions, 2.0)
    # if self.operation_state < '1':
    if len(path_coords_with_quaternions) != 0:
        end_easy_dock = find_left_or_right_dock(handler.left_easy_dock, handler.right_easy_dock, handler.dock_location, path_coords_with_quaternions[-1], is_last_pose=True)
        waypoints = []
        waypoints.append(get_current_pose())

        for waypoint in path_coords_with_quaternions:
            waypoints.append(waypoint)
        
        waypoints.append(end_easy_dock)
        # waypoints.append(self.dock_location)
        # waypoints.append(self.dock_station_end_line)
        ##Generate spline path using waypoints
        spline_path = generate_spline_path(waypoints[0], waypoints[1:], scale=handler._params_spline_path['scale'], runway_length=handler._params_spline_path['runway_length'], spacing=handler._params_spline_path['spacing'], runway_steps = handler._params_spline_path['runway_steps'])

        with open('/home/fbots/fb_stacker_ws/src/workflow_node/workflow_node/constructed_rs_path_in_nodes.pkl', 'wb') as file:
            pickle.dump(path_in_nodes, file)

        with open(handler.constructed_rs_path, 'wb') as file:
            pickle.dump(spline_path, file)

        result = subprocess.run(["ros2", "run", "nmpc_controller", "nmpc_controller_v2_fast",
        "--path_file", handler.constructed_rs_path
        ], capture_output=True, text=True)

    else:
        current_pose = get_current_pose()
        end_easy_dock = find_left_or_right_dock(handler.left_easy_dock, handler.right_easy_dock, handler.dock_location, current_pose, is_last_pose=True)
        
        waypoints = []
        waypoints.append(current_pose)
        
        waypoints.append(end_easy_dock)
        ##Generate spline path using waypoints
        spline_path = generate_spline_path(waypoints[0], waypoints[1:])
        
        with open('/home/fbots/fb_stacker_ws/src/workflow_node/workflow_node/constructed_rs_path_in_nodes.pkl', 'wb') as file:
            pickle.dump(path_in_nodes, file)

        with open(handler.constructed_rs_path, 'wb') as file:
            pickle.dump(spline_path, file)

        result = subprocess.run(["ros2", "run", "nmpc_controller", "nmpc_controller_v2_fast",
        "--path_file", handler.constructed_rs_path
        ], capture_output=True, text=True)
    handler.mqtt_node.publish2topic('machine/task/status', 'operation_state=1')

    if handler.operation_state < '2':
        ##Generate path from easy dock to dock
        drive_rs_path(handler.dock_location, 'slow', adjust=True)
        handler.mqtt_node.publish2topic('machine/task/status', 'operation_state=2')

    rs_path = generate_rs_path(get_current_pose(), [handler.dock_location], turn_radius=0.75, rev_drive=False)

    with open('/home/fbots/fb_stacker_ws/src/workflow_node/workflow_node/constructed_rs_path.pkl', 'wb') as file:
        pickle.dump(rs_path, file)

    result = subprocess.run(["ros2", "run", "nmpc_controller", "nmpc_controller_v2_slow",
    "--path_file", "/home/fbots/fb_stacker_ws/src/workflow_node/workflow_node/constructed_rs_path.pkl"
    ], capture_output=True, text=True)

    command =["ros2", "run", "byd_pose_correction_node_cpp", "pose_correction_node", str(self.dock_location[0]), 
                            str(handler.dock_location[1]), str(handler.dock_location[2]),
                            str(handler.dock_location[3])]
    run_command_with_retry(command)

    return True


        