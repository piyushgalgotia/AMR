from workflow_node_v2.byd_states.current_location import get_current_pose
import math
import networkx as nx
import numpy as np
from scipy.interpolate import CubicSpline
from rsplan import planner
import subprocess
import pickle
import time
import workflow_node_v2.config.global_config as global_config

def is_movement_needed(handler):
    gap_from_dock = euclidean_distance(get_current_pose(), handler.dock_location)
    if gap_from_dock > global_config.CONFIG.thresholds.movement_gap:
        return True
    else:
        return False
    
def euclidean_distance(pose1, pose2):

    dx = pose1[0] - pose2[0]
    dy = pose1[1] - pose2[1]

    distance = math.sqrt(dx**2 + dy**2)
    return distance

def euler_to_quaternion(roll, pitch, yaw):
    """
    Convert an Euler angle to a quaternion.
    
    Input
        :param roll: The roll (rotation around x-axis) angle in radians.
        :param pitch: The pitch (rotation around y-axis) angle in radians.
        :param yaw: The yaw (rotation around z-axis) angle in radians.
    
    Output
        :return qx, qy, qz, qw: The orientation in quaternion [x,y,z,w] format
    """
    qx = np.sin(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) - np.cos(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
    qy = np.cos(roll/2) * np.sin(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.cos(pitch/2) * np.sin(yaw/2)
    qz = np.cos(roll/2) * np.cos(pitch/2) * np.sin(yaw/2) - np.sin(roll/2) * np.sin(pitch/2) * np.cos(yaw/2)
    qw = np.cos(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
    
    return [qx, qy, qz, qw]

def quaternion_to_euler(w, x, y, z):
    """
    Convert a quaternion to Euler angles (roll, pitch, yaw).
    """
    # Roll (x-axis rotation)
    t0 = 2.0 * (w * x + y * z)
    t1 = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(t0, t1)
    
    # Pitch (y-axis rotation)
    t2 = 2.0 * (w * y - z * x)
    t2 = 1.0 if t2 > 1.0 else t2
    t2 = -1.0 if t2 < -1.0 else t2
    pitch = math.asin(t2)
    
    # Yaw (z-axis rotation)
    t3 = 2.0 * (w * z + x * y)
    t4 = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(t3, t4)
    
    return (roll), (pitch), (yaw)   

def find_path_and_angles_between_points(G, point1, point2):
    # Function to calculate Euclidean distance
    def euclidean_distance(coord1, coord2):
        return math.sqrt((coord1[0] - coord2[0]) ** 2 + (coord1[1] - coord2[1]) ** 2)

    # Finding the closest node to a given point
    def closest_node(G, point):
        min_distance = float('inf')
        closest = None
        print(G.nodes)
        for node, data in G.nodes(data=True):
            pos = data['position']
            distance = euclidean_distance(pos, point)
            if distance < min_distance:
                min_distance = distance
                closest = node
        return closest

    # Identify closest nodes to the input points
    node1 = closest_node(G, point1)
    node2 = closest_node(G, point2)
    print(f'Closest node to point1 {point1} is {node1}')
    print(f'Closest node to point2 {point2} is {node2}')
    # try:
    #     with open("/home/fbots/fb_stacker_ws/src/workflow_node/workflow_node/path_list.json", "r") as f:  # Use the same path you saved to
    #         data = json.load(f)
    #         path = data.get("path", [])
    #         print(f'Loaded path: {path}')
    # except Exception as e:
    #     self.get_logger().error(f"Failed to load path_list from file: {e}")
    # Find the shortest path between these two nodes
    path = nx.shortest_path(G, source=node1, target=node2)
    

    path_coords = [G.nodes[node]['position'] for node in path]
    # Calculate angles between successive coordinates
    path_coords_with_quaternions = []
    for i in range(len(path_coords) - 1):
        start = path_coords[i]
        end = path_coords[i+1]
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        angle_rad = math.atan2(dy, dx)
        angle_rad += math.pi
        quaternion = euler_to_quaternion(0, 0, angle_rad)
        path_coords_with_quaternions.append((start, quaternion[-2:]))

    # Add the last point with the last quaternion used
    if path_coords_with_quaternions:
        last_quaternion = path_coords_with_quaternions[-1][1]
        path_coords_with_quaternions.append((path_coords[-1], last_quaternion))

    l = []
    for coord, quaternion in path_coords_with_quaternions:
        l.append(list(coord) + list(quaternion))

    path_coords_with_quaternions = l
    return path_coords_with_quaternions, path



def filter_points_within_radius(location_to_compare, points, radius):
    """
    Filters out points that lie within a certain radius of the given location.
    
    Args:
    - location_to_compare (list): The reference location in the format [x, y, z, w].
    - points (list of lists): A list of points where each point is [x, y, z, w].
    - radius (float): The radius within which points will be removed.
    
    Returns:
    - list of lists: The filtered list of points that lie outside the given radius.
    """
    x, y = location_to_compare[0], location_to_compare[1]  # Extract x, y from location_to_compare
    filtered_points = []
    for point in points:
        point_x, point_y = point[0], point[1]
        distance = math.sqrt((point_x - x)**2 + (point_y - y)**2)
        if distance > radius:
            filtered_points.append(point)
    return filtered_points


def find_left_or_right_dock(left_dock_pose, right_dock_pose, dock_pose, pose_to_compare, is_last_pose):

        def orientation_difference_deg(q1, q2):
            angle1 = math.degrees(quaternion_to_euler(q1[1], 0, 0, q1[0])[2])
            angle2 = math.degrees(quaternion_to_euler(q2[1], 0, 0, q2[0])[2])
            print(angle1, angle2, '====================')
            diff = abs(angle1 - angle2) % 360
            return min(diff, 360 - diff)  # Ensure the difference is within [0, 180]

        start = dock_pose
        end = pose_to_compare
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        angle_rad = math.atan2(dy, dx)
        if is_last_pose == False:
            angle_rad += math.pi
        quaternion = euler_to_quaternion(0, 0, angle_rad)

        # Calculate Euler angles (in degrees) for debug
        euler_angle_deg = math.degrees(angle_rad) % 360

        last_orientation = quaternion[2:]  # Assuming quaternion z, w components
        left_orientation = left_dock_pose[2:]
        right_orientation = right_dock_pose[2:]

        # Convert dock orientations to degrees for debug
        left_dock_euler_deg = math.degrees(quaternion_to_euler(left_orientation[1], 0,0, left_orientation[0])[2])
        right_dock_euler_deg = math.degrees(quaternion_to_euler(right_orientation[1], 0,0, right_orientation[0])[2])

        last_orientation_deg = math.degrees(quaternion_to_euler(last_orientation[1], 0,0, last_orientation[0])[2])
       

        left_diff = orientation_difference_deg(last_orientation, left_orientation)
        right_diff = orientation_difference_deg(last_orientation, right_orientation)

        # Debug Statements
        print(f"Dock-Pose to Compare Vector: dx = {dx}, dy = {dy}")
        print(f"Calculated Angle (radians): {angle_rad}")
        print(f"Calculated Angle (degrees): {euler_angle_deg}")
        print(f"Last Orientation (quaternion): {last_orientation}, Euler Degrees: {last_orientation_deg}")
        print(f"Left Dock Orientation (quaternion): {left_orientation}, Euler Degrees: {left_dock_euler_deg}")
        print(f"Right Dock Orientation (quaternion): {right_orientation}, Euler Degrees: {right_dock_euler_deg}")
        print(f"Left Dock Difference: {left_diff}")
        print(f"Right Dock Difference: {right_diff}")

        if left_diff < right_diff:
            print("Choosing left dock")
            return left_dock_pose
        else:
            print("Choosing right dock")
            return right_dock_pose


def generate_spline_path(start_pose, graph_path, scale=1.0, runway_length=0.0, spacing=0.01, runway_steps= 20):
    """
    Generates a smoothed path using cubic splines and appends a runway.

    Parameters:
        start_pose (tuple): The starting pose (x, y, orientation quaternion).
        graph_path (list):  List of waypoints as tuples/lists [(x, y, qz, qw), ...].
        scale (float):       Scaling factor for coordinates.
        runway_length (float): Length of the runway to append at the end.
        spacing (float):    Desired spacing between sample points along the path.

    Returns:
        list of tuples: List of waypoints as (x, y) tuples.
    """

    # Ensure the start is the first waypoint
    graph_path.insert(0, start_pose)

    # Extract coordinates (scaled)
    points = [(wp[0] * scale, wp[1] * scale) for wp in graph_path]
    unique_points = [points[0]]
    for p in points[1:]:
        if p != unique_points[-1]:
            unique_points.append(p)
        else:
            print(f"Duplicate point {p} removed.")
    points = unique_points
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]

    # If there's only one point or none, no spline to create
    if len(points) < 2:
        print("Not enough points to generate a spline.")
        return points

    # Parameterize by cumulative distance along the path
    distances = [0.0]
    for i in range(1, len(points)):
        dist = math.hypot(points[i][0] - points[i-1][0],
                        points[i][1] - points[i-1][1])
        distances.append(distances[-1] + dist)
    total_dist = distances[-1]

    # Extract the orientation of the last waypoint to compute the slope
    # Assuming quaternion in the form (qz, qw)
    last_wp = graph_path[-1]
    qz, qw = last_wp[2], last_wp[3]

    # Convert quaternion to euler angles to get final yaw
    # For example, you might already have a helper like:
    # final_yaw = self.quaternion_to_euler(qw, 0, 0, qz)[2]
    # Here is a dummy example for yaw only:
    # (Replace this with your own quaternion->yaw function)
    final_yaw = quaternion_to_euler(qw, 0, 0, qz)[2] + math.pi

    # We want the boundary condition derivative at the start to be 0 
    # (tangent = 0) and at the end to match final_yaw
    final_slope_x = math.cos(final_yaw)
    final_slope_y = math.sin(final_yaw)

    # Create cubic splines for x and y as functions of distance
    cs_x = CubicSpline(distances, xs, bc_type=((1, 0), (1, final_slope_x)))
    cs_y = CubicSpline(distances, ys, bc_type=((1, 0), (1, final_slope_y)))

    # ----------------------------------------------------------------
    #    SAMPLE THE SPLINE BASED ON THE DESIRED SPACING
    # ----------------------------------------------------------------
    # Instead of a fixed number of samples, we'll create a distance array
    # with increments of 'spacing' until we cover total_dist.
    # For example, if spacing=0.01, then we get a point every 0.01 (units).
    sample_distances = np.arange(0, total_dist, spacing)
    # Make sure we include the very last point (total_dist) exactly
    if sample_distances[-1] < total_dist:
        sample_distances = np.append(sample_distances, total_dist)

    # Evaluate spline at each distance
    smoothed_coords = []
    for d in sample_distances:
        x_val = cs_x(d)
        y_val = cs_y(d)
        smoothed_coords.append((float(x_val), float(y_val)))

    # ----------------------------------------------------------------
    #    ADD THE RUNWAY
    # ----------------------------------------------------------------
    # Compute final heading at the end of the path
    # If you want it strictly to match final_yaw, you can do so
    step_length = runway_length / runway_steps if runway_steps > 0 else 0.0

    if runway_length > 0:
        final_point = smoothed_coords[-1]
        for i in range(1, runway_steps + 1):
            x_new = final_point[0] + i * step_length * math.cos(final_yaw)
            y_new = final_point[1] + i * step_length * math.sin(final_yaw)
            smoothed_coords.append((float(x_new), float(y_new)))
    # print(smoothed_coords, 'asdjkladsjkldasjkldasjkladsjkl')
    return smoothed_coords       

def generate_rs_path(start_pose, graph_path, turn_radius, rev_drive, SCALE=1):
    
    rs_path_waypoints = []
    print('gp:::',graph_path)
    for waypoint in graph_path:
        if waypoint == graph_path[-1] and rev_drive == True:
            rs_path_waypoints.append([waypoint[0]*SCALE, waypoint[1]*SCALE, self.quaternion_to_euler(waypoint[3], 0, 0, waypoint[2])[2], turn_radius, 0.0*SCALE])
        elif waypoint == graph_path[-1] and rev_drive == False:
            rs_path_waypoints.append([waypoint[0]*SCALE, waypoint[1]*SCALE, self.quaternion_to_euler(waypoint[3], 0, 0, waypoint[2])[2], turn_radius, 0.0*SCALE])
        else:
            rs_path_waypoints.append([waypoint[0]*SCALE, waypoint[1]*SCALE, self.quaternion_to_euler(waypoint[3], 0, 0, waypoint[2])[2], turn_radius, 0.0])
    

    
    step_size = 0.01 * SCALE

    waypoints = []
    current_pose = (*start_pose[:2], self.quaternion_to_euler(start_pose[3],0,0, start_pose[2])[2])

    for end_pose in rs_path_waypoints:
        end_x, end_y, end_yaw, turn_radius, runway_length = end_pose
        end_pose_tuple = (end_x, end_y, end_yaw)
        path = planner.path(current_pose, end_pose_tuple, turn_radius, runway_length, step_size)
        waypoints.extend([(wp.x, wp.y) for wp in path.waypoints()])
        current_pose = end_pose_tuple

    return waypoints      

def drive_rs_path(location, drive_type, adjust=True):
    #drive back to dock
    rs_path = generate_rs_path(get_current_pose(), [location], turn_radius=rs_path_turn_radius, rev_drive=False, SCALE=rs_path_scale)

    with open(constructed_rs_path, 'wb') as file:
        pickle.dump(rs_path, file)
    
    result = subprocess.run(["ros2", "run", "nmpc_controller", "nmpc_controller_v2_" + drive_type,
    "--path_file", constructed_rs_path
    ], capture_output=True, text=True)

    if adjust == True:
        command =["ros2", "run", "byd_pose_correction_node_cpp", "pose_correction_node", str(location[0]), str(location[1]), str(location[2]),
                                str(location[3])]
        run_command_with_retry(command)
    
    return True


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