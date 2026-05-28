#!/usr/bin/env python3
import argparse
import os
import sys
import signal
import rclpy
from ament_index_python.packages import get_package_share_directory
from workflow_node_v2.utils.param_loader import load_node_params
from workflow_node_v2.utils.helpers import StopRobotHelper, create_signal_handlers, kill_child_processes
from workflow_node_v2.handler.workflow import WorkflowHandler

from workflow_node_v2.config.config_loader import dict_to_config
import workflow_node_v2.config.global_config as global_config





def main(argv=None):
    rclpy.init(args=argv)


    parser = argparse.ArgumentParser()
    parser.add_argument('--config-file', '-c', default='', help='Path to YAML config')
    parser.add_argument('movement', help='Movement identifier')
    parser.add_argument('action', help='Action identifier')
    parser.add_argument('state', nargs='?', default='0', help='State ID')
    parsed = parser.parse_args()


    # defaults
    defaults = {
    "database_path": "/map_details/piyush_demo_wn.db",
    "graphml_path": "/map_details/piyush_demo_waypoints.graphml",
    "constructed_rs_path": "config/constructed_rs_path.pkl",
    "robot_id": "EP_006",
    "mqtt_broker": "192.168.0.51",
    "robot_ip": "192.168.0.51",
    "parking_gap_threshold": 0.2,
    "movement_gap_threshold": 0.2,
    "rs_path_scale": 1,
    "rs_path_turn_radius": 0.75,
    "spline_path": {"scale": 1.0, "runway_length": 0.0, "spacing": 0.01, "runway_steps": 20},
    "parking_control": {"scale": 1, "step_size": 0.01},
    "pp_control": {"scale": 1, "step_size": 0.01},
    "robot_id": "EP_006",
    }


    params = load_node_params(defaults, ["workflow_node", "workflow_node"], parsed.config_file)

    config = dict_to_config(params) 
    global_config.set_config(config) 
    # Create a root node used for graceful stopping
    root_node = rclpy.create_node('stop_root')
    stop_helper = StopRobotHelper(root_node)


    # Install signal handlers
    create_signal_handlers(stop_helper)


    try:
    # Initialize workflow handler

        wh = WorkflowHandler(parsed.movement, parsed.action)
        wh.operation_state = parsed.state


        # Simple operations dict (expandable)
        operations = {
            1: wh.operation,
            # Future: 2: wh.docking, 
            # 3: wh.parking
        }


        start_point = int(wh.operation_state) if wh.operation_state else 1
        for state in sorted(operations.keys()):
            if state >= start_point:
                result = operations[state]()
                wh.get_logger().info(f"Executed operation {state}, result={result}")


        wh.sequence_complete = True


    except Exception as e:
        # Use root node logger for final messages
        root_node.get_logger().error(f"Unhandled exception in main: {e}")
    finally:
        try:
           wh.destroy_node()
        except Exception:
            pass
    root_node.destroy_node()
    rclpy.shutdown()




if __name__ == '__main__':
    main()