import traceback
from rclpy.node import Node
from std_msgs.msg import String
from threading import Thread
from workflow_node_v2.utils.mqtt_client import mqttClient
from workflow_node_v2.utils.db_loader import DBLoader
from workflow_node_v2.utils.graph_loader import GraphLoader
from workflow_node_v2.handler.field_publisher import SafetyPublisher
from workflow_node_v2.byd_states.pap_status import get_pap_status
from workflow_node_v2.handler.helpers import is_movement_needed 
from workflow_node_v2.handler.movement_operations import movement_operation
from workflow_node_v2.handler.action_operations import action_operation
import workflow_node_v2.config.global_config as global_config

class WorkflowHandler(Node):
    """
    Main logic manager for workflow execution.

    Responsibilities:
    - Load DB (docking positions, station levels)
    - Load GraphML (map + waypoint graph)
    - Manage MQTT connection for robot <-> server communication
    - Provide high-level workflow actions (operation(), docking(), parking(), etc.)
    """

    def __init__(self, movement: str, action: str):
        super().__init__("workflow_handler")
        if global_config.CONFIG is None:
            raise RuntimeError("CONFIG is not initialized. Call set_config() first.")
        self.config = global_config.CONFIG
        self.get_logger().info("==== Initializing WorkflowHandler ====")
        self.get_logger().info(f"Movement ID: {movement}")
        self.get_logger().info(f"Action ID:   {action}")
        # Store input
        self.movement = movement
        self.action = action
        self.operation_state = "0"
        self.sequence_complete = False

        # ------------------------------------------------------------
        # PARAMETERS
        # ------------------------------------------------------------
        # self.robot_id = CONFIG.network.robot_id
        # self.robot_ip = config.network.robot_ip
        # self.mqtt_broker = config.network.mqtt_broker

        # self.database_path = config.paths.database_path
        # self.graphml_path = config.paths.graphml_path
        # self.constructed_rs_path = config.paths.constructed_rs_path

        # # Control settings (parking, pp_control, spline_path)
        # self.spline_params = params["spline_path"]
        # self.parking_params = params["parking_control"]
        # self.pp_params = params["pp_control"]

        # # Thresholds
        # self.parking_gap_threshold = params["parking_gap_threshold"]
        # self.movement_gap_threshold = params["movement_gap_threshold"]
        # self.rs_path_scale = params["rs_path_scale"]
        # self.rs_path_turn_radius = params["rs_path_turn_radius"]

        # ------------------------------------------------------------
        # ROS PUBLISHERS
        # ------------------------------------------------------------
        self.task_request_pub = self.create_publisher(
            String,
            f"{self.config.network.robot_id}/task_request",
            10
        )
        self.get_logger().info("Publisher created: task_request_pub")
        # ------------------------------------------------------------
        # Safety PUBLISHERS
        # ------------------------------------------------------------
        self.safety_pub = SafetyPublisher()
        # ------------------------------------------------------------
        # MQTT CLIENT
        # ------------------------------------------------------------
        try:
            self.mqtt = mqttClient(self.config.network.mqtt_broker)
            self.mqtt._client_host_ip = self.config.network.robot_ip
            self.mqtt.loop_start()
            self.get_logger().info("MQTT client initialized and loop started.")
        except Exception as e:
            self.get_logger().error(f"MQTT initialization failed: {e}")
            raise

        # ------------------------------------------------------------
        # LOAD DATABASE
        # ------------------------------------------------------------
        try:
            db_loader = DBLoader(self.config.paths.database_path, self.get_logger())
            (
                self.left_easy_dock_dict,
                self.right_easy_dock_dict,
                self.dock_location_dict,
                self.dock_station_end_line_dict,
                self.station_level_dict,
            ) = db_loader.fetch_location_data()

            self.get_logger().info(
                f"DB loaded. Stations available: {list(self.station_level_dict.keys())}"
            )
        except Exception as e:
            self.get_logger().error(
                f"Failed to load DB: {e}\n{traceback.format_exc()}"
            )
            raise

        # ------------------------------------------------------------
        # VALIDATE MOVEMENT
        # ------------------------------------------------------------
        self.location_id = self.movement

        if self.location_id not in self.station_level_dict:
            self.get_logger().error(
                f"Unknown movement/location ID '{self.location_id}'"
            )
            raise KeyError(
                f"location_id '{self.location_id}' not found in station_level_dict"
            )
        # ------------------------------------------------------------
        # FETCH LOCATION PARAMETERS
        # ------------------------------------------------------------

        try:
            self.left_easy_dock = self.left_easy_dock_dict[self.location_id]
            self.right_easy_dock = self.right_easy_dock_dict[self.location_id]
            self.dock_location = self.dock_location_dict[self.location_id]
            self.dock_station_end_line = self.dock_station_end_line_dict[self.location_id]

            self.get_logger().info(
                f"[Dock Params] Left={self.left_easy_dock}, "
                f"Right={self.right_easy_dock}, "
                f"Dock={self.dock_location}, "
                f"EndLine={self.dock_station_end_line}"
            )

        except KeyError as e:
            self.error_status = f"LOCATION_PARAM_ERROR: {e}"
            self.get_logger().error(f"Missing key in location dictionaries: {e}")
            raise
        self.action_level = self.station_level_dict[self.location_id]
        self.get_logger().info(
            f"Action level for '{self.location_id}': {self.action_level}"
        )

        # ------------------------------------------------------------
        # LOAD WAYPOINT GRAPH
        # ------------------------------------------------------------
        try:
            graph_loader = GraphLoader(self.config.paths.graphml_path, self.get_logger())
            self.G_loaded = graph_loader.load_graph()
        except Exception as e:
            self.get_logger().error(f"Graph load failure: {e}")
            raise

        self.get_logger().info("==== WorkflowHandler READY ====")

    # ======================================================================
    # OPERATION
    # ======================================================================

    
    def operation(self):
        try:
            # Status start
            self.mqtt.publish2topic("machine/task/status", "Task started")
            # Thread(target=self.safety_pub.normal_field, daemon=True).start()

            self.get_logger().info(f"Operation started: movement={self.movement}, action={self.action}")
            self.get_logger().info(f"PAP status before movement: False ")   #{get_pap_status()}")

            # Movement phase
            if is_movement_needed(self):
                # if not movement_operation(self):
                #     self.error_status = "movement_failed"
                self.get_logger().error("Movement operation failed")
                return False

            # Action phase
            if not action_operation(self):
                self.error_status = "action_failed"
                self.get_logger().error("Action operation failed")
                return False

            # End status
            self.mqtt.publish2topic("machine/task/status", "Task ended")

            msg = String()
            msg.data = "Task Completed"
            self.task_request_pub.publish(msg)

            return True

        except Exception as e:
            self.error_status = str(e)
            self.get_logger().error(f"Exception in operation: {e}")
            return False


    # ======================================================================
    # FUTURE API To be implemented later
    # ======================================================================
    def docking(self):
        """TODO: Implement real docking logic."""
        self.get_logger().warn("docking() called but not implemented yet.")
        return {"status": "not_implemented"}

    def parking(self):
        """TODO: Implement real parking logic."""
        self.get_logger().warn("parking() called but not implemented yet.")
        return {"status": "not_implemented"}
