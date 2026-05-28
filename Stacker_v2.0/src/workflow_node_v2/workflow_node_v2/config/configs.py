from dataclasses import dataclass

@dataclass
class PathConfig:
    database_path: str
    graphml_path: str
    constructed_rs_path: str
    constructed_nodes_path: str

@dataclass
class SplinePathConfig:
    scale: float = 1.0
    spacing: float = 0.01
    runway_length: float = 0.0
    runway_steps: int = 20

@dataclass
class MotionConfig:
    scale: float = 1.0
    turn_radius: float = 0.75

@dataclass
class ThresholdConfig:
    movement_gap: float = 0.2
    parking_gap: float = 0.2

@dataclass
class NetworkConfig:
    robot_id: str
    robot_ip: str
    mqtt_broker: str

@dataclass
class WorkflowConfig:
    paths: PathConfig
    network: NetworkConfig
    spline: SplinePathConfig
    motion: MotionConfig
    thresholds: ThresholdConfig
