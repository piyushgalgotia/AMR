from .configs import (
    WorkflowConfig,
    PathConfig,
    NetworkConfig,
    SplinePathConfig,
    MotionConfig,
    ThresholdConfig
)

def dict_to_config(d: dict) -> WorkflowConfig:
    return WorkflowConfig(
        paths=PathConfig(
            database_path=d["database_path"],
            graphml_path=d["graphml_path"],
            constructed_rs_path=d["constructed_rs_path"],
            constructed_nodes_path=d.get("constructed_nodes_path", "constructed_nodes.pkl"),
        ),
        network=NetworkConfig(
            robot_id=d["robot_id"],
            robot_ip=d["robot_ip"],
            mqtt_broker=d["mqtt_broker"],
        ),
        spline=SplinePathConfig(**d["spline_path"]),
        motion=MotionConfig(
            scale=d["rs_path_scale"],
            turn_radius=d["rs_path_turn_radius"],
        ),
        thresholds=ThresholdConfig(
            movement_gap=d["movement_gap_threshold"],
            parking_gap=d["parking_gap_threshold"],
        )
    )
