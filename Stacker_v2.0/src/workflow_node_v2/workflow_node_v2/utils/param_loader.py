#!/usr/bin/env python3

import os
import yaml
from ament_index_python.packages import get_package_share_directory

def load_node_params(defaults, keys, config_file):

    # --------------------------------------------------
    # 1) Decide which YAML file to load
    # --------------------------------------------------
    yaml_data = {}

    if config_file:
        # User explicitly provided config --> must exist
        if not os.path.isfile(config_file):
            raise FileNotFoundError(f"Config file not found: {config_file}")
        yaml_path = config_file

        with open(yaml_path, "r") as f:
            yaml_data = yaml.safe_load(f) or {}

    else:
        # Use package's default YAML
        try:
            pkg_share = get_package_share_directory("workflow_node_v2")
            yaml_path = os.path.join(pkg_share,"config", "amr_config.yaml")
        except:
            yaml_path = None

        # If YAML exists, load it
        if yaml_path and os.path.isfile(yaml_path):
            with open(yaml_path, "r") as f:
                yaml_data = yaml.safe_load(f) or {}

    # --------------------------------------------------
    # 2) Drill into nested keys in YAML
    # --------------------------------------------------
    cfg = yaml_data
    for k in keys:
        cfg = cfg.get(k, {})

    # --------------------------------------------------
    # 3) Merge defaults + YAML
    # --------------------------------------------------
    merged = defaults.copy()
    if isinstance(cfg, dict):
        merged.update(cfg)

    # --------------------------------------------------
    # 4) Resolve paths (YAML OR DEFAULTS)
    # --------------------------------------------------
    pkg_share = get_package_share_directory("workflow_node")

    path_keys = ["database_path", "graphml_path", "constructed_rs_path"]

    for key in path_keys:
        if key not in merged:
            continue

        val = merged[key]

        if not isinstance(val, str):
            continue

        # If it starts with "/" but file does not exist -> treat as relative
        if val.startswith("/") and not os.path.exists(val):
            val = val.lstrip("/")

        # Pure relative paths -> append to package share
        if not os.path.isabs(val):
            val = os.path.join(pkg_share, val)

        merged[key] = val

    return merged