#!/usr/bin/python3
"""
Publishes the static transform <simulator world frame> -> <uav>/hw_api_world, so that the FCU estimate
(/<uav>/hw_api/odometry, ...) can be shown in RViz next to the simulator ground truth.

The offset is the UAV's spawn pose, read from the simulator configs (package default overlaid with the custom one):
  x, y, z  = <uav>/spawn/{x,y,z}
  yaw      = the drone's initial yaw as the simulator applies it, i.e. -<uav>/spawn/heading
             (MultirotorModel sets R = AngleAxis(-spawn_heading, z))

This assumes the FCU estimator places its world frame at the drone's starting pose. Use --axes to apply only some
components, e.g. --axes x,y if the FCU world frame is north-aligned with the origin at the first GPS fix,
or --axes "" for an identity transform.

Usage: ./static_tf.py [--config ./custom_configs/simulator.yaml] [--uav uav1] [--axes x,y,z,yaw]
"""

import argparse
import os
import sys

import yaml


def merge(base, over):
    for key, value in over.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)
        else:
            base[key] = value
    return base


def load_yaml(path):
    try:
        with open(path) as f:
            return yaml.safe_load(f) or {}
    except OSError as e:
        print(f"[static_tf] could not read {path}: {e}", file=sys.stderr)
        return {}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default="./custom_configs/simulator.yaml", help="custom simulator config")
    parser.add_argument("--uav", default=os.environ.get("UAV_NAME", "uav1"), help="UAV name (default $UAV_NAME)")
    parser.add_argument("--axes", default="x,y,z,yaw", help="spawn components to apply, comma separated (x,y,z,yaw)")
    parser.add_argument("--child-frame", default="hw_api_world", help="HW API world frame name, without the UAV prefix")
    args = parser.parse_args()

    axes = {a.strip() for a in args.axes.split(",") if a.strip()}
    unknown = axes - {"x", "y", "z", "yaw"}
    if unknown:
        parser.error(f"unknown axes: {', '.join(sorted(unknown))}")

    # package default config, overlaid with the custom one (same order as the simulator launch)
    cfg = {}
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory("mrs_multirotor_simulator")
        cfg = load_yaml(os.path.join(share, "config", "multirotor_simulator.yaml"))
    except Exception as e:
        print(f"[static_tf] package config not found ({e}), using only {args.config}", file=sys.stderr)
    merge(cfg, load_yaml(args.config))

    if cfg.get("randomization", {}).get("enabled", False):
        print("[static_tf] WARNING: spawn randomization is enabled, the real spawn pose differs from the config!",
              file=sys.stderr)

    spawn = cfg.get(args.uav, {}).get("spawn")
    if spawn is None:
        print(f"[static_tf] WARNING: no '{args.uav}/spawn' in the configs, using zero offset", file=sys.stderr)
        spawn = {}

    offset = {
        "x": float(spawn.get("x", 0.0)),
        "y": float(spawn.get("y", 0.0)),
        "z": float(spawn.get("z", 0.0)),
        "yaw": -float(spawn.get("heading", 0.0)) or 0.0,  # avoid printing -0.0
    }
    offset = {k: (v if k in axes else 0.0) for k, v in offset.items()}

    world = cfg.get("frames", {}).get("world", {})
    parent = world.get("name", "simulator_origin")
    if world.get("prefix_with_uav_name", False):
        parent = f"{args.uav}/{parent}"
    child = f"{args.uav}/{args.child_frame}"

    print(f"[static_tf] {parent} -> {child}: x={offset['x']} y={offset['y']} z={offset['z']} yaw={offset['yaw']}")
    sys.stdout.flush()

    cmd = ["ros2", "run", "tf2_ros", "static_transform_publisher",
           "--x", str(offset["x"]), "--y", str(offset["y"]), "--z", str(offset["z"]), "--yaw", str(offset["yaw"]),
           "--frame-id", parent, "--child-frame-id", child]
    os.execvp(cmd[0], cmd)


if __name__ == "__main__":
    main()
