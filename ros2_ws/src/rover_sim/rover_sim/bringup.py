"""Physical-sensor substitutes for the common production bring-up."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
import yaml

from rover_autonomy.bringup import autonomy_nodes
from rover_drive.bringup import config_path, drive_node, localization_container, recording
from rover_drive.controller import steering_limits_required


def simulation_nodes(context, *, world, saved_map="", fixture=None):
    fixture = fixture or {}
    cfg = config_path()
    with cfg.open(encoding="utf-8") as stream:
        geometry = yaml.safe_load(stream)["drive"]["ros__parameters"]
    geometry.update(fixture.get("geometry", {}))
    sim_share = Path(get_package_share_directory("rover_sim"))
    est_share = Path(get_package_share_directory("rover_estimation"))
    with (sim_share / "config" / "d200_geometry.yaml").open(encoding="utf-8") as stream:
        cad = yaml.safe_load(stream)
    radius = float(geometry["wheel_radius"])
    limited = steering_limits_required(radius,
        geometry.get("steer_asymmetric_limits", False) or geometry.get("steer_outward_only", False))
    world_geometry = {"wheel_radius": radius, "chassis_height": radius}
    if "footprint_half" in geometry:
        world_geometry["footprint_half"] = geometry["footprint_half"]
    if fixture.get("cad_contacts", True) and radius >= cad["wheel_radius"]:
        world_geometry.update(body_half=cad["body_half"], body_vertical=cad["body_vertical"],
                              tyre_outer_radius=geometry["tyre_outer_radius"], tyre_width=geometry["tyre_width"],
                              swept_half=cad["footprint_half"])
    tyre_mode = fixture.get("tyre_filter_mode", "calibrated_echo" if limited else "world_only")
    scan = "/scan" if tyre_mode == "world_only" else "/scan_external"
    manifest = {"profile": "sim", "world": world, "map": saved_map, **fixture.get("manifest", {})}
    recorder = recording(fixture.get("launch_file", "rover_drive/drive.launch.py"), manifest,
                         {"log_root": "~/rover-capstone/logs/sim_runs", **fixture.get("recorder", {})})
    companions = {"station_link": {}, **(recorder if fixture.get("record", True) else {})}
    return [
        Node(package="rover_sim", executable="world_node", name="sim_world", output="screen",
             parameters=[str(sim_share / "config" / "sim.yaml"), {
                 **world_geometry, "world": world, "tyre_filter_mode": tyre_mode, **fixture.get("world", {})}]),
        drive_node(cfg, {**fixture.get("geometry", {}), "port": "sim"}),
        localization_container([str(est_share / "config" / "estimation.yaml"),
                                {"wheel_radius": radius, "instantaneous_scans": True}], scan),
        *autonomy_nodes(context, geometry, physical_camera=False, scan_topic=scan, saved_map=saved_map,
                        fixture=fixture.get("autonomy"), companion_parameters=companions,
                        parameter_files=[str(cfg)], startup_delay=4.),
    ]
