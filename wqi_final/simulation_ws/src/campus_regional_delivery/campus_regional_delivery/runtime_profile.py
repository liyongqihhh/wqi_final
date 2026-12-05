"""Opt-in throughput settings with a PX4-supported physics cadence."""
from copy import deepcopy
import math
import xml.etree.ElementTree as ET


FAST_CHARGE_POWER_W = 720.0
FAST_UAV_SPEED_MPS = 2.5
FAST_UAV_ACCELERATION_MPS2 = 1.6
FAST_UGV_SPEED_MPS = 1.5
FAST_UGV_ACCELERATION_MPS2 = .70
FAST_UGV_BRAKING_MPS2 = 1.60
FAST_UGV_BRAKING_MARGIN_M = math.ceil(20 * (
    FAST_UGV_SPEED_MPS**2 / (2 * FAST_UGV_BRAKING_MPS2) + .2 * FAST_UGV_SPEED_MPS)) / 20


def fast_profile(name):
    if name not in ("stable", "fast_test"):
        raise ValueError("execution_profile must be stable or fast_test")
    return name == "fast_test"


def tune_navigation(data, profile):
    if not fast_profile(profile):
        return
    controller = data["controller_server"]["ros__parameters"]["FollowPath"]
    controller.update(desired_linear_vel=FAST_UGV_SPEED_MPS, max_linear_vel=FAST_UGV_SPEED_MPS,
                      max_vel_x=FAST_UGV_SPEED_MPS, max_speed_xy=FAST_UGV_SPEED_MPS,
                      acc_lim_x=FAST_UGV_ACCELERATION_MPS2, decel_lim_x=-FAST_UGV_BRAKING_MPS2,
                      acc_lim_theta=.80, decel_lim_theta=-.80)
    # Retain slow DWB candidates for the final approach as the speed range grows.
    controller["vx_samples"] = max(controller["vx_samples"], 14)
    controller["PredictiveCollision.safety_margin"] = FAST_UGV_BRAKING_MARGIN_M
    smoother = data["velocity_smoother"]["ros__parameters"]
    smoother["max_velocity"][0] = FAST_UGV_SPEED_MPS
    smoother["max_accel"][0] = FAST_UGV_ACCELERATION_MPS2
    smoother["max_decel"][0] = -FAST_UGV_BRAKING_MPS2
    global_map = data["global_costmap"]["global_costmap"]["ros__parameters"]
    global_map["robot_radius"] = max(global_map["robot_radius"], 1.10)
    global_map["inflation_layer"]["inflation_radius"] = max(
        global_map["inflation_layer"]["inflation_radius"], global_map["robot_radius"] + .10)
    planner = data["planner_server"]["ros__parameters"]["GridBased"]
    if planner["plugin"] == "ugvcar_navigation2/DStarLitePlanner":
        # Leave tracking room at grid corners when approaching at 1.5 m/s.
        # A wider start search can reconnect a pose on the paved shoulder.
        planner["road_boundary_margin"] = .60
        planner["start_tolerance"] = 1.0
        planner["road_preferred_clearance"] = 2.0
        planner["road_edge_cost"] = 120
        # Cap v × angular velocity during tight turns while allowing 1.5 m/s on straights.
        controller["PathHeading.max_lateral_acceleration"] = .25
        controller["PredictiveCollision.physical_stop_horizon"] = 1.2
        controller["PredictiveCollision.traffic_memory"] = 8.0
        global_map["dynamic_occupancy_layer"]["traffic_memory"] = controller["PredictiveCollision.traffic_memory"]
        controller["PredictiveCollision.traffic_memory_weight"] = .001
        controller["PredictiveCollision.escape_horizon"] = controller["sim_time"]
        controller["min_vel_x"] = -.30
        smoother["min_velocity"][0] = controller["min_vel_x"]
    monitor = data["collision_monitor"]["ros__parameters"]
    stop_front = round(.60 + FAST_UGV_BRAKING_MARGIN_M, 2)
    slowdown_front = round(stop_front + 1.10, 2)
    # Cover response and braking travel behind the carrier when reverse escape is enabled.
    reverse_speed = max(0., -controller["min_vel_x"])
    rear = -.60 - math.ceil(20 * (reverse_speed*.2 + reverse_speed**2/(2*FAST_UGV_BRAKING_MPS2))) / 20
    monitor["StopZone"]["points"] = [stop_front,.55,stop_front,-.55,rear,-.55,rear,.55]
    monitor["SlowdownZone"]["points"] = [slowdown_front,1.,slowdown_front,-1.,rear,-1.,rear,1.]


def tune_cameras(root, profile):
    if fast_profile(profile):
        for sensor in root.findall(".//sensor"):
            if sensor.get("type") in ("camera", "depth", "depth_camera"):
                rate = sensor.find("update_rate")
                if rate is not None:
                    rate.text = "2"


def model_for_profile(xml, profile):
    if not fast_profile(profile):
        return xml
    root = ET.fromstring(xml)
    tune_cameras(root, profile)
    for limit in root.findall(".//plugin[@filename='libgazebo_ros_diff_drive.so']/max_wheel_acceleration"):
        limit.text = str(FAST_UGV_BRAKING_MPS2)
    return ET.tostring(root, encoding="unicode")


def world_for_profile(source, destination, profile, physics_rate=250):
    if not fast_profile(profile):
        return source
    tree = ET.parse(source)
    world = tree.getroot().find("world")
    if physics_rate not in (250,500):
        raise ValueError("PX4 fast physics rate must be 250 or 500 Hz")
    # PX4's own Gazebo lockstep plugin explicitly supports both reciprocal
    # pairs: 250 Hz/0.004 s and 500 Hz/0.002 s. No clock/energy scaling.
    world.find("physics/max_step_size").text = str(1./physics_rate)
    world.find("physics/real_time_update_rate").text = str(physics_rate)
    teaching = world.find(
        "model[@name='teaching_building']/link/visual[@name='campus_mesh']/geometry/mesh/uri")
    if (teaching is not None and
            teaching.text == "model://teaching_building/meshes/teaching_building_v2.dae"):
        teaching.text = "model://teaching_building/meshes/teaching_building_fast.dae"
    gui = world.find("gui")
    if gui is None:
        gui = ET.SubElement(world,"gui")
    plugin = ET.SubElement(gui,"plugin",name="regional_view_rate",filename="libregional_view_rate.so")
    ET.SubElement(plugin,"fps").text = "10"
    scene = world.find("scene")
    if scene is None:
        scene = ET.SubElement(world, "scene")
    shadow = scene.find("shadows")
    if shadow is None:
        shadow = ET.SubElement(scene, "shadows")
    shadow.text = "false"
    for light in world.findall("light"):
        shadow = light.find("cast_shadows")
        if shadow is not None:
            shadow.text = "false"
    tree.write(destination, encoding="unicode")
    return destination


def energy_for_profile(data, key, value):
    result = deepcopy(data)
    changed = []
    def visit(item):
        if not isinstance(item, dict):
            return
        if key in item:
            item[key] = value
            changed.append(key)
        for child in item.values():
            visit(child)
    visit(result)
    if len(changed) != 1:
        raise ValueError("Expected exactly one energy setting: " + key)
    return result
