from pathlib import Path

import pytest
import yaml

from ament_index_python.packages import get_package_share_directory
from campus_regional_delivery.dashboard_config import Parcel, initial_energy, order_fields, scene_command
from campus_regional_delivery.energy_model import NAMESPACES
from campus_regional_delivery.layout import RegionalLayout
from campus_regional_delivery.solo_flight import crosses_box, regional_waypoints
from uav_navigation.waypoint_navigator import WaypointMap


SHARE = Path(__file__).resolve().parents[1]
LAYOUT = RegionalLayout(SHARE / "config/campus_regions.yaml")
GEOMETRY = yaml.safe_load((SHARE / "assets/building_geometry.yaml").read_text())


@pytest.mark.parametrize("mode", ["cooperative", "ugv_only", "uav_only"])
def test_orders_expand_to_one_action_entry_per_package(mode):
    fields = order_fields(LAYOUT, GEOMETRY, mode, [Parcel("laboratory", 2, .3, 3),
                                                   Parcel("dormitory_2", 1, .2, 8)], 1.0, True)
    assert fields["targets"] == ["laboratory", "laboratory", "dormitory_2"]
    assert fields["payload_masses_kg"] == [.3, .3, .2]
    assert fields["target_floors"] == ([] if mode == "ugv_only" else [3, 3, 8])
    assert fields["return_home"] is True


def test_rejects_overweight_uav_batches_and_impossible_floors():
    with pytest.raises(ValueError, match="总载荷"):
        order_fields(LAYOUT, GEOMETRY, "uav_only", [Parcel("laboratory", 3, .4, 3)], 1.0, True)
    with pytest.raises(ValueError, match="楼层"):
        order_fields(LAYOUT, GEOMETRY, "cooperative", [Parcel("laboratory", 1, .3, 99)], 1.0, True)
    fields = order_fields(LAYOUT, GEOMETRY, "cooperative", [Parcel("laboratory", 3, .4, 3)], 1.0, True)
    assert len(fields["targets"]) == 3


def test_scene_uses_selected_density_and_independent_initial_packs(tmp_path):
    drive = dict(zip(NAMESPACES, [83, 50, 42, 100]))
    charge = dict(zip(NAMESPACES, [78, 59, 21, 0]))
    settings = initial_energy({"charging_policy": "as_needed"}, 73, drive, charge)
    assert settings["uav_initial_soc"] == .73
    assert settings["initial_drive_soc"]["ugv_02"] == .42
    assert settings["initial_charging_soc"]["ugv_03"] == 0
    args = scene_command("uav_only", "extreme", 42, tmp_path / "energy.yaml", True, False)
    assert {"obstacle_density:=extreme", "delivery_mode:=uav_only", "enable_dynamic_obstacles:=true",
            "obstacle_motion:=random", "gui:=true", "rviz:=false",
            "visualize_sensor_rays:=false"}.issubset(args)


@pytest.mark.parametrize(("gazebo", "expected"), [(True, "true"), (False, "false")])
def test_scene_shows_lidar_rays_only_with_gazebo(tmp_path, gazebo, expected):
    args = scene_command("cooperative", "none", 42, tmp_path / "energy.yaml", gazebo, False,
                         visualize_sensor_rays=True)
    assert f"visualize_sensor_rays:={expected}" in args


def test_solo_waypoints_reach_every_regional_building(tmp_path):
    base = Path(get_package_share_directory("uav_navigation")) / "config/uav_delivery_waypoints.yaml"
    first = yaml.safe_load(base.read_text())["flight"]
    path = tmp_path / "regional.yaml"
    path.write_text(yaml.safe_dump(regional_waypoints(LAYOUT, GEOMETRY, first)))
    route_map = WaypointMap(path)
    assert (route_map.home.x, route_map.home.y) == tuple(LAYOUT.hub["uav_pad"][:2])
    for name, building in LAYOUT.buildings.items():
        route = route_map.plan_route(route_map.home.name, name)
        assert (route[-1].x, route[-1].y) == tuple(building["delivery_pose"][:2])
        assert route_map.resolve_delivery_targets([name], [GEOMETRY[name]["floors"]])[0].delivery_altitude > 0

    # The previous shortest path skimmed the north-west innovation centre
    # corner with too little room for the measured-cloud braking envelope.
    xmin, xmax, ymin, ymax = GEOMETRY["innovation_center"]["bounds"]
    buffered = (xmin - 4.7, xmax + 4.7, ymin - 4.7, ymax + 4.7)
    route = [route_map.home, *route_map.plan_route(route_map.home.name, "laboratory")]
    for first, second in zip(route, route[1:]):
        assert not crosses_box((first.x, first.y), (second.x, second.y), buffered)
