import hashlib
from pathlib import Path
import xml.etree.ElementTree as ET

from PIL import Image
import pytest
import yaml

from campus_dynamic_obstacles.scenario import load_obstacle_config, select_routes
from campus_regional_delivery.campus_visuals import add_birds, campus_world, style_traffic
from campus_regional_delivery.dynamic_scenario import traffic_config
from campus_regional_delivery.layout import RegionalLayout
from campus_regional_delivery.runtime_profile import world_for_profile


PACKAGE = Path(__file__).resolve().parents[1]
ASSETS = PACKAGE / "assets"
LAYOUT = PACKAGE / "config/campus_regions.yaml"


def test_world_replaces_only_visuals_and_preserves_registered_coordinates(tmp_path):
    manifest = yaml.safe_load((ASSETS/"campus_asset_manifest.yaml").read_text())
    for name, digest in manifest["protected_sha256"].items():
        assert hashlib.sha256((ASSETS/name).read_bytes()).hexdigest() == digest
    original = ET.parse(campus_world(ASSETS, "original")).find("world")
    v2 = campus_world(ASSETS, "v2")
    upgraded = ET.parse(v2).find("world")
    assert len(manifest["buildings"]) == 11
    for entry in manifest["buildings"]:
        query = f"model[@name='{entry['model_name']}']"
        before, after = original.find(query), upgraded.find(query)
        assert before.findtext("pose") == after.findtext("pose")
        assert (ASSETS/entry["visual_mesh"]).is_file()
        assert after.find("link/visual/geometry/mesh") is not None
        after_shapes = after.findall("link/collision/geometry/box")
        if entry["building_id"] == "teaching_building":
            assert len(after_shapes) == 3
        else:
            assert [x.findtext("size") for x in after_shapes] == [
                x.findtext("size") for x in before.findall("link/collision/geometry/box")]
    visual_uris = upgraded.findall(".//mesh/uri")
    assert all((ASSETS/"meshes"/uri.text.removeprefix("model://")).is_file() for uri in visual_uris)
    assert world_for_profile(v2, tmp_path/"unused", "stable") == v2
    fast_file = world_for_profile(v2, tmp_path/"fast.world", "fast_test")
    fast = ET.parse(fast_file).find("world")
    assert (ASSETS/"meshes/teaching_building/meshes/teaching_building_fast.dae").is_file()
    assert len(fast.findall("model")) == len(upgraded.findall("model"))
    assert [ET.tostring(c) for c in fast.findall("model/link/collision")] == [
        ET.tostring(c) for c in upgraded.findall("model/link/collision")]
    assert fast.findtext(
        "model[@name='teaching_building']/link/visual/geometry/mesh/uri").endswith("_fast.dae")
    birds = ET.parse(add_birds(v2, tmp_path/"birds.world")).find("world/model[@name='campus_bird_flock']")
    assert birds.find("link/collision") is None
    assert birds.findtext("plugin/loop") == "true"


def test_academic_entry_matches_the_dormitory_merge():
    layout = RegionalLayout(LAYOUT)
    roads = {road["name"]: road for road in layout.roads}
    academic = roads["academic_entry"]
    dormitory = roads["dormitory_entry"]
    ring_x = [x for x, _ in roads["main_ring"]["points"]]
    mirror = min(ring_x) + max(ring_x)
    assert academic["width"] == dormitory["width"]
    assert academic["points"][:2] == [[mirror - x, y] for x, y in dormitory["points"][:2]]

    world = ET.parse(campus_world(ASSETS, "original"))
    road_link = world.find("world/model[@name='regional_roads']/link")
    academic_mouth = road_link.find("visual[@name='academic_entry_0']")
    dormitory_mouth = road_link.find("visual[@name='dormitory_entry_0']")
    assert academic_mouth.findtext("geometry/box/size") == dormitory_mouth.findtext("geometry/box/size")

    with Image.open(ASSETS/"regional_map.pgm") as road_map:
        for point, expected_paved in [((-29, 15), True), ((-37, 16), False)]:
            row, column = layout.cell(point)
            assert (road_map.getpixel((column, row)) == 255) == expected_paved


@pytest.mark.parametrize("mode", ["route", "random"])
def test_v2_traffic_keeps_density_and_seed_with_only_pedestrian_ground_obstacles(tmp_path, mode):
    source = RegionalLayout(LAYOUT)
    config = style_traffic(traffic_config(source,motion_mode=mode),ASSETS)
    file = tmp_path/"traffic.yaml"
    file.write_text(yaml.safe_dump(config))
    densities, routes = load_obstacle_config(file)
    traffic = select_routes(densities,routes,"extreme",42)
    assert traffic == select_routes(densities,routes,"extreme",42)
    assert len(traffic) == 33
    assert not select_routes(densities,routes,"none",42)
    ground = [route for route in traffic if route.layer == "ground"]
    assert len(ground) == 18
    assert {route.category for route in ground} == {"pedestrian", "student", "pedestrian_pair"}
    assert all(route.category == "pedestrian" for route in ground if route.name.endswith("_ground_3"))
    for route in ground:
        assert not route.collision_box
        assert (route.radius_m, route.height_m) == (.35, 1.6)
        assert route.visual_offset_z == -.8
        assert route.visual_mesh.endswith(f"/{route.category}.dae")
    assert all(route.orient_to_motion == (route.layer == "air") for route in traffic)
    assert all(route.visual_mesh.startswith("file://") for route in traffic)
