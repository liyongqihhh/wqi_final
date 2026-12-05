"""Versioned campus visuals and sensor-visible traffic models."""
import xml.etree.ElementTree as ET


def campus_world(assets, version):
    names = {"original": "campus_regional.world", "v2": "campus_regional_visual_v2.world"}
    if version not in names:
        raise ValueError(f"Unknown campus visual version: {version}")
    world = assets / names[version]
    if not world.is_file():
        raise FileNotFoundError(f"Campus world is missing: {world}")
    return world


def add_birds(source, destination):
    """Place a decorative loop above the southwest grounds, outside delivery airspace."""
    tree = ET.parse(source)
    model = ET.SubElement(tree.find("world"), "model", name="campus_bird_flock")
    ET.SubElement(model, "pose").text = "-80 -62 22 0 0 0"
    link = ET.SubElement(model, "link", name="body")
    ET.SubElement(link, "gravity").text = "false"
    visual = ET.SubElement(link, "visual", name="birds")
    mesh = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
    ET.SubElement(mesh, "uri").text = "model://bird_flock/meshes/bird_flock.dae"
    pilot = ET.SubElement(model, "plugin", name="bird_route",
                          filename="libcampus_dynamic_obstacle_plugin.so")
    for field, value in (("loop","true"),("orient_to_motion","true"),("speed","1.3")):
        ET.SubElement(pilot, field).text = value
    for point in ("-80 -62 22", "-75 -54 23", "-79 -44 23", "-84 -53 22"):
        ET.SubElement(pilot, "waypoint").text = point
    tree.write(destination, encoding="unicode")
    return destination


def style_traffic(config, assets):
    """Add actor categories to existing regional slots and preserve density order."""
    pedestrians = ("pedestrian", "student", "pedestrian",
                   "pedestrian", "student", "pedestrian_pair")
    for name, route in config["routes"].items():
        slot = int(name.rsplit("_", 1)[1])
        air = route["layer"] == "air"
        if air:
            category = "aerial_drone" if slot % 2 else "multirotor"
        else:
            category = pedestrians[(slot - 1) % len(pedestrians)]
            route["visual_offset_z"] = -route["height_m"] / 2
        mesh = assets / "meshes" / category / "meshes" / f"{category}.dae"
        if not mesh.is_file():
            raise FileNotFoundError(f"Traffic visual mesh is missing: {mesh}")
        # Pedestrians retain the original non-spinning circular proxy. A
        # rotating contact surface can push the carrier sideways at crossings.
        route.update(category=category, visual_mesh=mesh.absolute().as_uri(), orient_to_motion=air)
    return config
