"""Assemble a portable Gazebo world from the canonical campus and exported meshes."""
from copy import deepcopy
from pathlib import Path
import json
import math
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image
import yaml

ASSETS = Path(__file__).resolve().parents[1]


def vector(values):
    return " ".join(f"{x:.6g}" for x in values)


def solid(link, name, pose, shape, size):
    collision = ET.SubElement(link, "collision", name=name)
    ET.SubElement(collision, "pose").text = vector(pose)
    element = ET.SubElement(ET.SubElement(collision, "geometry"), shape)
    if shape == "cylinder":
        ET.SubElement(element, "radius").text = str(size[0])
        ET.SubElement(element, "length").text = str(size[1])
    else:
        ET.SubElement(element, "size").text = vector(size)


def mesh(link, name, catalog, pose=None):
    visual = ET.SubElement(link, "visual", name="campus_mesh")
    if pose is not None:
        ET.SubElement(visual, "pose").text = vector(pose)
    # Relative model URI supports the original world, installed package and Fast copy.
    entry = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
    rel_path = Path(catalog[name]["mesh"])
    ET.SubElement(entry, "uri").text = f"model://{rel_path.relative_to('meshes').as_posix()}"


def write_xml(path, root):
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


def vegetation_sites(assets, document):
    # Derive reuse sites around existing roads, outside paved cells, buildings,
    # flight corridors and the Cartesian motion envelopes of moving obstacles.
    from campus_regional_delivery.layout import RegionalLayout
    from campus_regional_delivery.dynamic_scenario import traffic_config
    from scipy.ndimage import distance_transform_edt

    layout = RegionalLayout(assets.parent/"config/campus_regions.yaml")
    paved = np.asarray(Image.open(assets/"regional_map.pgm")) != 0
    clearance = distance_transform_edt(~paved) * layout.resolution
    random = traffic_config(layout, motion_mode="random")["routes"].values()
    route_boxes = [(r["bounds_min"],r["bounds_max"]) for r in random]
    corridors = [(document["uav_corridor_nodes"][a],document["uav_corridor_nodes"][b])
                 for a,b in document["uav_corridor_edges"]]
    placed = []

    def room(x,y,radius,near_road=True):
        if not (-85+radius<x<85-radius and -75+radius<y<75-radius):
            return False
        row,col=layout.cell((x,y))
        dist=clearance[row,col]
        if dist < radius+1.0 or (near_road and dist>6.3):
            return False
        for b in document["buildings"]:
            x0,x1,y0,y1=b["bounds"]
            if x0-radius-1<x<x1+radius+1 and y0-radius-1<y<y1+radius+1:
                return False
        for lower,upper in route_boxes:
            if lower[0]-radius-1<x<upper[0]+radius+1 and lower[1]-radius-1<y<upper[1]+radius+1:
                return False
        for sx,sy,sr in placed:
            if math.hypot(x-sx,y-sy)<radius+sr+.45:
                return False
        return True

    def add(name,x,y,radius,yaw=0.,near_road=True):
        if not room(x,y,radius,near_road):
            return False
        placed.append((x,y,radius))
        models.append((name,[x,y,0,0,0,yaw]))
        return True

    # Site-specific facilities use the adjacent free portions of the configured areas.
    models = []
    for key,names in (("cafeteria",("dining_set","dining_set","planter")),
                      ("gymnasium",("court","bike_rack","bench")),
                      ("logistics_center",("cargo_rack","cargo_rack","sign"))):
        b = next(b for b in document["buildings"] if b["building_id"]==key)
        x0,x1,y0,y1 = b["bounds"]
        candidates = [(x,y) for x in np.arange(x0-11,x1+12,1.4)
                      for y in np.arange(y0-10,y1+11,1.4)]
        cx,cy = b["world_pose"][:2]
        candidates.sort(key=lambda p:(p[0]-cx)**2+(p[1]-cy)**2)
        for name in names:
            radius = {"court":6.55,"cargo_rack":.96,"dining_set":1.03,
                      "planter":1.4,"bike_rack":.92,"bench":.91,"sign":.48}[name]
            for x,y in candidates:
                if add(name,float(x),float(y),radius,near_road=False):
                    break
    # The cable has its own measured simple geometry. Keep it off all flight
    # approaches, roads and random traffic intervals, including its poles.
    for x,y in ((-79,-57),(76,-58),(-77,4)):
        if all(distance_to_segment((x,y),(a["x"],a["y"]),(b["x"],b["y"]))>10
               for a,b in corridors) and add("overhead_wire",x,y,4.4,near_road=False):
            break
    variants = (("pine",1.17),("shade_tree",1.60),("palm",1.50),("lamp",.60),
                ("bench",.93),("planter",1.38),("bin",.40),("signal",.53),("lawn",3.70))
    for i,road in enumerate(document["roads"]):
        points=road["sampled_points"]
        for side in (-1,1):
            span=0.
            emitted=0
            for a,b in zip(points,points[1:]):
                length=math.dist(a,b)
                if length<=0:
                    continue
                angle=math.atan2(b[1]-a[1],b[0]-a[0])
                for j in range(int(span/8)+1,int((span+length)/8)+1):
                    along=j*8-span
                    name,radius=variants[(i+j+(2 if side>0 else 0))%len(variants)]
                    lateral=side*(road["width"]/2+radius+1.45)
                    x=a[0]+along*math.cos(angle)-lateral*math.sin(angle)
                    y=a[1]+along*math.sin(angle)+lateral*math.cos(angle)
                    if add(name,x,y,radius,angle):
                        emitted+=1
                    if emitted>=4:
                        break
                if emitted>=4:
                    break
                span+=length
    return models


def distance_to_segment(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    if dx==dy==0:
        return math.dist(p,a)
    t=max(0.,min(1.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy)))
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)


def scenery_geometry(link,kind):
    if kind in ("pine","shade_tree","palm"):
        solid(link,"trunk",(0,0,1.52,0,0,0),"cylinder",(.16,3.04))
    if kind=="overhead_wire":
        for sign in (-1,1):
            solid(link,f"pole_{sign}",(sign*4,0,3.5,0,0,0),"cylinder",(.13,7.))
        for i,y in enumerate((-.38,0,.38)):
            solid(link,f"wire_{i}",(0,y,6.67,0,0,0),"box",(8.,.037,.037))


def portable_actor_collision(link, name, catalog):
    if name in ("car", "bus", "delivery_vehicle"):
        limits = catalog[name]["bounds"]
        center = [(low+high)/2 for low,high in limits]
        dimensions = [high-low for low,high in limits]
        solid(link,"body_collision",[*center,0,0,0],"box",dimensions)
    elif name in ("pedestrian", "student", "pedestrian_pair"):
        radius = .52 if name=="pedestrian_pair" else .35
        solid(link,"body_collision",(0,0,.80,0,0,0),"cylinder",(radius,1.60))
    elif name in ("aerial_drone", "multirotor"):
        collision = ET.SubElement(link,"collision",name="body_collision")
        sphere = ET.SubElement(ET.SubElement(collision,"geometry"),"sphere")
        ET.SubElement(sphere,"radius").text = ".75"


def build(assets):
    path = assets/"campus_asset_manifest.yaml"
    manifest = yaml.safe_load(path.read_text())
    catalog = json.loads((assets/"campus_mesh_catalog.json").read_text())
    sdf = ET.parse(assets/"campus_regional.world").getroot()
    world = sdf.find("world")
    building_models = {}
    for spec in manifest["buildings"]:
        name = spec["building_id"]
        model = world.find(f"model[@name='{spec['model_name']}']")
        link = model.find("link")
        for old in link.findall("visual"):
            link.remove(old)
        mesh(link,name,catalog)
        if name=="teaching_building":
            for old in link.findall("collision"):
                link.remove(old)
            # v2 courtyard opens south. The owner model has inner faces at
            # x ±8.8 and y +3.8. Constrain colliders to the original envelope.
            w,d,h = spec["dimensions"]
            wing = w/2-8.7
            for side,label in ((-1,"west"),(1,"east")):
                solid(link,f"{label}_wing",(side*(8.7+wing/2),0,h/2,0,0,0),
                      "box",(wing,d,h))
            rear = d/2-3.75
            solid(link,"rear_wing",(0,3.75+rear/2,h/2,0,0,0),"box",(17.4,rear,h))
        spec["collision_geometry"] = [
            dict(name=c.get("name"),pose=[float(v) for v in c.findtext("pose").split()],
                 dimensions=[float(v) for v in c.findtext("geometry/box/size").split()])
            for c in link.findall("collision")]
        spec["asset_status"] = "reused_v2" if name=="teaching_building" else "generated"
        spec.update(visual_bounds=catalog[name]["bounds"], visual_triangles=catalog[name]["triangles"])
        if name=="teaching_building":
            spec.update(fast_visual_mesh=catalog[name]["fast_mesh"],
                        fast_visual_triangles=catalog[name]["fast_triangles"])
        building_models[name] = deepcopy(model)
    roads=world.find("model[@name='regional_roads']/link")
    for old in roads.findall("visual"):
        roads.remove(old)
    mesh(roads,"roads",catalog)
    ET.SubElement(roads.find("visual"), "cast_shadows").text="false"
    scene=world.find("scene")
    if scene is None:
        scene=ET.SubElement(world,"scene")
    for key,value in (("ambient",".60 .64 .69 1"),("background",".68 .76 .85 1"),
                      ("grid","false"),("origin_visual","false"),("shadows","true")):
        entry = scene.find(key)
        if entry is None:
            entry=ET.SubElement(scene,key)
        entry.text=value
    gui = ET.SubElement(world,"gui")
    camera = ET.SubElement(gui,"camera",name="campus_overview")
    ET.SubElement(camera,"pose").text="-119 -142 121 0 0.59 0.87"
    ET.SubElement(camera,"view_controller").text="orbit"
    fill=ET.SubElement(world,"light",name="campus_fill",type="directional")
    for key,value in (("direction",".54 .60 -.81"),("diffuse",".28 .31 .37 1"),
                      ("specular","0 0 0 1"),("cast_shadows","false")):
        ET.SubElement(fill,key).text=value
    # Ground variations use materials from the environment, never a new plane
    # at robot height. The original ground collision remains.
    ground=world.find("model[@name='campus_ground']")
    if ground is not None:
        for visual in ground.findall("link/visual"):
            # Separate the visual turf and pavement in the overview camera's
            # depth buffer. Keep collision and the existing pavement elevation.
            visual.find("pose").text="0 0 -0.065 0 0 0"
            ET.SubElement(visual, "cast_shadows").text="false"
            for element in visual.findall("material/ambient")+visual.findall("material/diffuse"):
                element.text=".32 .42 .24 1"
    sites=vegetation_sites(assets,manifest)
    for i,(kind,pose) in enumerate(sites):
        model=ET.SubElement(world,"model",name=f"campus_{kind}_{i:02d}")
        ET.SubElement(model,"static").text="true"
        ET.SubElement(model,"pose").text=vector(pose)
        link=ET.SubElement(model,"link",name="body")
        mesh(link,kind,catalog)
        scenery_geometry(link,kind)
    for name,entry in catalog.items():
        directory=assets/"meshes"/name
        (directory/"materials").mkdir(exist_ok=True)
        (directory/"textures").mkdir(exist_ok=True)
        if name in building_models:
            model=building_models[name]
            model.remove(model.find("pose"))
        else:
            model=ET.Element("model",name=name)
            ET.SubElement(model,"static").text="true"
            link=ET.SubElement(model,"link",name="body")
            mesh(link,name,catalog)
            scenery_geometry(link,name)
            portable_actor_collision(link,name,catalog)
        container=ET.Element("sdf",version="1.7")
        container.append(model)
        write_xml(directory/"model.sdf",container)
        config=ET.Element("model")
        ET.SubElement(config,"name").text=name
        ET.SubElement(config,"version").text="2.0"
        ET.SubElement(config,"sdf",version="1.7").text="model.sdf"
        write_xml(directory/"model.config",config)
    manifest["scenery_instances"]=[dict(asset=name,pose=pose) for name,pose in sites]
    path.write_text(yaml.safe_dump(manifest,allow_unicode=True,sort_keys=False))
    write_xml(assets/"campus_regional_visual_v2.world",sdf)
    print(f"{len(building_models)} buildings, {len(sites)} scenery instances, {len(catalog)} models")


if __name__=="__main__":
    build(ASSETS)
