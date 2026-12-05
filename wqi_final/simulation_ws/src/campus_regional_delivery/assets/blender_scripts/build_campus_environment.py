"""Blender 3.0.1 batch entry point.

blender -b -t 4 --python-exit-code 1 --python build_campus_environment.py -- \
    --teaching-source /path/to/archived/teaching_building
"""
import argparse
import json
import math
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

import bpy
from mathutils import Vector
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from buildings import building
from geometry import material
from site_models import roadway, scenery
from traffic_models import AIR, GROUND, build as traffic

ASSETS = Path(__file__).resolve().parents[1]
SCENERY = ("pine","shade_tree","palm","planter","lawn","lamp","bench","bin",
           "sign","signal","bike_rack","dining_set","cargo_rack","court","overhead_wire")


def clear():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.unit_settings.system = "METRIC"
    bpy.context.scene.unit_settings.scale_length = 1.


def meshes():
    return [o for o in bpy.context.scene.objects if o.type == "MESH"]


def bounds():
    points = [obj.matrix_world @ Vector(p) for obj in meshes() for p in obj.bound_box]
    return [[round(min(p[i] for p in points),5), round(max(p[i] for p in points),5)]
            for i in range(3)]


def measure():
    objects = meshes()
    if not objects or not all(len(o.data.polygons) for o in objects):
        raise ValueError("Empty model")
    return dict(bounds=bounds(), faces=sum(len(o.data.polygons) for o in objects),
                triangles=sum(len(face.vertices)-2 for o in objects for face in o.data.polygons),
                materials=sorted({mat.name for o in objects for mat in o.data.materials if mat}))


def render(path, extent, front):
    scene = bpy.context.scene
    scene.world = bpy.data.worlds.new("Studio")
    scene.world.use_nodes = True
    scene.world.node_tree.nodes.get("Background").inputs["Color"].default_value = (.18,.24,.33,1)
    scene.render.engine = "BLENDER_EEVEE"
    scene.eevee.taa_render_samples = 24
    scene.eevee.use_gtao = True
    scene.eevee.gtao_distance = 1.4
    scene.render.resolution_x = 640
    scene.render.resolution_y = 480
    scene.render.resolution_percentage = 100
    scene.view_settings.view_transform = "Standard"
    x,y,z = [(r[0]+r[1])/2 for r in extent]
    span = max(r[1]-r[0] for r in extent)
    bpy.ops.mesh.primitive_plane_add(size=span*15,location=(x,y,extent[2][0]-.018))
    bpy.context.object.name = "Preview floor"
    bpy.context.object.data.materials.append(material("concrete"))
    bpy.ops.object.camera_add(location=(x+span*1.45,y+front*span*2.1,z+span*.93))
    camera = bpy.context.object
    camera.rotation_euler = (Vector((x,y,z))-camera.location).to_track_quat("-Z","Y").to_euler()
    camera.data.type = "ORTHO"
    camera.data.ortho_scale = span*1.85
    scene.camera = camera
    for point, energy, size in (((x+span,y+front*span,z+2*span),1100,1.8),
                                 ((x-span,y-front*span,z+span),600,1.3)):
        bpy.ops.object.light_add(type="AREA",location=point)
        lamp = bpy.context.object
        lamp.rotation_euler = (Vector((x,y,z))-lamp.location).to_track_quat("-Z","Y").to_euler()
        lamp.data.energy=energy*max(1.,(span/5)**2)
        lamp.data.size=size*span
    scene.render.filepath=str(path)
    bpy.ops.render.render(write_still=True)


def export(root, name, make, front=None):
    clear()
    make()
    bpy.context.view_layer.update()
    data = measure()
    directory = root / name
    payload = directory / "meshes"
    payload.mkdir(parents=True,exist_ok=True)
    bpy.ops.object.select_all(action="DESELECT")
    for obj in meshes():
        obj.select_set(True)
    dae = payload / f"{name}.dae"
    bpy.ops.wm.collada_export(filepath=str(dae), selected=True,
                             triangulate=True, apply_modifiers=True)
    if not dae.is_file():
        raise RuntimeError(f"COLLADA export failed for {name}")
    data["mesh"] = str(dae.relative_to(root.parent))
    if front is not None:
        bpy.context.preferences.filepaths.save_version = 0
        render(directory / "preview.png", data["bounds"], front)
        bpy.ops.wm.save_as_mainfile(filepath=str(directory / f"{name}.blend"))
    print(f"ASSET {name}: {json.dumps(data)}",flush=True)
    return data


def teaching(root, source):
    target = root / "teaching_building"
    target_dae = target/"meshes/teaching_building_v2.dae"
    target_blend = target/"teaching_building_v2.blend"
    target_preview = target/"preview.png"
    if source is not None:
        target_dae.parent.mkdir(parents=True,exist_ok=True)
        for basename, path in (("teaching_building_v2.dae",target_dae),
                               ("teaching_building_v2.blend",target_blend),
                               ("teaching_building_preview_v2.png",target_preview)):
            original = source/basename
            if original.resolve() != path.resolve():
                shutil.copy2(original, path)
    for file in (target_dae,target_blend,target_preview):
        if not file.is_file():
            raise FileNotFoundError(f"Teaching building v2 is required: {file}")
    clear()
    bpy.ops.wm.collada_import(filepath=str(target_dae))
    bpy.context.view_layer.update()
    data = measure()
    document = ET.parse(target_dae).getroot()
    image_files = [el.text for el in document.findall(".//{*}library_images/{*}image/{*}init_from")]
    for path in image_files:
        if path and (Path(path).is_absolute() or not (target_dae.parent / path).is_file()):
            raise ValueError(f"Teaching building has non-portable texture path: {path}")
    data["mesh"] = str(target_dae.relative_to(root.parent))
    data["reused"] = True
    bpy.ops.object.select_all(action="DESELECT")
    for obj in meshes():
        obj.select_set(True)
        bpy.context.view_layer.objects.active = obj
        decimate = obj.modifiers.new("Fast viewport geometry", "DECIMATE")
        decimate.ratio = .28
        bpy.ops.object.modifier_apply(modifier=decimate.name)
    lite = target_dae.with_name("teaching_building_fast.dae")
    bpy.ops.wm.collada_export(filepath=str(lite), selected=True,
                             triangulate=True, apply_modifiers=True)
    data["fast_mesh"] = str(lite.relative_to(root.parent))
    data["fast_triangles"] = measure()["triangles"]
    print(f"ASSET teaching_building: {json.dumps(data)}",flush=True)
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--teaching-source",type=Path)
    parser.add_argument("--assets",type=Path,default=ASSETS)
    parser.add_argument("--teaching-only",action="store_true")
    parser.add_argument("--roads-only",action="store_true")
    parser.add_argument("--previews-only",action="store_true")
    args = parser.parse_args(sys.argv[sys.argv.index("--")+1:] if "--" in sys.argv else [])
    assets = args.assets.resolve()
    root = assets / "meshes"
    manifest = yaml.safe_load((assets/"campus_asset_manifest.yaml").read_text())
    catalog_path = assets/"campus_mesh_catalog.json"
    if args.previews_only:
        catalog = json.loads(catalog_path.read_text())
        for spec in manifest["buildings"]:
            name = spec["building_id"]
            if name=="teaching_building":
                continue
            clear()
            building(spec)
            bpy.context.view_layer.update()
            front = 1 if spec["delivery_pose"][1] > spec["world_pose"][1] else -1
            bpy.context.preferences.filepaths.save_version = 0
            render(root/name/"preview.png",catalog[name]["bounds"],front)
            bpy.ops.wm.save_as_mainfile(filepath=str(root/name/f"{name}.blend"))
        return
    if args.roads_only:
        catalog = json.loads(catalog_path.read_text())
        catalog["roads"] = export(root,"roads",lambda:roadway(manifest,assets/"campus_regional.world"))
        catalog_path.write_text(json.dumps(catalog,indent=2)+"\n")
        return
    teaching_asset = teaching(root,args.teaching_source)
    if args.teaching_only:
        catalog = json.loads(catalog_path.read_text())
        catalog["teaching_building"] = teaching_asset
        catalog_path.write_text(json.dumps(catalog,indent=2)+"\n")
        return
    catalog = {"teaching_building": teaching_asset}
    for spec in manifest["buildings"]:
        name = spec["building_id"]
        if name!="teaching_building":
            front = 1 if spec["delivery_pose"][1] > spec["world_pose"][1] else -1
            catalog[name] = export(root,name,lambda:building(spec),front)
    catalog["roads"] = export(root,"roads",lambda:roadway(manifest,assets/"campus_regional.world"))
    for name in SCENERY:
        catalog[name] = export(root,name,lambda:scenery(name))
    for name in (*GROUND,*AIR):
        catalog[name] = export(root,name,lambda:traffic(name))
    catalog_path.write_text(json.dumps(catalog,indent=2)+"\n")


if __name__=="__main__":
    main()
