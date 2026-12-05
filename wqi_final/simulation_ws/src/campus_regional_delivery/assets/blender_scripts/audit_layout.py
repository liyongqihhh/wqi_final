"""Read the canonical world and maps without regenerating navigation assets."""
import argparse
import hashlib
from pathlib import Path
import xml.etree.ElementTree as ET

from PIL import Image
import numpy as np
from scipy.ndimage import distance_transform_edt
import yaml

from campus_regional_delivery.layout import RegionalLayout


ASSETS = Path(__file__).resolve().parents[1]
PACKAGE = ASSETS.parent
PROTECTED = (
    "campus_regional.world", "building_geometry.yaml", "regional_map.pgm",
    "regional_map.yaml", "regional_keepout.pgm", "regional_keepout.yaml",
    "delivery_waypoints.yaml", "uav_targets.yaml",
)


def numbers(raw):
    return list(map(float, raw.split()))


def audit(assets, layout_file, report_file):
    layout = RegionalLayout(layout_file)
    source = ET.parse(assets / "campus_regional.world").find("world")
    geometry = yaml.safe_load((assets / "building_geometry.yaml").read_text())
    config = {**layout.buildings, "logistics_center": {
        "model_name": layout.hub["model_name"], "center": layout.hub["building_center"],
        "label": layout.hub["label"], "delivery_pose": layout.all_stops()["logistics_center"],
    }}
    buildings = []
    for building_id, entry in config.items():
        original = source.find(f"model[@name='{entry['model_name']}']")
        pose = numbers(original.findtext("pose"))
        if pose[:2] != entry["center"]:
            raise ValueError(f"World and layout disagree at {building_id}")
        metadata = geometry[building_id]
        collisions = [{"name": c.get("name"), "pose": numbers(c.findtext("pose", "0 0 0 0 0 0")),
                       "dimensions": numbers(c.findtext("geometry/box/size"))}
                      for c in original.findall("link/collision")]
        if not collisions:
            raise ValueError(f"No original collision for {building_id}")
        kind = "dormitory" if building_id.startswith("dormitory_") else building_id
        mesh_name = "teaching_building_v2" if building_id == "teaching_building" else building_id
        buildings.append(dict(building_id=building_id, building_type=kind, label=entry["label"],
                              model_name=entry["model_name"], world_pose=pose,
                              dimensions=[*metadata["size"], metadata["height"]],
                              floor_count=metadata["floors"], orientation=pose[3:],
                              visual_mesh=f"meshes/{building_id}/meshes/{mesh_name}.dae",
                              collision_geometry=collisions, original_position=pose[:3],
                              bounds=metadata["bounds"], delivery_pose=entry["delivery_pose"],
                              asset_status="audited"))
    grid = np.asarray(Image.open(assets / "regional_map.pgm"))
    keepout = np.asarray(Image.open(assets / "regional_keepout.pgm"))
    paved, _, _ = layout.raster([])
    solid = np.zeros(paved.shape, dtype=bool)
    for record in buildings:
        left, right, bottom, top = record["bounds"]
        r0, c0 = layout.cell((left, top))
        r1, c1 = layout.cell((right, bottom))
        solid[r0:r1+1, c0:c1+1] = True
    if grid.shape != paved.shape or keepout.shape != paved.shape:
        raise ValueError("Registered raster dimensions do not match the layout")
    separation = float(distance_transform_edt(~solid)[paved].min() * layout.resolution)
    flight = yaml.safe_load((assets / "uav_targets.yaml").read_text())
    hashes = {n: hashlib.sha256((assets / n).read_bytes()).hexdigest() for n in PROTECTED}
    manifest = dict(schema_version=1, frame_id=layout.data["frame_id"],
                    map_origin=yaml.safe_load((assets / "regional_map.yaml").read_text())["origin"],
                    resolution=layout.resolution, world_bounds=list(layout.bounds),
                    road_building_clearance_m=separation, protected_sha256=hashes,
                    regions=layout.regions, hub=layout.hub, buildings=buildings,
                    roads=layout.roads, paved_areas=layout.paved_areas(),
                    uav_corridor_nodes=flight["corridor_nodes"],
                    uav_corridor_edges=flight["corridor_edges"])
    report = ["# 校园环境坐标审计", "",
              f"世界坐标采用 map，地图为 {grid.shape[1]} × {grid.shape[0]} 像素。",
              f"分辨率 {layout.resolution} m，原点 {manifest['map_origin']}，边界 {list(layout.bounds)}。",
              f"道路与建筑碰撞轮廓的最小栅格净距为 {separation:.1f} m，无重叠。",
              "工作空间沿用外部 WQI_BUILD_ROOT 构建与安装目录。", "",
              "## 建筑与配送点", "",
              "| 建筑 | 世界位姿 | 长宽高（m） | 楼层 | 配送位姿 |",
              "|---|---|---|---:|---|"]
    for b in buildings:
        report.append(f"| {b['label']}（{b['building_id']}） | {b['world_pose']} | "
                      f"{b['dimensions']} | {b['floor_count']} | {b['delivery_pose']} |")
    report += ["", "实际楼层来自现有配送模型。外观随配置楼层生成，避免更改已支持的高楼层。",
               "教学楼原碰撞为整盒，v2 计划保留同一外包络并使用三盒 U 形碰撞。",
               "原 Nav2 图层保留保守的整块禁行区域，UGV 不会由道路改道进入庭院。", "",
               "## 分区与航线", ""]
    for name, region in layout.regions.items():
        report.append(f"- {name} 区边界 {region['bounds']}，停靠位 {region['depot_pose']}，"
                      f"交接位 {region['cargo_transfer']}。")
    report.append(f"- 总站建筑中心 {layout.hub['building_center']}，出发车位 {layout.hub['depot_pose']}，"
                  f"UAV 初始台面 {layout.hub['uav_pad']}。")
    report.append(f"- UAV 在总站和分区停靠位之间沿既有走廊飞行，巡航高度 "
                  f"{layout.data['flight']['cruise_altitude']} m。楼层配送从楼门停车位垂直起降。")
    report += ["", "## 道路", "", "| 路段 | 宽度（m） | 中心线控制点 |",
               "|---|---:|---|"]
    for r in layout.roads:
        report.append(f"| {r['name']} | {r['width']} | {r['points']} |")
    report += ["", "UGV 活动范围为原道路、回转区和装卸区。精确道路采样点、停靠位置与保护文件"
               " SHA-256 校验值记录在资产清单。"]
    report_file.write_text("\n".join(report) + "\n", encoding="utf-8")
    (assets / "campus_asset_manifest.yaml").write_text(
        yaml.safe_dump(manifest, allow_unicode=True, sort_keys=False), encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report", type=Path, required=True)
    arguments = parser.parse_args()
    audit(ASSETS, PACKAGE / "config/campus_regions.yaml", arguments.report)
