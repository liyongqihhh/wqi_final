"""Dashboard inputs mapped to the existing simulation launch and actions."""

from dataclasses import dataclass
import math

from campus_regional_delivery.energy_model import NAMESPACES
from campus_regional_delivery.layout import partition_orders


MODES = {"cooperative": "UAV + UGV 协作", "uav_only": "纯 UAV", "ugv_only": "纯 UGV"}
DENSITY_NAMES = {"none": "无", "low": "低", "medium": "中", "high": "高",
                 "very_high": "很高", "extreme": "最高"}
MAX_ORDERS = 10


@dataclass(frozen=True)
class Parcel:
    target: str
    quantity: int
    mass: float
    floor: int


def order_fields(layout, geometry, mode, parcels, payload_limit, return_home):
    if not parcels or not 1 <= sum(parcel.quantity for parcel in parcels) <= MAX_ORDERS:
        raise ValueError(f"每个任务需要 1–{MAX_ORDERS} 件包裹。")
    targets, masses, floors = [], [], []
    for parcel in parcels:
        if parcel.target not in layout.buildings or parcel.quantity < 1:
            raise ValueError("请选择有效楼栋和件数。")
        label = layout.buildings[parcel.target]["label"]
        if not math.isfinite(parcel.mass) or parcel.mass < 0:
            raise ValueError(f"{label}的单件重量无效。")
        if mode != "ugv_only" and not 1 <= parcel.floor <= geometry[parcel.target]["floors"]:
            raise ValueError(f"{label}的配送楼层超出范围。")
        targets.extend([parcel.target] * parcel.quantity)
        masses.extend([parcel.mass] * parcel.quantity)
        floors.extend([parcel.floor] * parcel.quantity)
    if mode == "ugv_only":
        floors.clear()
    if mode == "uav_only" and sum(masses) > payload_limit + 1e-9:
        raise ValueError(f"纯 UAV 单次任务总载荷上限为 {payload_limit:g} kg，请减少件数或重量。")
    partition_orders(layout, targets, masses, floors, enforce_uav_capacity=mode=="cooperative")
    return {"targets": targets, "target_floors": floors,
            "payload_masses_kg": masses, "return_home": return_home}


def initial_energy(defaults, uav, drive, charging):
    return dict(defaults, uav_initial_soc=uav / 100,
                initial_drive_soc={name: drive[name] / 100 for name in NAMESPACES},
                initial_charging_soc={name: charging[name] / 100 for name in NAMESPACES})


def scene_command(mode, density, seed, energy_file, gazebo, rviz, profile="fast_test", *,
                  visualize_sensor_rays=False):
    return ["ros2", "launch", "campus_regional_delivery", "regional_campus.launch.py",
            f"delivery_mode:={mode}", f"obstacle_density:={density}", f"obstacle_seed:={seed}",
            f"enable_dynamic_obstacles:={str(density != 'none').lower()}", "obstacle_motion:=random",
            "enable_energy_constraints:=true", "pause_on_failed_test:=false", f"energy_file:={energy_file}",
            f"execution_profile:={profile}",
            f"gui:={str(gazebo).lower()}", f"rviz:={str(rviz).lower()}", "rviz_render_driver:=hardware",
            f"visualize_sensor_rays:={str(gazebo and visualize_sensor_rays).lower()}"]
