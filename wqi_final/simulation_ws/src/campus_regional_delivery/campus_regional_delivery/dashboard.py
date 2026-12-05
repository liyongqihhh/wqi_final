"""Desktop control panel for the three regional campus transport modes."""

import os
from pathlib import Path
import signal
import time

from ament_index_python.packages import get_package_share_directory
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer, QUrl
from PyQt5.QtGui import QColor, QDesktopServices, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (
    QApplication, QButtonGroup, QCheckBox, QComboBox, QDoubleSpinBox, QFrame,
    QGridLayout, QHBoxLayout, QHeaderView, QLabel, QMainWindow, QPushButton,
    QScrollArea, QSizePolicy, QSpinBox, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)
import rclpy
import yaml

from campus_regional_delivery.dashboard_config import (
    DENSITY_NAMES, MAX_ORDERS, MODES, Parcel, initial_energy, order_fields,
)
from campus_regional_delivery.dashboard_session import DashboardSession
from campus_regional_delivery.dynamic_scenario import DENSITIES
from campus_regional_delivery.energy_model import NAMESPACES
from campus_regional_delivery.layout import RegionalLayout
from uav_control.battery_model import BatteryParameters


STYLE = """
QWidget { font-family: 'Noto Sans CJK SC', 'DejaVu Sans'; font-size: 13px; color: #e4edf4; }
QMainWindow, #surface { background: #0a141d; }
#masthead { background: #132534; border-bottom: 1px solid #284356; }
#panel { background: #13222e; border: 1px solid #2a4050; border-radius: 12px; }
#title { font-size: 27px; font-weight: 700; color: #f4f8fb; }
#section { font-size: 17px; font-weight: 700; color: #f4f8fb; }
#count { color: #67e1cf; font-weight: 700; }
#muted { color: #9db2c2; }
#badge { background: #142e39; color: #7ce4d2; border: 1px solid #31505a; border-radius: 12px; padding: 6px 15px; font-weight: 600; }
#readout { color: #e4edf4; font-weight: 600; }
QLabel { background: transparent; }
QScrollArea { border: none; background: transparent; }
QScrollBar:vertical { background: #11212d; width: 8px; border: none; }
QScrollBar::handle:vertical { min-height: 30px; background: #355163; border-radius: 4px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0px; }
QPushButton { background: #1a303f; border: 1px solid #395365; border-radius: 7px; padding: 6px 11px; min-height: 22px; }
QPushButton:hover { background: #254658; border-color: #68cebf; }
QPushButton:checked { background: #234a4c; color: #8cf1d7; border-color: #5ecfbd; font-weight: 600; }
QPushButton#primary { background: #6fe3ca; color: #07231e; border-color: #6fe3ca; font-weight: 700; }
QPushButton#primary:hover { background: #a0f1e0; }
QPushButton#warning { color: #ffceac; }
QPushButton:disabled, QPushButton#primary:disabled, QPushButton#warning:disabled { background: #152631; border-color: #263947; color: #8097a9; }
QComboBox, QSpinBox, QDoubleSpinBox { background: #0e1e2a; border: 1px solid #385061; border-radius: 5px; min-height: 24px; padding: 3px 7px; }
QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus { border-color: #64decb; }
QComboBox:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled, QCheckBox:disabled { color: #8297a7; }
QComboBox QAbstractItemView { color: #e4edf4; background: #142836; selection-background-color: #28565c; }
QCheckBox { spacing: 7px; }
QTableWidget { background: #101e28; alternate-background-color: #142530; border: 1px solid #2b4354; border-radius: 6px; gridline-color: #283e4c; }
QHeaderView::section { background: #1c303e; color: #b4c8d6; border: none; padding: 6px; }
QTableWidget::item { padding: 5px; }
QToolTip { background: #203342; color: #fff; border: 1px solid #486479; padding: 4px; }
"""

PHASES = {
    "PREPARING": "准备配送", "TAKEOFF": "起飞", "HOVER": "悬停", "CRUISE": "巡航",
    "APPROACH": "接近目标", "DELIVERING": "投递中", "RETURNING": "返航", "LANDING": "降落",
    "UAV_TAKEOFF": "无人机起飞", "UAV_HOVER": "无人机悬停", "UAV_TRANSPORT": "无人机转运",
    "UAV_APPROACH": "进近降落点", "UAV_LANDING": "无人机降落", "UAV_CHARGING": "等待充电",
    "UAV_FLOOR_DELIVERY": "楼层配送", "CARGO_HANDOVER": "车机交接", "GROUND_DELIVERY": "楼门配送",
    "UGV_PARKING": "车辆就位", "UGV_LAST_MILE": "车辆末端配送", "UGV_RETURN_DEPOT": "车辆返分区站",
    "UGV_RETURN_HUB": "车辆返物流中心", "COMPLETED": "已完成", "CANCELED": "已取消", "FAILED": "失败",
}
FLIGHT_STATES = {"LANDED": "已落地", "FLYING": "飞行中", "TAKING_OFF": "起飞中", "LANDING": "降落中"}
VEHICLE_COLORS = {"uav": "#71e7d1", "ugv_00": "#6bbafb", "ugv_01": "#97baff",
                  "ugv_02": "#b6e29a", "ugv_03": "#ffb77b"}


def label(text, name=""):
    out = QLabel(text)
    out.setObjectName(name)
    return out


def button(text, name=""):
    out = QPushButton(text)
    out.setObjectName(name)
    return out


def panel(title):
    out = QFrame()
    out.setObjectName("panel")
    contents = QVBoxLayout(out)
    contents.setContentsMargins(16, 13, 16, 14)
    contents.setSpacing(8)
    contents.addWidget(label(title, "section"))
    return out, contents


class CampusMap(QWidget):
    def __init__(self, layout, geometry):
        super().__init__()
        self.layout, self.geometry = layout, geometry
        self.targets, self.positions = set(), {}
        self.setMinimumHeight(285)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setPen(QPen(QColor("#294556")))
        p.setBrush(QColor("#091a25"))
        p.drawRoundedRect(self.rect().adjusted(1, 1, -2, -2), 8, 8)
        x0, x1, y0, y1 = self.layout.bounds
        scale = min((self.width() - 34) / (x1 - x0), (self.height() - 20) / (y1 - y0))

        def at(x, y):
            return QPointF(self.width() / 2 + (x - (x0 + x1) / 2) * scale,
                           self.height() / 2 - (y - (y0 + y1) / 2) * scale)

        def area(bounds):
            left, right, bottom, top = bounds
            return QRectF(at(left, top), at(right, bottom))

        p.setPen(QPen(QColor("#16303f")))
        for x in range(-80, 81, 20):
            p.drawLine(at(x, y0), at(x, y1))
        for y in range(-80, 81, 20):
            p.drawLine(at(x0, y), at(x1, y))
        for spec in self.layout.regions.values():
            color = QColor.fromRgbF(*spec["color"])
            color.setAlpha(115)
            p.setPen(QPen(color, 1.0, Qt.DashLine))
            color.setAlpha(24)
            p.setBrush(color)
            p.drawRoundedRect(area(spec["bounds"]), 6, 6)
        for road in self.layout.roads:
            pen = QPen(QColor("#2d4755"))
            pen.setWidthF(max(1.0, road["width"] * scale))
            pen.setCapStyle(Qt.RoundCap)
            p.setPen(pen)
            p.drawPolyline(QPolygonF([at(x, y) for x, y in road["sampled_points"]]))
        font = QFont("Noto Sans CJK SC", 8)
        p.setFont(font)
        for name, building in self.geometry.items():
            highlighted = name in self.targets
            box = area(building["bounds"])
            p.setPen(QPen(QColor("#6fe3ca" if highlighted else "#688599")))
            p.setBrush(QColor("#214d50" if highlighted else "#21404e"))
            p.drawRoundedRect(box, 3, 3)
            p.setPen(QColor("#ddedea"))
            if name in self.layout.buildings:
                p.drawText(box.adjusted(-11, -10, 11, 10), Qt.AlignCenter, self.layout.buildings[name]["label"])
            else:
                p.drawText(box.adjusted(-12, -4, 12, 4), Qt.AlignCenter, "物流中心")
        for name, pose in self.positions.items():
            point = at(*pose[:2])
            p.setPen(QPen(QColor("#0b141d"), 2))
            p.setBrush(QColor(VEHICLE_COLORS[name]))
            p.drawEllipse(point, 5, 5)
            p.setPen(QColor("#f6faff"))
            p.drawText(point + QPointF(7, 3), name.upper().replace("_", "-"))


class Dashboard(QMainWindow):
    def __init__(self, session):
        super().__init__()
        self.session = session
        share = Path(get_package_share_directory("campus_regional_delivery"))
        self.layout = RegionalLayout(share / "config/campus_regions.yaml")
        self.geometry = yaml.safe_load((share / "assets/building_geometry.yaml").read_text())
        self.energy_defaults = yaml.safe_load((share / "config/regional_energy.yaml").read_text())
        battery_file = Path(get_package_share_directory("uav_control")) / "config/battery_model.yaml"
        self.payload_limit = BatteryParameters.from_yaml(battery_file).for_backend("px4").maximum_payload_mass_kg
        self.setWindowTitle("校园配送控制台")
        self.setMinimumSize(900, 575)
        self.resize(1390, 930)
        self._closing = False
        central = QWidget()
        central.setObjectName("surface")
        self.setCentralWidget(central)
        shell = QVBoxLayout(central)
        shell.setContentsMargins(0, 0, 0, 0)
        masthead = QFrame()
        masthead.setObjectName("masthead")
        header = QHBoxLayout(masthead)
        header.setContentsMargins(24, 12, 24, 12)
        names = QVBoxLayout()
        names.setSpacing(2)
        names.addWidget(label("校园配送控制台", "title"))
        names.addWidget(label("分区校园  /  ROS 2 · Gazebo · PX4", "muted"))
        header.addLayout(names, 1)
        self.badge = label("场景未启动", "badge")
        header.addWidget(self.badge)
        shell.addWidget(masthead)

        body = QHBoxLayout()
        body.setContentsMargins(13, 4, 13, 0)
        body.setSpacing(12)
        shell.addLayout(body, 1)
        left = self.column(body, 5)
        right = self.column(body, 6)
        left.addWidget(self.scene_controls())
        left.addWidget(self.order_controls())
        left.addWidget(self.energy_controls())
        left.addStretch()
        right.addWidget(self.status_panel())
        widget, content = panel("分区校园态势")
        self.map = CampusMap(self.layout, self.geometry)
        content.addWidget(self.map, 1)
        right.addWidget(widget, 1)
        right.addWidget(self.vehicle_panel())

        footer = QHBoxLayout()
        footer.setContentsMargins(17, 2, 17, 10)
        self.start_button = button("启动场景")
        self.send_button = button("发送配送任务", "primary")
        self.cancel_button = button("取消任务", "warning")
        self.stop_button = button("关闭场景")
        self.logs_button = button("打开本轮日志")
        for control, callback in ((self.start_button, self.start_scene), (self.send_button, self.send_goal),
                                  (self.cancel_button, self.session.cancel), (self.stop_button, self.session.stop),
                                  (self.logs_button, self.open_logs)):
            footer.addWidget(control)
            control.clicked.connect(callback)
        footer.addStretch()
        shell.addLayout(footer)

        self.add_order("laboratory", 3)
        self.add_order("dormitory_2", 8)
        self.input_error = ""
        self.mode_changed()
        self.refresh()

    @staticmethod
    def column(body, stretch):
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        container = QWidget()
        container.setObjectName("surface")
        flow = QVBoxLayout(container)
        flow.setContentsMargins(2, 2, 5, 4)
        flow.setSpacing(10)
        scroll.setWidget(container)
        body.addWidget(scroll, stretch)
        return flow

    def scene_controls(self):
        widget, content = panel("仿真场景")
        choices = QHBoxLayout()
        self.mode_buttons = QButtonGroup(self)
        self.modes = {}
        for key, title in MODES.items():
            choice = button(title)
            choice.setCheckable(True)
            choice.setChecked(key == "cooperative")
            choice.clicked.connect(self.mode_changed)
            self.mode_buttons.addButton(choice)
            self.modes[key] = choice
            choices.addWidget(choice, 1)
        content.addLayout(choices)
        settings = QGridLayout()
        self.density = QComboBox()
        for value, title in DENSITY_NAMES.items():
            count = sum(DENSITIES[value].values())
            self.density.addItem(f"{title} · {count} 个" if count else title, value)
        self.density.setCurrentIndex(self.density.findData("extreme"))
        self.seed = QSpinBox()
        self.seed.setRange(0, 2147483647)
        self.seed.setValue(42)
        self.profile = QComboBox()
        self.profile.addItem("快速仿真", "fast_test")
        self.profile.addItem("标准仿真", "stable")
        settings.addWidget(label("障碍复杂度", "muted"), 0, 0)
        settings.addWidget(self.density, 1, 0)
        settings.addWidget(label("随机种子", "muted"), 0, 1)
        settings.addWidget(self.seed, 1, 1)
        settings.addWidget(label("运行档", "muted"), 0, 2)
        settings.addWidget(self.profile, 1, 2)
        settings.setColumnStretch(0, 2)
        settings.setColumnStretch(1, 1)
        content.addLayout(settings)
        viewers = QHBoxLayout()
        self.gazebo = QCheckBox("Gazebo")
        self.rviz = QCheckBox("RViz")
        self.sensor_rays = QCheckBox("显示激光雷达射线")
        self.sensor_rays.setToolTip("在启动场景前勾选，在 Gazebo 中显示扫描射线。")
        self.gazebo.setChecked(True)
        self.rviz.setChecked(True)
        self.gazebo.toggled.connect(self.refresh)
        viewers.addWidget(self.gazebo)
        viewers.addWidget(self.rviz)
        viewers.addWidget(self.sensor_rays)
        viewers.addStretch()
        content.addLayout(viewers)
        return widget

    def order_controls(self):
        widget, content = panel("配送清单")
        self.orders = QTableWidget(0, 5)
        self.orders.setHorizontalHeaderLabels(["目的地", "楼层", "件数", "单件 kg", ""])
        self.orders.verticalHeader().hide()
        self.orders.verticalHeader().setDefaultSectionSize(35)
        self.orders.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.orders.horizontalHeader().setSectionResizeMode(0, QHeaderView.Stretch)
        for index, width in ((1, 58), (2, 56), (3, 76), (4, 44)):
            self.orders.horizontalHeader().setSectionResizeMode(index, QHeaderView.Fixed)
            self.orders.setColumnWidth(index, width)
        self.orders.setSelectionMode(QTableWidget.NoSelection)
        self.orders.setAlternatingRowColors(True)
        content.addWidget(self.orders)
        actions = QHBoxLayout()
        self.add_button = button("添加目的地")
        self.add_button.clicked.connect(lambda: self.add_order())
        self.return_home = QCheckBox("配送后返回起点")
        self.return_home.setChecked(True)
        actions.addWidget(self.add_button)
        actions.addStretch()
        actions.addWidget(self.return_home)
        content.addLayout(actions)
        self.order_total = label("", "count")
        self.order_rule = label("", "muted")
        self.order_rule.setWordWrap(True)
        content.addWidget(self.order_total)
        content.addWidget(self.order_rule)
        return widget

    def energy_controls(self):
        widget, content = panel("初始电量 %")
        grid = QGridLayout()
        self.uav_soc = self.percent(self.energy_defaults["uav_initial_soc"])
        grid.addWidget(label("无人机 UAV"), 0, 0)
        grid.addWidget(self.uav_soc, 0, 1)
        grid.addWidget(label("驱动电池", "muted"), 1, 1)
        grid.addWidget(label("供电电池", "muted"), 1, 2)
        self.drive_soc, self.charge_soc = {}, {}
        for index, name in enumerate(NAMESPACES, 2):
            grid.addWidget(label(name.upper().replace("_", "-")), index, 0)
            self.drive_soc[name] = self.percent(self.energy_defaults["initial_drive_soc"][name])
            self.charge_soc[name] = self.percent(self.energy_defaults["initial_charging_soc"][name])
            grid.addWidget(self.drive_soc[name], index, 1)
            grid.addWidget(self.charge_soc[name], index, 2)
        content.addLayout(grid)
        return widget

    @staticmethod
    def percent(value):
        out = QSpinBox()
        out.setRange(0, 100)
        out.setValue(round(100 * value))
        out.setSuffix(" %")
        return out

    def status_panel(self):
        widget, content = panel("配送进度")
        detail = QGridLayout()
        self.phase, self.target = label("等待启动", "readout"), label("—", "readout")
        self.active, self.progress = label("—", "readout"), label("—", "count")
        for index, (name, value) in enumerate((("任务阶段", self.phase), ("当前目的地", self.target),
                                                ("执行载具", self.active), ("已配送件数", self.progress))):
            detail.addWidget(label(name, "muted"), 0, index)
            detail.addWidget(value, 1, index)
            detail.setColumnStretch(index, 1)
        content.addLayout(detail)
        self.notice = label("", "muted")
        self.notice.setWordWrap(True)
        self.notice.setTextFormat(Qt.PlainText)
        self.notice.setTextInteractionFlags(Qt.TextSelectableByMouse)
        content.addWidget(self.notice)
        return widget

    def vehicle_panel(self):
        widget, content = panel("载具实时状态")
        self.vehicles = QTableWidget(0, 6)
        self.vehicles.setHorizontalHeaderLabels(["载具", "状态", "速度 m/s", "高度 m", "电量", "供电电池"])
        self.vehicles.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.vehicles.verticalHeader().hide()
        self.vehicles.verticalHeader().setDefaultSectionSize(29)
        self.vehicles.setSelectionMode(QTableWidget.NoSelection)
        self.vehicles.setEditTriggers(QTableWidget.NoEditTriggers)
        self.vehicles.setAlternatingRowColors(True)
        content.addWidget(self.vehicles)
        self.charging = label("", "muted")
        content.addWidget(self.charging)
        return widget

    def mode(self):
        return next(key for key, choice in self.modes.items() if choice.isChecked())

    def add_order(self, target="laboratory", initial_floor=1):
        row = self.orders.rowCount()
        if row >= MAX_ORDERS:
            return
        self.orders.insertRow(row)
        selection = QComboBox()
        for name, building in self.layout.buildings.items():
            selection.addItem(building["label"], name)
        selection.setCurrentIndex(selection.findData(target))
        floor, count, mass = QSpinBox(), QSpinBox(), QDoubleSpinBox()
        count.setRange(1, MAX_ORDERS)
        mass.setRange(0, 99.99)
        mass.setDecimals(2)
        mass.setSingleStep(.05)
        mass.setValue(.30)
        delete = button("删除")
        delete.setToolTip("删除这一行配送项")
        delete.setStyleSheet("padding: 2px;")
        for col, widget in enumerate((selection, floor, count, mass, delete)):
            self.orders.setCellWidget(row, col, widget)
        self.floor_range(selection, floor)
        floor.setValue(initial_floor)
        selection.currentIndexChanged.connect(lambda: self.destination_changed(selection, floor))
        count.valueChanged.connect(self.refresh_orders)
        mass.valueChanged.connect(self.refresh_orders)
        delete.clicked.connect(lambda: self.remove_order(delete))
        self.refresh_orders()

    def remove_order(self, delete):
        for row in range(self.orders.rowCount()):
            if self.orders.cellWidget(row, 4) == delete:
                self.orders.removeRow(row)
                self.refresh_orders()
                return

    def floor_range(self, destination, floor):
        if self.mode() == "ugv_only":
            if floor.isEnabled():
                floor.setProperty("airFloor", floor.value())
            floor.setRange(0, 0)
            floor.setSpecialValueText("楼门")
            floor.setButtonSymbols(QSpinBox.NoButtons)
            floor.setEnabled(False)
        else:
            previous = floor.property("airFloor") if floor.maximum() == 0 else floor.value()
            floor.setSpecialValueText("")
            floor.setButtonSymbols(QSpinBox.UpDownArrows)
            floor.setRange(1, self.geometry[destination.currentData()]["floors"])
            floor.setValue(previous or 1)
            floor.setEnabled(True)

    def destination_changed(self, destination, floor):
        self.floor_range(destination, floor)
        self.refresh_orders()

    def collect_orders(self):
        return [Parcel(self.orders.cellWidget(row, 0).currentData(), self.orders.cellWidget(row, 2).value(),
                       self.orders.cellWidget(row, 3).value(), self.orders.cellWidget(row, 1).value())
                for row in range(self.orders.rowCount())]

    def refresh_orders(self):
        parcels = self.collect_orders()
        total = sum(parcel.quantity for parcel in parcels)
        mass = sum(parcel.quantity * parcel.mass for parcel in parcels)
        self.order_total.setText(f"{total} 件  /  {mass:.2f} kg")
        self.orders.setFixedHeight(43 + min(4, max(len(parcels), 1)) * 35)
        self.add_button.setEnabled(len(parcels) < MAX_ORDERS)
        self.map.targets = {parcel.target for parcel in parcels}
        self.map.update()

    def mode_changed(self):
        mode = self.mode()
        for row in range(self.orders.rowCount()):
            self.floor_range(self.orders.cellWidget(row, 0), self.orders.cellWidget(row, 1))
        self.order_rule.setText({"ugv_only": "纯 UGV 送至楼门。",
                                 "uav_only": f"纯 UAV 单次任务总载荷上限为 {self.payload_limit:g} kg。",
                                 "cooperative": "协作模式按分区和 UAV 载荷上限自动分批。"}[mode])
        self.sync_energy_controls(self.session.process is not None)
        self.refresh_orders()

    def sync_energy_controls(self, scene_open):
        mode = self.mode()
        self.uav_soc.setEnabled(not scene_open and mode != "ugv_only")
        for name in NAMESPACES:
            self.drive_soc[name].setEnabled(not scene_open and mode != "uav_only")
            self.charge_soc[name].setEnabled(not scene_open and mode == "cooperative")

    def start_scene(self):
        self.input_error = ""
        try:
            energy = initial_energy(self.energy_defaults, self.uav_soc.value(),
                                    {key: field.value() for key, field in self.drive_soc.items()},
                                    {key: field.value() for key, field in self.charge_soc.items()})
            self.session.start(self.mode(), self.density.currentData(), self.seed.value(), energy,
                               self.gazebo.isChecked(), self.rviz.isChecked(), self.profile.currentData(),
                               visualize_sensor_rays=self.sensor_rays.isChecked())
        except (OSError, RuntimeError, ValueError) as error:
            self.input_error = str(error)
        self.refresh()

    def send_goal(self):
        self.input_error = ""
        try:
            fields = order_fields(self.layout, self.geometry, self.mode(), self.collect_orders(),
                                  self.payload_limit, self.return_home.isChecked())
            self.session.send(fields)
        except (RuntimeError, ValueError) as error:
            self.input_error = str(error)
        self.refresh()

    def open_logs(self):
        if self.session.run_dir is not None:
            QDesktopServices.openUrl(QUrl.fromLocalFile(str(self.session.run_dir)))

    def refresh_vehicles(self, active):
        session, mode = self.session, self.mode()
        names = (() if mode == "uav_only" else NAMESPACES) + (() if mode == "ugv_only" else ("uav",))
        if self.vehicles.rowCount() != len(names):
            self.vehicles.setRowCount(len(names))
            self.vehicles.setFixedHeight(43 + len(names) * 29)
        poses = {}
        for row, name in enumerate(names):
            pose = session.vehicle(name) if session.process is not None else None
            if pose is not None:
                poses[name] = pose
            uav = name == "uav"
            soc = session.battery("uav" if uav else name + "_drive") if pose is not None else None
            reserve = session.battery(name + "_charge") if pose is not None and mode == "cooperative" else None
            speed = pose[3] if pose else None
            state = "等待遥测" if session.process else "未启动"
            if pose:
                if uav:
                    state = FLIGHT_STATES.get(session.samples.get("uav_state"), "在线")
                else:
                    state = "行驶中" if speed > .06 else "静止"
                    if session.samples.get("carrier") == name:
                        state += " · 载机"
            values = (name.upper().replace("_", "-"), state, "—" if speed is None else f"{speed:.2f}",
                      f"{pose[2]:.2f}" if pose and uav else "—",
                      "—" if soc is None else f"{soc:.1f} %", "—" if reserve is None else f"{reserve:.1f} %")
            for col, value in enumerate(values):
                item = self.vehicles.item(row, col)
                if item is None:
                    item = QTableWidgetItem()
                    self.vehicles.setItem(row, col, item)
                item.setText(value)
                item.setForeground(QColor(VEHICLE_COLORS[name] if col == 0 else "#e4edf4"))
                item.setBackground(QColor("#224149" if name.lower() == active.lower() else
                                          ("#142530" if row % 2 else "#101e28")))
        self.map.positions = poses
        self.map.update()
        power = session.samples.get("charging_power") if "uav" in poses else None
        carrier = session.samples.get("carrier") if "uav" in poses else None
        charging = f"UAV 充电输入  {power:.1f} W" if power is not None else ""
        if carrier:
            charging += f"   ·   停靠于 {carrier.upper().replace('_', '-')}"
        energy = session.samples.get("energy", {})
        goal_soc = energy.get("charge_target_soc")
        if goal_soc is not None and session.feedback and session.feedback.phase == "UAV_CHARGING" and session.busy:
            charging += f"   ·   起飞门槛 {goal_soc:.1%}"
        self.charging.setText(charging)
        self.charging.setVisible(bool(charging))

    def refresh(self):
        session = self.session
        session.poll_process()
        scene_open = session.process is not None
        ready = session.ready() if scene_open and not session.busy else False
        self.start_button.setEnabled(not scene_open)
        self.send_button.setEnabled(ready)
        self.cancel_button.setEnabled(session.goal_handle is not None and not session.canceling and not session.stopping)
        self.stop_button.setEnabled(scene_open and not session.stopping)
        self.logs_button.setEnabled(session.run_dir is not None)
        for widget in (*self.modes.values(), self.density, self.seed, self.profile, self.gazebo, self.rviz):
            widget.setEnabled(not scene_open)
        self.sensor_rays.setEnabled(not scene_open and self.gazebo.isChecked())
        self.sync_energy_controls(scene_open)
        self.orders.setEnabled(not session.busy)
        self.add_button.setEnabled(not session.busy and self.orders.rowCount() < MAX_ORDERS)
        self.return_home.setEnabled(not session.busy)
        state = ("正在关闭" if session.stopping else "配送运行中" if session.busy else "场景就绪" if ready
                 else "场景初始化中" if scene_open else "场景未启动")
        if scene_open and not ready and session.result is not None and not session.busy and not session.stopping:
            state = "等待载具就绪"
        self.badge.setText(state)
        feedback = session.feedback
        phase = PHASES.get(feedback.phase, feedback.phase) if feedback is not None else state
        if session.result is not None:
            phase = "任务完成" if session.result["success"] else (
                "已取消" if session.result.get("status") == 5 else "任务未完成")
        target = feedback.current_target if feedback else ""
        active = getattr(feedback, "active_vehicle", "UAV" if feedback and self.mode()=="uav_only" else "")
        self.phase.setText(phase)
        self.target.setText(self.layout.buildings.get(target, {}).get("label", target or "—"))
        self.active.setText(active.upper().replace("_", "-") if active else "—")
        self.progress.setText(f"{session.delivered} / {session.total}" if session.total else "—")
        text = self.input_error or session.notice
        if scene_open and not ready and not session.busy and not session.stopping and session.result is None and not text:
            age = int(time.monotonic() - session.started_at)
            text = f"正在等待配送服务、车辆遥测和障碍物就绪（{age} 秒）。"
        if session.result and session.result.get("status") == "rejected" and session.admission:
            text = self.input_error or session.admission
        self.notice.setText(text)
        self.notice.setVisible(bool(text))
        self.refresh_vehicles(active)
        if self._closing and not scene_open:
            self.close()

    def closeEvent(self, event):
        if self.session.process is not None:
            self._closing = True
            self.session.stop()
            event.ignore()
        else:
            event.accept()


def main():
    os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
    app = QApplication([])
    app.setStyle("Fusion")
    app.setStyleSheet(STYLE)
    rclpy.init()
    session = DashboardSession()
    window = Dashboard(session)
    window.show()
    signal.signal(signal.SIGINT, lambda *_: window.close())
    ros_timer = QTimer()

    def spin():
        for _ in range(10):
            rclpy.spin_once(session, timeout_sec=0)

    ros_timer.timeout.connect(spin)
    ros_timer.start(30)
    ui_timer = QTimer()
    ui_timer.timeout.connect(window.refresh)
    ui_timer.start(200)
    try:
        return app.exec_()
    finally:
        ros_timer.stop()
        ui_timer.stop()
        session.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
