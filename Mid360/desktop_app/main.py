#!/usr/bin/env python3
"""MID360 Windows native desktop workbench."""

import argparse
import base64
import struct
from datetime import datetime
import json
import math
import os
from pathlib import Path
import re
import sys
import time

from PySide6.QtCore import QPointF, QStandardPaths, QTimer, Qt
from PySide6.QtGui import QFont, QFontDatabase, QPolygonF
from PySide6.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QFormLayout,
    QHBoxLayout, QLabel, QLayout, QLineEdit, QMainWindow, QMessageBox, QPlainTextEdit,
    QPushButton, QScrollArea, QSizePolicy, QSpinBox, QSplitter, QStyle, QTabWidget, QToolBar,
    QVBoxLayout, QWidget,
)
import yaml

from client import BackendClient
from configuration import (convert_units, dump_parameter_yaml, get_nested,
                           parse_parameter_yaml, set_nested, upgrade_mapper_yaml)
from geometry import transform_local_pose, transform_local_trace
from widgets import MapCanvas, QualityPlot


def find_project():
    override = os.environ.get("MID360_PROJECT")
    candidates = [Path(override)] if override else []
    candidates.extend([Path(sys.executable).parent, *Path(sys.executable).parents,
                       Path(__file__).resolve().parents[1]])
    for candidate in candidates:
        for root in (candidate, candidate / "Mid360"):
            if (root / "scripts/algorithm_catalog.py").is_file():
                return root
    raise RuntimeError("找不到 Mid360/scripts，请将应用放回仓库，或设置 MID360_PROJECT")


PROJECT = find_project()
sys.path.insert(0, str(PROJECT / "scripts"))
from algorithm_catalog import ALGORITHMS
import algorithm_catalog
algorithm_catalog.PROJECT = PROJECT


STYLE = """
QMainWindow, QWidget { background: #eef2f5; color: #253d4b; font-family: "Microsoft YaHei UI"; font-size: 12px; }
QToolBar { background: #ffffff; border-bottom: 1px solid #d7e0e6; spacing: 8px; padding: 8px; }
QToolBar QLabel { background: transparent; }
QLabel#brand { font-size: 18px; font-weight: 700; padding-right: 18px; }
QLabel#status { font-size: 18px; font-weight: 700; color: #087c6d; }
QLabel#pose { font-size: 19px; font-weight: 600; }
QLabel#muted { color: #647d8b; }
QLineEdit, QComboBox, QDoubleSpinBox, QSpinBox, QPlainTextEdit {
  background: white; border: 1px solid #c9d5de; border-radius: 4px; padding: 6px; selection-background-color: #238c84;
}
QComboBox { min-height: 22px; }
QPushButton { background: #ffffff; border: 1px solid #c4d1da; border-radius: 4px; padding: 7px 12px; }
QPushButton:hover { background: #e0eeed; border-color: #50a49b; }
QPushButton:disabled { color: #a2adb4; background: #e9eef1; }
QPushButton#start { background: #087c6d; color: white; border-color: #087c6d; font-weight: 600; }
QPushButton#stop { color: #ba4a45; }
QTabWidget::pane { border: 1px solid #d4dee5; background: #eef2f5; }
QTabBar::tab { padding: 9px 16px; background: #e3eaef; border-bottom: 2px solid transparent; }
QTabBar::tab:selected { background: white; border-bottom-color: #087c6d; }
QScrollArea { border: 0; }
QSplitter::handle { background: #d8e2e8; width: 3px; height: 3px; }
QPlainTextEdit#logs { font-family: Consolas; font-size: 11px; background: #f9fbfc; }
"""


class PathField(QWidget):
    def __init__(self, directory=False, filter_text="All files (*)", parent=None):
        super().__init__(parent)
        self.directory, self.filter_text = directory, filter_text
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        self.edit = QLineEdit()
        button = QPushButton()
        button.setIcon(self.style().standardIcon(QStyle.StandardPixmap.SP_DirOpenIcon))
        button.setToolTip("选择目录" if directory else "选择文件")
        button.setFixedWidth(32)
        button.clicked.connect(self.browse)
        row.addWidget(self.edit, 1)
        row.addWidget(button)

    def text(self):
        return self.edit.text().strip()

    def setText(self, text):
        self.edit.setText(str(text))

    def browse(self):
        if self.directory:
            value = QFileDialog.getExistingDirectory(self, "选择目录", self.text())
        else:
            value = QFileDialog.getOpenFileName(self, "选择文件", self.text(), self.filter_text)[0]
        if value:
            self.setText(value)


class MainWindow(QMainWindow):
    def __init__(self, distro="Ubuntu", connect=True):
        super().__init__()
        self.setWindowTitle("MID360 定位工作台")
        self.resize(1440, 920)
        self.setMinimumSize(1080, 720)
        self.setStyleSheet(STYLE)
        self.config_dir = Path(QStandardPaths.writableLocation(QStandardPaths.StandardLocation.AppConfigLocation))
        self.config_dir.mkdir(parents=True, exist_ok=True)
        self.preset_dir = self.config_dir / "presets"
        self.preset_dir.mkdir(exist_ok=True)
        self.client = BackendClient(PROJECT, distro, self)
        self.client.connection.connect(self.on_connection)
        self.client.telemetry.connect(self.on_telemetry)
        self.client.response.connect(self.on_response)
        self.client.log.connect(self.log)
        self.client.finished.connect(self.finish_close)
        self.closing = False
        self.allow_close = False
        self.busy = False
        self.active_task = None
        self.last_data = None
        self.last_received = 0
        self.seen_events = set()
        self.yaml_cache = {}
        self.editor_key = None
        self.updating_editor = False
        self.last_rendered_pose = None
        self.last_rendered_trace = []
        self.last_rendered_frame = ""
        self.last_pose_time = 0
        self.last_cloud = None
        self.form_bindings = []
        self.map_trace = []
        self.build_ui()
        self.refresh_algorithms()
        self.restore_session()
        self.age_timer = QTimer(self)
        self.age_timer.timeout.connect(self.refresh_age)
        self.age_timer.start(300)
        if connect:
            QTimer.singleShot(0, self.client.start)

    def icon_button(self, label, icon, callback, parent_layout):
        button = QPushButton(label)
        button.setIcon(self.style().standardIcon(icon))
        button.clicked.connect(callback)
        parent_layout.addWidget(button)
        return button

    def build_ui(self):
        toolbar = QToolBar()
        toolbar.setMovable(False)
        self.addToolBar(toolbar)
        brand = QLabel("MID360  定位工作台")
        brand.setObjectName("brand")
        toolbar.addWidget(brand)
        self.connection_label = QLabel("WSL 未连接")
        toolbar.addWidget(self.connection_label)
        spacer = QWidget()
        spacer.setSizePolicy(spacer.sizePolicy().Policy.Expanding, spacer.sizePolicy().Policy.Preferred)
        toolbar.addWidget(spacer)
        self.reconnect_button = QPushButton("连接服务")
        self.reconnect_button.setIcon(self.style().standardIcon(QStyle.StandardPixmap.SP_BrowserReload))
        self.reconnect_button.clicked.connect(self.client.start)
        toolbar.addWidget(self.reconnect_button)
        self.start_button = QPushButton("启动任务")
        self.start_button.setObjectName("start")
        self.start_button.setIcon(self.style().standardIcon(QStyle.StandardPixmap.SP_MediaPlay))
        self.start_button.clicked.connect(self.start_task)
        self.start_button.setEnabled(False)
        toolbar.addWidget(self.start_button)
        self.stop_button = QPushButton("停止")
        self.stop_button.setObjectName("stop")
        self.stop_button.setIcon(self.style().standardIcon(QStyle.StandardPixmap.SP_MediaStop))
        self.stop_button.clicked.connect(lambda: self.request_stop())
        self.stop_button.setEnabled(False)
        toolbar.addWidget(self.stop_button)

        horizontal = QSplitter(Qt.Orientation.Horizontal)
        self.setCentralWidget(horizontal)
        self.settings_panel = QWidget()
        left = QVBoxLayout(self.settings_panel)
        left.setContentsMargins(12, 14, 12, 10)
        task_form = QFormLayout()
        self.task_form = task_form
        self.task_mode = QComboBox()
        for label, key in [("实时里程计", "live"), (".map 固定地图", "fixed_map"),
                           ("PCD 地图定位", "pcd_map"), ("bag 回放定位", "replay"),
                           ("原始 bag 录制", "record")]:
            self.task_mode.addItem(label, key)
        self.pipeline = QComboBox()
        for label, key in [("实时里程计", "odometry"), (".map 固定地图", "fixed_map"),
                           ("PCD 地图定位", "pcd_map")]:
            self.pipeline.addItem(label, key)
        self.advanced_algorithms = QCheckBox("显示高级算法")
        self.algorithm = QComboBox()
        self.driver = QCheckBox("同时启动 MID360 驱动")
        self.driver.setChecked(True)
        self.data_directory = PathField(directory=True)
        default_data = PROJECT.parent.parent / "mid360_data"
        self.data_directory.setText(default_data if default_data.is_dir() else Path.home())
        task_form.addRow("任务", self.task_mode)
        task_form.addRow("回放算法模式", self.pipeline)
        task_form.addRow(self.advanced_algorithms)
        task_form.addRow("算法", self.algorithm)
        task_form.addRow(self.driver)
        task_form.addRow("运行数据目录", self.data_directory)
        left.addLayout(task_form)
        self.tabs = QTabWidget()
        left.addWidget(self.tabs, 1)
        self.common_page = QScrollArea()
        self.common_page.setWidgetResizable(True)
        self.tabs.addTab(self.common_page, "常用参数")
        yaml_page = QWidget()
        yaml_layout = QVBoxLayout(yaml_page)
        yaml_layout.setContentsMargins(6, 8, 6, 6)
        self.yaml_editor = QPlainTextEdit()
        self.yaml_editor.setFont(QFont("Consolas", 10))
        self.yaml_editor.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        yaml_layout.addWidget(self.yaml_editor, 1)
        yaml_buttons = QHBoxLayout()
        self.icon_button("导入", QStyle.StandardPixmap.SP_DialogOpenButton, self.load_yaml, yaml_buttons)
        self.icon_button("另存为", QStyle.StandardPixmap.SP_DialogSaveButton, self.save_yaml, yaml_buttons)
        self.icon_button("恢复默认", QStyle.StandardPixmap.SP_BrowserReload, self.reset_yaml, yaml_buttons)
        yaml_layout.addLayout(yaml_buttons)
        self.tabs.addTab(yaml_page, "高级 YAML · cm / °")
        preset_row = QHBoxLayout()
        self.presets = QComboBox()
        self.presets.setMinimumWidth(120)
        preset_row.addWidget(self.presets, 1)
        self.icon_button("载入", QStyle.StandardPixmap.SP_DialogOpenButton, self.load_preset, preset_row)
        self.icon_button("保存", QStyle.StandardPixmap.SP_DialogSaveButton, self.save_preset, preset_row)
        left.addLayout(preset_row)
        self.refresh_presets()
        self.validation_label = QLabel("")
        self.validation_label.setWordWrap(True)
        left.addWidget(self.validation_label)
        self.validate_button = QPushButton("检查路径与配置")
        self.validate_button.clicked.connect(self.validate_task)
        left.addWidget(self.validate_button)
        self.settings_panel.setMinimumWidth(340)
        horizontal.addWidget(self.settings_panel)

        center = QSplitter(Qt.Orientation.Vertical)
        map_page = QWidget()
        map_layout = QVBoxLayout(map_page)
        map_layout.setContentsMargins(0, 0, 0, 0)
        map_toolbar = QHBoxLayout()
        map_toolbar.setContentsMargins(12, 8, 12, 2)
        map_toolbar.addWidget(QLabel("二维地图与轨迹"), 1)
        self.icon_button("加载底图", QStyle.StandardPixmap.SP_DirOpenIcon, self.preview_map, map_toolbar)
        self.icon_button("适应视图", QStyle.StandardPixmap.SP_DesktopIcon,
                         lambda: self.canvas.fit(), map_toolbar)
        map_layout.addLayout(map_toolbar)
        self.canvas = MapCanvas()
        map_layout.addWidget(self.canvas, 1)
        center.addWidget(map_page)
        bottom = QTabWidget()
        self.logs = QPlainTextEdit()
        self.logs.setReadOnly(True)
        self.logs.setObjectName("logs")
        self.logs.document().setMaximumBlockCount(1500)
        plots_page = QWidget()
        plots_layout = QHBoxLayout(plots_page)
        plots_layout.setContentsMargins(0, 0, 0, 0)
        self.plots = {}
        for key, title, color in [("inlier_ratio", "匹配比例", "#087c6d"),
                                  ("rmse_cm", "残差 · cm", "#bf8640"),
                                  ("processing_ms", "处理 · ms", "#4f81b1"),
                                  ("sensor_lag_s", "延迟 · s", "#ad6984")]:
            self.plots[key] = QualityPlot(title, color)
            plots_layout.addWidget(self.plots[key])
        bottom.addTab(plots_page, "质量曲线")
        bottom.addTab(self.logs, "事件日志")
        center.addWidget(bottom)
        center.setSizes([620, 190])
        horizontal.addWidget(center)

        right_widget = QWidget()
        right = QVBoxLayout(right_widget)
        right.setSizeConstraint(QLayout.SizeConstraint.SetMinimumSize)
        right.setContentsMargins(16, 16, 16, 16)
        right.addWidget(QLabel("任务状态"))
        self.state_label = QLabel("STOPPED")
        self.state_label.setObjectName("status")
        right.addWidget(self.state_label)
        self.reason = QLabel("等待启动")
        self.reason.setWordWrap(True)
        self.reason.setObjectName("muted")
        right.addWidget(self.reason)
        self.frame_label = QLabel("本次运行局部坐标系")
        self.frame_label.setWordWrap(True)
        right.addSpacing(18)
        right.addWidget(self.frame_label)
        self.pose_labels = {}
        for key, label in [("x_cm", "X"), ("y_cm", "Y"), ("z_cm", "Z"), ("yaw_deg", "偏航")]:
            widget = QLabel(f"{label}  --")
            widget.setObjectName("pose")
            right.addWidget(widget)
            self.pose_labels[key] = widget
        self.pose_age = QLabel("尚无有效位置")
        self.pose_age.setObjectName("muted")
        right.addWidget(self.pose_age)
        right.addSpacing(20)
        right.addWidget(QLabel("输入健康度"))
        self.input_labels = {}
        for key, label in [("lidar", "点云"), ("imu", "IMU")]:
            widget = QLabel(f"{label}  等待数据")
            right.addWidget(widget)
            self.input_labels[key] = widget
        right.addSpacing(20)
        metric_form = QFormLayout()
        self.metric_labels = {}
        for key, label in [("inlier_ratio", "匹配比例"), ("rmse_cm", "残差 cm"),
                           ("geometry_ratio", "几何指标"), ("processing_ms", "处理 ms"),
                           ("sensor_lag_s", "延迟 s"), ("confirmations", "确认次数")]:
            widget = QLabel("不可用")
            self.metric_labels[key] = widget
            metric_form.addRow(label, widget)
        right.addLayout(metric_form)
        right.addSpacing(20)
        right.addWidget(QLabel("bag 播放"))
        playback_row = QHBoxLayout()
        self.pause_button = self.icon_button("暂停", QStyle.StandardPixmap.SP_MediaPause,
            lambda: self.client.request("playback", {"action": "pause"}), playback_row)
        self.resume_button = self.icon_button("继续", QStyle.StandardPixmap.SP_MediaPlay,
            lambda: self.client.request("playback", {"action": "resume"}), playback_row)
        right.addLayout(playback_row)
        self.speed = QDoubleSpinBox()
        self.speed.setRange(.1, 4)
        self.speed.setDecimals(2)
        self.speed.setSingleStep(.1)
        self.speed.setValue(1)
        self.speed.setSuffix(" ×")
        self.speed.editingFinished.connect(self.change_speed)
        right.addWidget(self.speed)
        self.pause_button.setEnabled(False)
        self.resume_button.setEnabled(False)
        right.addStretch()
        self.run_log_label = QLabel("")
        self.run_log_label.setWordWrap(True)
        self.run_log_label.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.run_log_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        right.addWidget(self.run_log_label)
        right_scroll = QScrollArea()
        right_scroll.setWidgetResizable(True)
        right_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        right_scroll.setWidget(right_widget)
        right_scroll.setMinimumWidth(260)
        right_scroll.setMaximumWidth(360)
        horizontal.addWidget(right_scroll)
        horizontal.setSizes([380, 790, 255])
        horizontal.setStretchFactor(1, 1)
        self.statusBar().showMessage("距离 cm · 角度 ° · 单任务运行")
        self.task_mode.currentIndexChanged.connect(self.mode_changed)
        self.pipeline.currentIndexChanged.connect(self.mode_changed)
        self.algorithm.currentIndexChanged.connect(self.update_editor)
        self.advanced_algorithms.toggled.connect(self.refresh_algorithms)
        self.tabs.currentChanged.connect(self.tab_changed)

    def effective_kind(self):
        mode = self.task_mode.currentData()
        if mode == "replay":
            return {"odometry": "live"}.get(self.pipeline.currentData(), self.pipeline.currentData())
        return mode

    def mode_changed(self):
        self.refresh_algorithms()

    def refresh_algorithms(self):
        previous = self.algorithm.currentData()
        self.algorithm.blockSignals(True)
        self.algorithm.clear()
        kind = self.effective_kind()
        for name in ("fast_livo2", "fast_lio", "fast_lio_weighted",
                     "fast_livo2_manual_map", "fast_livo2_manual_weighted"):
            if kind == "pcd_map" and name != "fast_livo2":
                continue
            if kind == "fixed_map" and name not in ("fast_livo2_manual_map", "fast_livo2_manual_weighted"):
                continue
            advanced = name not in ("fast_livo2", "fast_lio")
            if advanced and kind != "fixed_map" and not self.advanced_algorithms.isChecked():
                continue
            self.algorithm.addItem(ALGORITHMS[name].label, name)
        index = self.algorithm.findData(previous)
        self.algorithm.setCurrentIndex(max(0, index))
        self.algorithm.blockSignals(False)
        self.update_editor()

    def key(self):
        kind = self.effective_kind()
        return "pcd_map" if kind == "pcd_map" else self.algorithm.currentData()

    def store_editor(self):
        if self.editor_key:
            self.sync_form()
            self.yaml_cache[self.editor_key] = self.yaml_editor.toPlainText()

    def update_editor(self):
        if not hasattr(self, "yaml_editor") or self.updating_editor:
            return
        self.updating_editor = True
        try:
            self.store_editor()
        except (ValueError, yaml.YAMLError) as error:
            self.yaml_cache[self.editor_key] = self.yaml_editor.toPlainText()
            self.log(str(error))
        self.editor_key = self.key()
        replay = self.task_mode.currentData() == "replay"
        self.pipeline.setVisible(replay)
        self.task_form.labelForField(self.pipeline).setVisible(replay)
        self.driver.setVisible(self.task_mode.currentData() != "replay")
        self.driver.setEnabled(self.task_mode.currentData() != "replay")
        self.algorithm.setEnabled(self.effective_kind() != "record")
        if self.editor_key not in self.yaml_cache:
            self.yaml_cache[self.editor_key] = self.default_yaml()
        if self.editor_key in ALGORITHMS:
            algorithm = ALGORITHMS[self.editor_key]
            try:
                reference = parse_parameter_yaml(
                    (algorithm.source / "config" / algorithm.config).read_text(encoding="utf-8"))
                upgraded, changes = upgrade_mapper_yaml(
                    self.yaml_cache[self.editor_key], reference, algorithm.family)
                self.yaml_cache[self.editor_key] = upgraded
                for change in changes:
                    self.log(change)
            except (ValueError, yaml.YAMLError) as error:
                self.log(str(error))
        self.yaml_editor.setPlainText(self.yaml_cache.get(self.editor_key, ""))
        self.rebuild_form()
        self.updating_editor = False

    def default_yaml(self):
        if self.effective_kind() == "pcd_map":
            path = PROJECT / "algorithms/fast_livo2_map_localizer/config/localization.yaml"
            document = parse_parameter_yaml(path.read_text(encoding="utf-8"))
        elif self.algorithm.currentData():
            algorithm = ALGORITHMS[self.algorithm.currentData()]
            document = convert_units(parse_parameter_yaml(
                (algorithm.source / "config" / algorithm.config).read_text(encoding="utf-8")),
                algorithm.family, True)
        else:
            document = {"/**": {"ros__parameters": {}}}
        return dump_parameter_yaml(document)

    def spin(self, value, minimum=0, maximum=1000000, integer=False):
        widget = QSpinBox() if integer else QDoubleSpinBox()
        widget.setRange(minimum, maximum)
        if not integer:
            widget.setDecimals(2)
            widget.setSingleStep(1)
        widget.setValue(value)
        return widget

    def rebuild_form(self):
        previous = getattr(self, "paths_values", {})
        if hasattr(self, "path_fields"):
            previous.update({key: field.text() for key, field in self.path_fields.items()})
        self.paths_values = previous
        if hasattr(self, "bag_name"):
            try:
                previous["bag_name"] = self.bag_name.text()
            except RuntimeError:
                pass
        if hasattr(self, "reference_fields"):
            try:
                self.reference_values = {name: field.value() for name, field in self.reference_fields.items()}
                self.reference_checked = self.reference_enabled.isChecked()
            except RuntimeError:
                pass
        self.path_fields = {}
        self.form_bindings = []
        container = QWidget()
        form = QFormLayout(container)
        form.setContentsMargins(10, 14, 10, 12)
        form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)
        try:
            document = parse_parameter_yaml(self.yaml_editor.toPlainText())
        except (ValueError, yaml.YAMLError):
            document = {"/**": {"ros__parameters": {}}}
        kind = self.effective_kind()
        mode = self.task_mode.currentData()

        def path(key, label, directory=False, parameter=None):
            field = PathField(directory=directory, filter_text="Point clouds (*.pcd);;Maps (*.map);;All files (*)")
            field.setText(get_nested(document, parameter, "") if parameter else previous.get(key, ""))
            self.path_fields[key] = field
            form.addRow(label, field)
            if parameter:
                self.form_bindings.append((parameter, field, "path"))

        def number(name, label, default, minimum=0, maximum=1000000, integer=False):
            value = get_nested(document, name, default)
            field = self.spin(value, minimum, maximum, integer)
            form.addRow(label, field)
            self.form_bindings.append((name, field, "number"))

        if mode == "replay":
            path("bag_path", "bag 目录", directory=True)
        if kind == "record":
            path("output_directory", "保存目录", directory=True)
            self.path_fields["output_directory"].setText(previous.get("output_directory", self.data_directory.text()))
            self.bag_name = QLineEdit(previous.get("bag_name", datetime.now().strftime("raw_%Y%m%d_%H%M%S")))
            form.addRow("bag 名称", self.bag_name)
        elif kind == "fixed_map":
            path("fixed_map", "固定地图 .map")
            path("display_pcd", "配套底图 PCD")
            self.reference_enabled = QCheckBox("使用地图参考位姿")
            self.reference_enabled.setChecked(getattr(self, "reference_checked", False))
            self.reference_enabled.setToolTip("仅用于画布显示坐标变换，不参与算法定位")
            form.addRow(self.reference_enabled)
            self.reference_fields = {}
            reference = getattr(self, "reference_values", {})
            for name, label in [("x_cm", "参考 X cm"), ("y_cm", "参考 Y cm"),
                                ("z_cm", "参考 Z cm"), ("yaw_deg", "参考偏航 °")]:
                field = self.spin(reference.get(name, 0), -1000000, 1000000)
                form.addRow(label, field)
                self.reference_fields[name] = field
        if kind == "pcd_map":
            path("map_pcd", "地图 PCD", parameter="map_pcd")
            initialization = QComboBox()
            initialization.addItem("手动初始位姿", "manual")
            initialization.addItem("全局初始化", "global")
            initialization.setCurrentIndex(max(0, initialization.findData(get_nested(document, "initialization_mode", "manual"))))
            form.addRow("初始化", initialization)
            self.form_bindings.append(("initialization_mode", initialization, "combo"))
            for name, label in [("x_cm", "初始 X cm"), ("y_cm", "初始 Y cm"),
                                ("z_cm", "初始 Z cm"), ("yaw_deg", "初始偏航 °")]:
                number("initial_pose." + name, label, 0, -1000000)
            number("fine_leaf_cm", "精配准体素 cm", 12, .01)
            number("coarse_leaf_cm", "粗配准体素 cm", 35, .01)
            number("max_rmse_cm", "最大残差 cm", 12, .01)
            number("min_inlier_ratio", "最低匹配比例", .25, .01, 1)
            number("initial_translation_cm", "初始修正上限 cm", 100, .01)
            number("tracking_translation_cm", "跟踪修正上限 cm", 30, .01)
            number("rate", "配准频率 Hz", 2, .1, 20)
        elif kind not in ("record",):
            family = ALGORITHMS[self.algorithm.currentData()].family
            number("preprocess.blind", "盲区 cm", 10 if family == "livo2" else 50, .01)
            number("preprocess.filter_size_surf" if family == "livo2" else "filter_size_surf",
                   "降采样体素 cm", 10 if family == "livo2" else 50, .01)
            number("lio.max_iterations" if family == "livo2" else "max_iteration",
                   "迭代次数", 5 if family == "livo2" else 3, 1, 100, True)
            if self.algorithm.currentData() == "fast_livo2_manual_weighted":
                path("trusted_pcd", "可信点云 PCD", parameter="manual_weight.trusted_pcd")
                number("manual_weight.radius", "可信半径 cm", 10, .01)
                number("manual_weight.unknown", "其它区域权重", .3, .01, 1)
                number("manual_weight.trusted", "可信区域权重", 1, .01, 1)
            if self.algorithm.currentData() == "fast_lio_weighted":
                number("static_confidence.calibration_seconds", "静态采样 s", 5, .1, 120)
                number("static_confidence.voxel_size", "可信体素 cm", 50, .01)
                number("static_confidence.min_fraction", "最低出现比例", .6, .01, 1)
                number("static_confidence.unknown_weight", "未知区域权重", .3, .01, 1)
        self.common_page.setWidget(container)

    def sync_form(self):
        if self.tabs.currentIndex() != 0:
            return
        document = parse_parameter_yaml(self.yaml_editor.toPlainText())
        for name, widget, kind in self.form_bindings:
            value = widget.text() if kind == "path" else widget.currentData() if kind == "combo" else widget.value()
            set_nested(document, name, value)
        self.yaml_editor.setPlainText(dump_parameter_yaml(document))
        if hasattr(self, "reference_fields"):
            try:
                self.reference_values = {name: widget.value() for name, widget in self.reference_fields.items()}
                self.reference_checked = self.reference_enabled.isChecked()
            except RuntimeError:
                pass

    def tab_changed(self, index):
        try:
            if index == 1:
                # Tab selection has already changed, so explicitly flush the common form.
                self.tabs.blockSignals(True)
                try:
                    self.tabs.setCurrentIndex(0)
                    self.sync_form()
                finally:
                    self.tabs.setCurrentIndex(1)
                    self.tabs.blockSignals(False)
            else:
                parse_parameter_yaml(self.yaml_editor.toPlainText())
                self.rebuild_form()
        except (ValueError, yaml.YAMLError) as error:
            self.validation_label.setText(str(error))
            self.tabs.blockSignals(True)
            self.tabs.setCurrentIndex(1)
            self.tabs.blockSignals(False)

    def task_payload(self):
        self.sync_form()
        parse_parameter_yaml(self.yaml_editor.toPlainText())
        kind = self.effective_kind()
        payload = {
            "kind": self.task_mode.currentData(), "algorithm": self.algorithm.currentData(),
            "driver": self.driver.isChecked(), "pipeline": self.pipeline.currentData(),
            "log_directory": self.data_directory.text(), "playback_rate": self.speed.value(),
            "reference_enabled": False,
        }
        for key, field in self.path_fields.items():
            payload[key] = field.text()
        if kind == "fixed_map":
            payload["reference_enabled"] = self.reference_enabled.isChecked()
            payload["reference_pose"] = {name: widget.value() for name, widget in self.reference_fields.items()}
        if kind == "record":
            payload["bag_name"] = self.bag_name.text().strip()
        elif kind == "pcd_map":
            payload["config_yaml"] = self.yaml_editor.toPlainText()
        else:
            payload["params_yaml"] = self.yaml_editor.toPlainText()
        return payload

    def validate_task(self):
        try:
            self.client.request("validate", self.task_payload())
        except Exception as error:
            self.on_response("validate", False, str(error))

    def start_task(self):
        try:
            payload = self.task_payload()
            self.save_session(payload)
            self.busy = True
            self.refresh_buttons()
            self.active_task = payload
            self.last_rendered_pose = None
            self.last_rendered_trace = []
            self.last_cloud = None
            self.map_trace = []
            self.canvas.trace = []
            self.canvas.pose = None
            self.canvas.clear_map()
            self.canvas.update()
            for plot in self.plots.values():
                plot.samples.clear()
            self.client.request("start", payload)
        except Exception as error:
            self.busy = False
            self.on_response("start", False, str(error))

    def request_stop(self):
        self.busy = True
        self.refresh_buttons()
        self.client.request("stop")

    def preview_map(self):
        kind = self.effective_kind()
        field = self.path_fields.get("map_pcd" if kind == "pcd_map" else "display_pcd")
        path = field.text() if field else ""
        if not path:
            path = QFileDialog.getOpenFileName(self, "选择 PCD 底图", self.data_directory.text(), "PCD (*.pcd)")[0]
        if path:
            self.statusBar().showMessage("正在加载 PCD 底图")
            self.client.request("map_preview", {"path": path})

    def change_speed(self):
        if self.active_task and self.active_task.get("kind") == "replay":
            self.client.request("playback", {"action": "rate", "rate": self.speed.value()})

    def on_connection(self, connected, text):
        self.connection_label.setText(text)
        self.connection_label.setStyleSheet(f"color: {'#087c6d' if connected else '#a86d2b'}")
        self.refresh_buttons()

    def refresh_buttons(self):
        connected = self.client.connected
        running = bool(self.last_data and self.last_data.get("task"))
        self.start_button.setEnabled(connected and not running and not self.busy)
        self.stop_button.setEnabled(connected and running and not self.busy)
        self.settings_panel.setEnabled(not running and not self.busy)
        replay = running and self.last_data["task"].get("kind") == "replay"
        paused = self.last_data.get("playback", {}).get("paused", True) if self.last_data else True
        complete = self.last_data and self.last_data.get("process_state") == "COMPLETE"
        self.pause_button.setEnabled(connected and replay and not paused and not complete)
        self.resume_button.setEnabled(connected and replay and paused and not complete)

    def on_response(self, command, ok, result):
        if command in ("start", "stop"):
            self.busy = False
        if not ok:
            self.validation_label.setText(str(result))
            self.validation_label.setStyleSheet("color: #b5463e")
            self.log(str(result))
        elif command == "validate":
            self.validation_label.setText("路径与配置检查通过")
            self.validation_label.setStyleSheet("color: #087c6d")
        elif command == "map_preview":
            self.canvas.set_map(result)
            self.statusBar().showMessage(f"底图已加载 · 投影点 {result['point_count']}")
        elif command == "start":
            self.validation_label.setText("任务已启动")
            if self.active_task:
                kind = self.active_task.get("pipeline", "") if self.active_task["kind"] == "replay" else self.active_task["kind"]
                if kind == "pcd_map":
                    self.preview_map()
                elif kind == "fixed_map" and self.active_task.get("reference_enabled") and self.active_task.get("display_pcd"):
                    self.preview_map()
        elif command == "stop" and result.get("recording"):
            recording = result["recording"]
            self.validation_label.setText("录制文件已核对" if recording.get("valid") else
                                          "录制核对失败，请查看事件日志")
        self.refresh_buttons()

    def on_telemetry(self, data):
        self.last_data, self.last_received = data, time.monotonic()
        task = data.get("task")
        if task:
            self.active_task = task
        self.state_label.setText(data.get("state", "STOPPED"))
        self.state_label.setStyleSheet(f"color: {'#b14e48' if data.get('state') in ('ERROR', 'LOST') else '#087c6d'}")
        self.reason.setText(data.get("reason") or data.get("process_state", ""))
        self.render_inputs()
        for key, widget in self.metric_labels.items():
            value = data.get("metrics", {}).get(key)
            widget.setText(f"{value:.2f}" if isinstance(value, (int, float)) and math.isfinite(value) else "不可用")
        for key, plot in self.plots.items():
            plot.add(data.get("metrics", {}).get(key))
        for line in data.get("events", []):
            if line not in self.seen_events:
                self.seen_events.add(line)
                self.log(line)
        self.run_log_label.setText(data.get("log_directory", ""))
        cloud = data.get("cloud")
        task_kind = task.get("pipeline_kind", task.get("kind")) if task else None
        if cloud and cloud.get("points_cm_b64") != self.last_cloud:
            self.last_cloud = cloud.get("points_cm_b64")
            if task_kind != "pcd_map":
                pairs = list(struct.iter_unpack("<ff", base64.b64decode(self.last_cloud)))
                if task_kind == "fixed_map" and task.get("reference_enabled"):
                    reference = task["reference_pose"]
                    pairs = [(pose["x_cm"], pose["y_cm"]) for pose in
                             (transform_local_pose(x, y, 0, 0, reference) for x, y in pairs)]
                self.canvas.cloud_points = QPolygonF([QPointF(x, y) for x, y in pairs])
        if task_kind == "pcd_map":
            self.canvas.cloud_points = QPolygonF()
        self.render_pose()
        self.refresh_buttons()

    def task_is_active(self):
        data = self.last_data or {}
        return bool(data.get("task") and data.get("process_state", data.get("state")) not in
                    {"STOPPED", "STOPPING", "COMPLETE", "ERROR"})

    def render_inputs(self):
        data = self.last_data or {}
        active = self.task_is_active()
        elapsed = max(0, time.monotonic() - self.last_received) if self.last_received else 0
        elapsed += data.get("transport_age_s", 0)
        for key, widget in self.input_labels.items():
            value = data.get("inputs", {}).get(key, {})
            label = "点云" if key == "lidar" else "IMU"
            count = value.get("count", 0)
            if not active:
                widget.setText(f"{label}  已停止\n累计 {count}")
                widget.setStyleSheet("color: #98a2a9")
                continue
            age = value.get("age_s")
            age = age + elapsed if age is not None else None
            valid = age is not None and age < 1.0 and value.get("valid")
            hz = value.get("hz", 0) if valid else 0
            widget.setText(f"{label}  {hz:.2f} Hz\n累计 {count} · " +
                           (f"{age:.2f} s 前" if age is not None else "未接收"))
            widget.setStyleSheet(f"color: {'#087c6d' if valid else '#9a7a4f'}")

    def render_pose(self):
        data = self.last_data or {}
        task = data.get("task") or self.active_task or {}
        kind = task.get("pipeline_kind", task.get("kind"))
        pose, trace = data.get("local_pose"), []
        frame = "本次运行局部坐标系"
        if kind == "pcd_map":
            pose = data.get("map_pose")
            frame = "地图绝对坐标系"
            if self.task_is_active() and pose and pose.get("valid"):
                point = [pose["x_cm"], pose["y_cm"], pose["yaw_deg"]]
                if not self.map_trace or point != self.map_trace[-1]:
                    self.map_trace.append(point)
                    self.map_trace = self.map_trace[-10000:]
            trace = self.map_trace
        elif pose:
            trace = pose.get("trace", [])
            if kind == "fixed_map" and task.get("reference_enabled"):
                reference = task["reference_pose"]
                trace = transform_local_trace(trace, reference)
                transformed = transform_local_pose(pose["x_cm"], pose["y_cm"], pose["z_cm"],
                                                    pose["yaw_deg"], reference)
                pose = dict(pose, **transformed)
                frame = "地图参考坐标 · 仅显示变换"
        elapsed = max(0, time.monotonic() - self.last_received) if self.last_received else 0
        elapsed += data.get("transport_age_s", 0)
        valid = bool(pose and pose.get("valid") and elapsed < 1.5 and self.task_is_active())
        if pose:
            self.last_rendered_pose = dict(pose)
            self.last_rendered_trace = trace
            self.last_rendered_frame = frame
            self.last_pose_time = self.last_received - pose.get("age_s", 0)
        elif self.last_rendered_pose:
            pose = dict(self.last_rendered_pose, valid=False,
                        age_s=time.monotonic() - self.last_pose_time)
            trace, frame = self.last_rendered_trace, self.last_rendered_frame
            elapsed = 0
        self.frame_label.setText(frame)
        for key, widget in self.pose_labels.items():
            axis = {"x_cm": "X", "y_cm": "Y", "z_cm": "Z", "yaw_deg": "偏航"}[key]
            unit = "°" if key == "yaw_deg" else "cm"
            widget.setText(f"{axis} {pose[key]:+.2f} {unit}" if pose else f"{axis}  --")
            widget.setStyleSheet(f"color: {'#253d4b' if valid else '#98a2a9'}")
        age = pose.get("age_s", 0) + elapsed if pose else None
        if not self.task_is_active():
            self.pose_age.setText("已停止 · 保留最后位置" if pose else "尚无有效位置")
        else:
            self.pose_age.setText(("有效位置" if valid else "旧位置 / 无效") +
                                 f" · {age:.2f} s 前" if age is not None else "尚无有效位置")
        self.canvas.set_telemetry(pose, trace, frame + " · cm", valid)

    def refresh_age(self):
        if self.last_received:
            self.render_pose()
            self.render_inputs()

    def log(self, line):
        text = str(line)
        if not re.match(r"^\d{2}:\d{2}:\d{2}\.\d{3}  ", text):
            text = datetime.now().strftime("%H:%M:%S") + "  " + text
        self.logs.appendPlainText(text)

    def refresh_presets(self):
        self.presets.clear()
        for path in sorted(self.preset_dir.glob("*.json")):
            self.presets.addItem(path.stem, str(path))

    def save_yaml(self):
        try:
            self.sync_form()
            text = self.yaml_editor.toPlainText()
            parse_parameter_yaml(text)
            path = QFileDialog.getSaveFileName(self, "保存配置预设",
                str(self.preset_dir / ((self.editor_key or "task") + ".yaml")), "YAML (*.yaml)")[0]
            if path:
                Path(path).write_text(text, encoding="utf-8")
                self.refresh_presets()
        except Exception as error:
            self.log(str(error))

    def import_yaml(self, path):
        try:
            text = Path(path).read_text(encoding="utf-8")
            document = parse_parameter_yaml(text)
            if self.effective_kind() != "pcd_map":
                algorithm = ALGORITHMS[self.algorithm.currentData()]
                if text.startswith("# MID360 desktop"):
                    reference = parse_parameter_yaml(
                        (algorithm.source / "config" / algorithm.config).read_text(encoding="utf-8"))
                    text, changes = upgrade_mapper_yaml(text, reference, algorithm.family)
                    document = parse_parameter_yaml(text)
                    for change in changes:
                        self.log(change)
                else:
                    document = convert_units(document, algorithm.family, True)
            self.yaml_editor.setPlainText(dump_parameter_yaml(document))
            self.rebuild_form()
        except Exception as error:
            self.log(str(error))

    def load_yaml(self):
        path = QFileDialog.getOpenFileName(self, "导入配置", str(self.preset_dir), "YAML (*.yaml *.yml)")[0]
        if path:
            self.import_yaml(path)

    def load_preset(self):
        if self.presets.currentData():
            try:
                state = json.loads(Path(self.presets.currentData()).read_text(encoding="utf-8"))
                self.apply_session(state)
            except Exception as error:
                self.log(str(error))

    def save_preset(self):
        try:
            state = self.session_state()
            path = QFileDialog.getSaveFileName(self, "保存任务预设",
                str(self.preset_dir / ((self.task_mode.currentData() or "task") + ".json")),
                "任务预设 (*.json)")[0]
            if path:
                Path(path).write_text(json.dumps(state, ensure_ascii=False, indent=2), encoding="utf-8")
                self.refresh_presets()
        except Exception as error:
            self.log(str(error))

    def reset_yaml(self):
        self.yaml_editor.setPlainText(self.default_yaml())
        self.rebuild_form()

    def save_session(self, payload=None):
        state = self.session_state(payload)
        (self.config_dir / "session.json").write_text(json.dumps(state, ensure_ascii=False, indent=2), encoding="utf-8")

    def session_state(self, payload=None):
        if payload is None:
            payload = self.task_payload()
        self.yaml_cache[self.editor_key] = self.yaml_editor.toPlainText()
        return {"task": payload, "yaml_cache": dict(self.yaml_cache), "editor_key": self.editor_key,
                "yaml": self.yaml_editor.toPlainText(), "advanced": self.advanced_algorithms.isChecked()}

    def apply_session(self, state):
        task = state["task"]
        self.updating_editor = True
        for widget in (self.task_mode, self.pipeline, self.advanced_algorithms, self.algorithm):
            widget.blockSignals(True)
        self.task_mode.setCurrentIndex(max(0, self.task_mode.findData(task["kind"])))
        self.pipeline.setCurrentIndex(max(0, self.pipeline.findData(task.get("pipeline", "odometry"))))
        self.advanced_algorithms.setChecked(state.get("advanced", False))
        self.refresh_algorithms()
        self.algorithm.setCurrentIndex(max(0, self.algorithm.findData(task.get("algorithm"))))
        for widget in (self.task_mode, self.pipeline, self.advanced_algorithms, self.algorithm):
            widget.blockSignals(False)
        self.data_directory.setText(task.get("log_directory", str(Path.home())))
        self.speed.setValue(task.get("playback_rate", 1))
        self.driver.setChecked(task.get("driver", True))
        self.yaml_cache = dict(state.get("yaml_cache", {}))
        self.editor_key = None
        self.form_bindings = []
        self.path_fields = {}
        self.paths_values = dict(task)
        for attribute in ("reference_fields", "reference_enabled", "bag_name"):
            if hasattr(self, attribute):
                delattr(self, attribute)
        self.reference_values = task.get("reference_pose", {})
        self.reference_checked = task.get("reference_enabled", False)
        self.yaml_cache[self.key()] = state["yaml"]
        self.updating_editor = False
        self.update_editor()

    def restore_session(self):
        path = self.config_dir / "session.json"
        if not path.is_file():
            return
        try:
            state = json.loads(path.read_text(encoding="utf-8"))
            self.apply_session(state)
        except Exception as error:
            self.log(f"上次配置未恢复 {error}")

    def closeEvent(self, event):
        if self.allow_close:
            event.accept()
            return
        event.ignore()
        if not self.closing:
            try:
                self.save_session()
            except Exception:
                pass
            self.closing = True
            self.setEnabled(False)
            self.statusBar().showMessage("正在停止任务并关闭 WSL 服务，请等待录制文件保存")
            self.client.shutdown()

    def finish_close(self):
        self.allow_close = True
        self.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--distro", default="Ubuntu")
    parser.add_argument("--smoke-test", type=Path)
    args = parser.parse_args()
    app = QApplication(sys.argv[:1])
    for filename in ("msyh.ttc", "msyhbd.ttc"):
        font = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts" / filename
        if font.is_file():
            QFontDatabase.addApplicationFont(str(font))
    app.setFont(QFont("Microsoft YaHei UI", 9))
    app.setOrganizationName("MID360")
    app.setApplicationName("MID360Desktop")
    window = MainWindow(args.distro)
    window.show()
    if args.smoke_test:
        output = args.smoke_test
        output.mkdir(parents=True, exist_ok=True)
        result = {"connected": False, "packaged": bool(getattr(sys, "frozen", False))}

        def finish_smoke():
            window.grab().save(str(output / "native-window.png"))
            (output / "startup-report.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
            window.close()

        def check_connection(connected, _text):
            if connected and not result["connected"]:
                result["connected"] = True
                window.client.request("catalog")
                QTimer.singleShot(2000, finish_smoke)

        def check_response(command, ok, data):
            if command == "catalog":
                result["catalog_ok"] = bool(ok and len(data.get("algorithms", [])) == 5)

        window.client.connection.connect(check_connection)
        window.client.response.connect(check_response)
        QTimer.singleShot(90000, lambda: finish_smoke() if not result["connected"] else None)
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
