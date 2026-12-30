#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
底盘 C 板 CMSIS-DAP 不停机实时分页波形工具 (SWD Scope)
- 直接从 Keil 生成的 chassis_task.axf 自动解析全局变量与结构体偏移（重编译后自动适配）
- 使用 pyOCD attach 模式后台读 RAM，不复位、不暂停 MCU，绕开 Keil 32KB 调试限制
- 分页分类实时绘制自瞄 Yaw 跟踪、Yaw PID/前馈、视觉 0x0FF 原始数据、双板状态波形
"""

import argparse
import csv
import math
import os
import struct
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np
from elftools.elf.elffile import ELFFile
from PySide6 import QtCore, QtGui, QtWidgets
import pyqtgraph as pg

DEFAULT_AXF = os.path.abspath(
    os.path.join(
        os.path.dirname(__file__),
        "..",
        "chassis",
        "MDK-ARM",
        "chassis_task",
        "chassis_task.axf",
    )
)

RAD_TO_DEG = 180.0 / math.pi
RADS_TO_RPM = 60.0 / (2.0 * math.pi)


def rad_format(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


@dataclass
class FieldSpec:
    offset: int
    fmt: str  # struct format char e.g. '<f', '<h', '<B', '<I'
    size: int


class ElfStructResolver:
    """自动从 ARMCC .axf 的 .symtab + DWARF 解析全局变量地址及结构体成员偏移"""

    def __init__(self, axf_path: str):
        self.axf_path = axf_path
        self.symbols: Dict[str, Tuple[int, int]] = {}
        self.struct_fields: Dict[str, Dict[str, FieldSpec]] = {}
        self._load()

    def _load(self) -> None:
        with open(self.axf_path, "rb") as f:
            elf = ELFFile(f)
            symtab = elf.get_section_by_name(".symtab")
            if symtab is None:
                raise RuntimeError("AXF 中未找到 .symtab 符号表，请确认 Keil 勾选了 Debug Information")
            for sym in symtab.iter_symbols():
                if sym.name and sym["st_value"] != 0:
                    self.symbols[sym.name] = (sym["st_value"], sym["st_size"])

            if not elf.has_dwarf_info():
                raise RuntimeError("AXF 中未找到 DWARF 调试信息")

            dwarf = elf.get_dwarf_info()
            target_vars = {"gimbal_para", "vision_cmd", "gimbal_board_rx"}
            found_vars = set()

            for cu in dwarf.iter_CUs():
                for die in cu.iter_DIEs():
                    if die.tag != "DW_TAG_variable":
                        continue
                    name_attr = die.attributes.get("DW_AT_name")
                    if not name_attr:
                        continue
                    var_name = name_attr.value.decode("utf-8", errors="ignore")
                    if var_name not in target_vars or var_name in found_vars:
                        continue
                    if "DW_AT_type" not in die.attributes:
                        continue
                    struct_die = self._resolve_type(die.get_DIE_from_attribute("DW_AT_type"))
                    if struct_die and struct_die.tag == "DW_TAG_structure_type":
                        fields: Dict[str, FieldSpec] = {}
                        self._extract_struct_fields(struct_die, "", 0, fields)
                        self.struct_fields[var_name] = fields
                        found_vars.add(var_name)
                if found_vars == target_vars:
                    break

        missing = target_vars - set(self.struct_fields.keys())
        if missing:
            raise RuntimeError(f"未能从 AXF 解析以下结构体 DWARF 信息: {missing}")

    def _resolve_type(self, die):
        seen = set()
        while die is not None and die.offset not in seen:
            seen.add(die.offset)
            if die.tag in ("DW_TAG_typedef", "DW_TAG_volatile_type", "DW_TAG_const_type"):
                if "DW_AT_type" not in die.attributes:
                    return None
                die = die.get_DIE_from_attribute("DW_AT_type")
            else:
                return die
        return None

    def _base_type_fmt(self, die) -> Optional[Tuple[str, int]]:
        if die is None:
            return None
        if die.tag == "DW_TAG_enumeration_type":
            sz = die.attributes["DW_AT_byte_size"].value if "DW_AT_byte_size" in die.attributes else 1
            return {1: ("<B", 1), 2: ("<H", 2), 4: ("<I", 4)}.get(sz, ("<B", 1))
        if die.tag == "DW_TAG_pointer_type":
            return ("<I", 4)
        if die.tag != "DW_TAG_base_type":
            return None
        sz = die.attributes["DW_AT_byte_size"].value
        enc = die.attributes["DW_AT_encoding"].value
        # DW_ATE_float=4, signed=5/6, unsigned=7/8, boolean=2
        if enc == 4:
            return ("<f", 4) if sz == 4 else ("<d", 8)
        if enc in (5, 6):
            return {1: ("<b", 1), 2: ("<h", 2), 4: ("<i", 4)}.get(sz)
        if enc in (2, 7, 8):
            return {1: ("<B", 1), 2: ("<H", 2), 4: ("<I", 4)}.get(sz)
        return None

    def _member_offset(self, member_die) -> int:
        loc = member_die.attributes.get("DW_AT_data_member_location")
        if not loc:
            return 0
        val = loc.value
        if isinstance(val, int):
            return val
        if isinstance(val, list) and len(val) >= 2 and val[0] == 0x23:  # DW_OP_plus_uconst
            # LEB128 decode
            res = 0
            shift = 0
            for b in val[1:]:
                res |= (b & 0x7F) << shift
                if (b & 0x80) == 0:
                    break
                shift += 7
            return res
        return 0

    def _extract_struct_fields(
        self, struct_die, prefix: str, base_off: int, out: Dict[str, FieldSpec]
    ) -> None:
        for child in struct_die.iter_children():
            if child.tag != "DW_TAG_member":
                continue
            name_attr = child.attributes.get("DW_AT_name")
            if not name_attr or "DW_AT_type" not in child.attributes:
                continue
            mname = name_attr.value.decode("utf-8", errors="ignore")
            moff = base_off + self._member_offset(child)
            full_name = f"{prefix}.{mname}" if prefix else mname
            t_die = self._resolve_type(child.get_DIE_from_attribute("DW_AT_type"))
            if t_die is None:
                continue
            if t_die.tag == "DW_TAG_structure_type":
                self._extract_struct_fields(t_die, full_name, moff, out)
            elif t_die.tag == "DW_TAG_array_type":
                if "DW_AT_type" not in t_die.attributes:
                    continue
                et_die = self._resolve_type(t_die.get_DIE_from_attribute("DW_AT_type"))
                # 只展开第 [0] 个元素（如 gimbal_motor[0]）
                if et_die and et_die.tag == "DW_TAG_structure_type":
                    self._extract_struct_fields(et_die, f"{full_name}[0]", moff, out)
            else:
                bf = self._base_type_fmt(t_die)
                if bf:
                    out[full_name] = FieldSpec(offset=moff, fmt=bf[0], size=bf[1])

    def unpack(self, var_name: str, raw: bytes, field: str) -> float:
        spec = self.struct_fields[var_name][field]
        return float(struct.unpack_from(spec.fmt, raw, spec.offset)[0])


class SwdReaderThread(QtCore.QThread):
    sample_ready = QtCore.Signal(dict)
    status_changed = QtCore.Signal(str, bool)

    def __init__(self, resolver: ElfStructResolver, sample_hz: float = 80.0):
        super().__init__()
        self.resolver = resolver
        self.period = 1.0 / max(10.0, sample_hz)
        self._stop_event = threading.Event()
        self.connected = False

    def stop(self) -> None:
        self._stop_event.set()

    def run(self) -> None:
        try:
            from pyocd.core.helpers import ConnectHelper
        except Exception as e:
            self.status_changed.emit(f"导入 pyocd 失败: {e}", False)
            return

        gp_addr, gp_size = self.resolver.symbols["gimbal_para"]
        vc_addr, vc_size = self.resolver.symbols["vision_cmd"]
        rx_addr, rx_size = self.resolver.symbols["gimbal_board_rx"]

        self.status_changed.emit("正在连接 CMSIS-DAP (attach 不停机模式)...", False)
        try:
            session = ConnectHelper.session_with_chosen_probe(
                blocking=False,
                return_first=True,
                options={
                    "target_override": "cortex_m",
                    "connect_mode": "attach",
                    "frequency": 4000000,
                },
            )
            if session is None:
                self.status_changed.emit("未检测到 CMSIS-DAP！请确认已插好下载器且已退出 Keil Debug", False)
                return
        except Exception as e:
            self.status_changed.emit(f"连接 CMSIS-DAP 失败: {e}", False)
            return

        t0 = time.perf_counter()
        cnt = 0
        rate_t = t0
        try:
            with session:
                target = session.target
                self.connected = True
                self.status_changed.emit("已连接 CMSIS-DAP，正在实时采样...", True)

                while not self._stop_event.is_set():
                    loop_t = time.perf_counter()
                    gp_raw = bytes(target.read_memory_block8(gp_addr, gp_size))
                    vc_raw = bytes(target.read_memory_block8(vc_addr, vc_size))
                    rx_raw = bytes(target.read_memory_block8(rx_addr, rx_size))

                    r = self.resolver
                    yaw_set = r.unpack("gimbal_para", gp_raw, "yaw_angle_set")
                    yaw_ins = r.unpack("gimbal_para", gp_raw, "yaw_angle_ins")
                    yaw_err = rad_format(yaw_set - yaw_ins)
                    yaw_gyro = r.unpack("gimbal_para", gp_raw, "yaw_world_gyro_rads")
                    yaw_pos_out = r.unpack("gimbal_para", gp_raw, "yaw_pos_out")
                    yaw_rel = r.unpack("gimbal_para", gp_raw, "yaw_relatively_angle")
                    yaw_cur = r.unpack("gimbal_para", gp_raw, "yaw_cur_filt")
                    speed_set = r.unpack("gimbal_para", gp_raw, "gimbal_motor[0].speed_set")
                    aimbot_act = r.unpack("gimbal_para", gp_raw, "aimbot_active")
                    vis_vel_ff = r.unpack("gimbal_para", gp_raw, "vision_yaw_vel_ff")
                    chassis_gz = r.unpack("gimbal_para", gp_raw, "chassis_gyro_z_filt")

                    vis_yaw = r.unpack("vision_cmd", vc_raw, "yaw")
                    vis_pitch = r.unpack("vision_cmd", vc_raw, "pitch")
                    vis_dist = r.unpack("vision_cmd", vc_raw, "horizon_distance")
                    vis_ctrl = r.unpack("vision_cmd", vc_raw, "control")
                    vis_shoot = r.unpack("vision_cmd", vc_raw, "shoot")

                    imu_ready = r.unpack("gimbal_board_rx", rx_raw, "imu_ready")
                    dm_folded = r.unpack("gimbal_board_rx", rx_raw, "dm_folded")
                    fric_ready = r.unpack("gimbal_board_rx", rx_raw, "fric_ready")
                    safe_stop = r.unpack("gimbal_board_rx", rx_raw, "safe_stop")
                    bullet_spd = r.unpack("gimbal_board_rx", rx_raw, "reported_bullet_speed")

                    now = time.perf_counter() - t0
                    self.sample_ready.emit(
                        {
                            "t": now,
                            # Page 1: 自瞄 Yaw 跟踪
                            "yaw_set_deg": yaw_set * RAD_TO_DEG,
                            "yaw_ins_deg": yaw_ins * RAD_TO_DEG,
                            "vis_yaw_deg": vis_yaw * RAD_TO_DEG,
                            "yaw_err_deg": yaw_err * RAD_TO_DEG,
                            "aimbot_active": aimbot_act,
                            # Page 2: Yaw PID 与前馈
                            "speed_set_rpm": speed_set,
                            "yaw_gyro_rpm": yaw_gyro * RADS_TO_RPM,
                            "yaw_pos_out_rpm": yaw_pos_out,
                            "vis_vel_ff_rpm": vis_vel_ff * RADS_TO_RPM,
                            "yaw_cur": yaw_cur,
                            # Page 3: 视觉 0x0FF / 0x101 数据
                            "vis_pitch_deg": vis_pitch * RAD_TO_DEG,
                            "vis_dist_m": vis_dist,
                            "bullet_spd_mps": bullet_spd,
                            "vis_ctrl": vis_ctrl,
                            "vis_shoot": vis_shoot,
                            # Page 4: 双板与底盘状态
                            "yaw_rel_deg": yaw_rel * RAD_TO_DEG,
                            "chassis_gz_rpm": chassis_gz * RADS_TO_RPM,
                            "imu_ready": imu_ready,
                            "dm_folded": dm_folded,
                            "fric_ready": fric_ready,
                            "safe_stop": safe_stop,
                        }
                    )

                    cnt += 1
                    dt_rate = time.perf_counter() - rate_t
                    if dt_rate >= 1.0:
                        hz = cnt / dt_rate
                        self.status_changed.emit(f"已连接 CMSIS-DAP | 采样率 {hz:.1f} Hz", True)
                        cnt = 0
                        rate_t = time.perf_counter()

                    elapsed = time.perf_counter() - loop_t
                    sleep_s = self.period - elapsed
                    if sleep_s > 0.0005:
                        time.sleep(sleep_s)
        except Exception as e:
            self.status_changed.emit(f"SWD 读取中断: {e}", False)
        finally:
            self.connected = False


class ScopeTab(QtWidgets.QWidget):
    """单个波形分页：支持上下双图、通道勾选、实时数值显示"""

    def __init__(
        self,
        top_title: str,
        top_unit: str,
        top_channels: List[Tuple[str, str, str, Optional[QtCore.Qt.PenStyle]]],
        bot_title: str,
        bot_unit: str,
        bot_channels: List[Tuple[str, str, str, Optional[QtCore.Qt.PenStyle]]],
    ):
        super().__init__()
        self.curves: Dict[str, pg.PlotDataItem] = {}
        self.labels: Dict[str, QtWidgets.QLabel] = {}
        self.checks: Dict[str, QtWidgets.QCheckBox] = {}
        self.scales: Dict[str, float] = {}

        layout = QtWidgets.QHBoxLayout(self)
        plot_box = QtWidgets.QVBoxLayout()

        self.top_plot = pg.PlotWidget(title=top_title)
        self.top_plot.showGrid(x=True, y=True, alpha=0.3)
        self.top_plot.setLabel("left", top_unit)
        self.top_plot.addLegend(offset=(10, 10))

        self.bot_plot = pg.PlotWidget(title=bot_title)
        self.bot_plot.showGrid(x=True, y=True, alpha=0.3)
        self.bot_plot.setLabel("left", bot_unit)
        self.bot_plot.setLabel("bottom", "时间 (s)")
        self.bot_plot.addLegend(offset=(10, 10))
        self.bot_plot.setXLink(self.top_plot)

        plot_box.addWidget(self.top_plot, stretch=3)
        plot_box.addWidget(self.bot_plot, stretch=2)
        layout.addLayout(plot_box, stretch=5)

        # 右侧实时数值与开关面板
        side = QtWidgets.QVBoxLayout()
        side.setAlignment(QtCore.Qt.AlignmentFlag.AlignTop)

        def add_group(group_title: str, plot_widget: pg.PlotWidget, chs):
            box = QtWidgets.QGroupBox(group_title)
            v = QtWidgets.QVBoxLayout(box)
            for key, label, color, style in chs:
                pen = pg.mkPen(color=color, width=2, style=style or QtCore.Qt.PenStyle.SolidLine)
                curve = plot_widget.plot([], [], name=label, pen=pen)
                self.curves[key] = curve

                row = QtWidgets.QHBoxLayout()
                cb = QtWidgets.QCheckBox(label)
                cb.setChecked(True)
                cb.setStyleSheet(f"color: {color}; font-weight: bold;")
                cb.toggled.connect(lambda checked, c=curve: c.setVisible(checked))
                val_lbl = QtWidgets.QLabel("0.00")
                val_lbl.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter)
                val_lbl.setMinimumWidth(72)
                val_lbl.setStyleSheet("font-family: Consolas, monospace; font-size: 13px;")
                row.addWidget(cb)
                row.addWidget(val_lbl)
                v.addLayout(row)
                self.checks[key] = cb
                self.labels[key] = val_lbl
            side.addWidget(box)

        add_group(top_title, self.top_plot, top_channels)
        add_group(bot_title, self.bot_plot, bot_channels)
        side.addStretch(1)

        side_w = QtWidgets.QWidget()
        side_w.setLayout(side)
        side_w.setFixedWidth(260)
        layout.addWidget(side_w)

    def update_data(self, t_arr: np.ndarray, buffers: Dict[str, deque], win_sec: float) -> None:
        if len(t_arr) == 0:
            return
        t_end = t_arr[-1]
        t_start = max(0.0, t_end - win_sec)
        for key, curve in self.curves.items():
            buf = buffers[key]
            y_arr = np.fromiter(buf, dtype=np.float64, count=len(buf))
            if len(y_arr) == len(t_arr):
                curve.setData(t_arr, y_arr)
                self.labels[key].setText(f"{y_arr[-1]:7.2f}")
        self.top_plot.setXRange(t_start, t_end, padding=0.01)


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, axf_path: str):
        super().__init__()
        self.setWindowTitle("果冻步兵 · 底盘 C 板自瞄 SWD 实时波形 (CMSIS-DAP)")
        self.resize(1380, 820)

        self.axf_path = axf_path
        self.resolver: Optional[ElfStructResolver] = None
        self.reader: Optional[SwdReaderThread] = None
        self.paused = False
        self.win_sec = 10.0
        self.max_pts = 2500

        self.keys = [
            "yaw_set_deg", "yaw_ins_deg", "vis_yaw_deg", "yaw_err_deg", "aimbot_active",
            "speed_set_rpm", "yaw_gyro_rpm", "yaw_pos_out_rpm", "vis_vel_ff_rpm", "yaw_cur",
            "vis_pitch_deg", "vis_dist_m", "bullet_spd_mps", "vis_ctrl", "vis_shoot",
            "yaw_rel_deg", "chassis_gz_rpm", "imu_ready", "dm_folded", "fric_ready", "safe_stop",
        ]
        self.t_buf: deque = deque(maxlen=self.max_pts)
        self.buffers: Dict[str, deque] = {k: deque(maxlen=self.max_pts) for k in self.keys}

        self._build_ui()
        self._load_axf(self.axf_path)

        self.ui_timer = QtCore.QTimer(self)
        self.ui_timer.timeout.connect(self._refresh_plots)
        self.ui_timer.start(33)  # ~30 FPS UI 刷新

    def _build_ui(self) -> None:
        pg.setConfigOptions(antialias=True, background="#181A1F", foreground="#E0E0E0")

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        main_layout = QtWidgets.QVBoxLayout(central)

        # 顶部控制栏
        bar = QtWidgets.QHBoxLayout()
        self.btn_connect = QtWidgets.QPushButton("连接 CMSIS-DAP")
        self.btn_connect.clicked.connect(self._toggle_connect)
        self.btn_pause = QtWidgets.QPushButton("暂停")
        self.btn_pause.clicked.connect(self._toggle_pause)
        self.btn_clear = QtWidgets.QPushButton("清空波形")
        self.btn_clear.clicked.connect(self._clear_data)
        self.btn_csv = QtWidgets.QPushButton("导出 CSV")
        self.btn_csv.clicked.connect(self._export_csv)
        self.btn_axf = QtWidgets.QPushButton("选择 .axf")
        self.btn_axf.clicked.connect(self._choose_axf)

        self.win_combo = QtWidgets.QComboBox()
        self.win_combo.addItems(["5 秒", "10 秒", "20 秒"])
        self.win_combo.setCurrentIndex(1)
        self.win_combo.currentIndexChanged.connect(self._on_window_changed)

        self.status_lbl = QtWidgets.QLabel("就绪")
        self.status_lbl.setStyleSheet("padding: 4px 10px; font-weight: bold;")

        bar.addWidget(self.btn_connect)
        bar.addWidget(self.btn_pause)
        bar.addWidget(self.btn_clear)
        bar.addWidget(self.btn_csv)
        bar.addWidget(self.btn_axf)
        bar.addWidget(QtWidgets.QLabel("时间窗:"))
        bar.addWidget(self.win_combo)
        bar.addStretch(1)
        bar.addWidget(self.status_lbl)
        main_layout.addLayout(bar)

        # 分页标签
        self.tabs = QtWidgets.QTabWidget()
        dash = QtCore.Qt.PenStyle.DashLine

        self.tab_aimbot = ScopeTab(
            "自瞄 Yaw 目标 vs 实际 (deg)", "角度 (°)",
            [
                ("yaw_set_deg", "目标 Yaw (set)", "#FF5252", None),
                ("yaw_ins_deg", "实际 Yaw (IMU)", "#4CAF50", None),
                ("vis_yaw_deg", "视觉原始 Yaw", "#FFD740", dash),
            ],
            "Yaw 跟踪误差 (deg) 与接管标志", "误差 (°) / 状态",
            [
                ("yaw_err_deg", "跟踪误差 (set-ins)", "#40C4FF", None),
                ("aimbot_active", "自瞄接管 (0/1)", "#E040FB", dash),
            ],
        )

        self.tab_pid = ScopeTab(
            "Yaw 速度内环与视觉前馈 (rpm)", "转速 (rpm)",
            [
                ("speed_set_rpm", "速度目标 speed_set", "#FF5252", None),
                ("yaw_gyro_rpm", "云台实际转速 (IMU)", "#4CAF50", None),
                ("yaw_pos_out_rpm", "位置环输出 pos_out", "#448AFF", None),
                ("vis_vel_ff_rpm", "视觉速度前馈", "#FFD740", dash),
            ],
            "GM6020 输出电流", "电流值 (±16000)",
            [
                ("yaw_cur", "6020 输出电流", "#FFAB40", None),
            ],
        )

        self.tab_vision = ScopeTab(
            "视觉 0x0FF 目标角度 (deg)", "角度 (°)",
            [
                ("vis_yaw_deg", "视觉 Yaw", "#FF5252", None),
                ("vis_pitch_deg", "视觉 Pitch", "#69F0AE", None),
            ],
            "上报弹速 (m/s) / 距离 (m) / 控制标志", "m/s / m / 标志",
            [
                ("bullet_spd_mps", "上报弹速 (m/s)", "#FFAB40", None),
                ("vis_dist_m", "目标距离 (m)", "#40C4FF", None),
                ("vis_ctrl", "锁定 control (0/1)", "#FFD740", dash),
                ("vis_shoot", "开火 shoot (0/1)", "#E040FB", dash),
            ],
        )

        self.tab_state = ScopeTab(
            "云台相对角与底盘自旋", "角度(°) / 转速(rpm)",
            [
                ("yaw_rel_deg", "云台相对角 yaw_rel (°)", "#FF5252", None),
                ("chassis_gz_rpm", "底盘陀螺仪 Z (rpm)", "#40C4FF", None),
            ],
            "双板安全与就绪状态 (0/1)", "状态位",
            [
                ("imu_ready", "imu_ready", "#69F0AE", None),
                ("dm_folded", "dm_folded", "#FFD740", None),
                ("fric_ready", "fric_ready", "#448AFF", None),
                ("safe_stop", "safe_stop", "#FF5252", dash),
            ],
        )

        self.tabs.addTab(self.tab_aimbot, "1. 自瞄 Yaw 跟踪")
        self.tabs.addTab(self.tab_pid, "2. Yaw PID 与前馈")
        self.tabs.addTab(self.tab_vision, "3. 视觉 0x0FF 数据")
        self.tabs.addTab(self.tab_state, "4. 双板与底盘状态")
        self.tab_list = [self.tab_aimbot, self.tab_pid, self.tab_vision, self.tab_state]

        main_layout.addWidget(self.tabs)

    def _load_axf(self, path: str) -> None:
        try:
            self.resolver = ElfStructResolver(path)
            self.axf_path = path
            self.status_lbl.setText(f"已加载 AXF: {os.path.basename(path)}（点击连接开始读波形）")
            self.status_lbl.setStyleSheet("color: #69F0AE; padding: 4px 10px; font-weight: bold;")
        except Exception as e:
            self.resolver = None
            self.status_lbl.setText(f"AXF 解析失败: {e}")
            self.status_lbl.setStyleSheet("color: #FF5252; padding: 4px 10px; font-weight: bold;")

    def _choose_axf(self) -> None:
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "选择底盘 chassis_task.axf", os.path.dirname(self.axf_path), "AXF/ELF (*.axf *.elf)"
        )
        if path:
            if self.reader and self.reader.isRunning():
                self._toggle_connect()
            self._load_axf(path)

    def _toggle_connect(self) -> None:
        if self.reader and self.reader.isRunning():
            self.reader.stop()
            self.reader.wait(1500)
            self.reader = None
            self.btn_connect.setText("连接 CMSIS-DAP")
            self.status_lbl.setText("已断开连接")
            self.status_lbl.setStyleSheet("color: #FFD740; padding: 4px 10px; font-weight: bold;")
            return

        if self.resolver is None:
            self._load_axf(self.axf_path)
            if self.resolver is None:
                return

        self._clear_data()
        self.reader = SwdReaderThread(self.resolver, sample_hz=80.0)
        self.reader.sample_ready.connect(self._on_sample)
        self.reader.status_changed.connect(self._on_status)
        self.reader.finished.connect(self._on_reader_finished)
        self.reader.start()
        self.btn_connect.setText("断开连接")

    def _on_reader_finished(self) -> None:
        self.btn_connect.setText("连接 CMSIS-DAP")

    def _on_status(self, msg: str, ok: bool) -> None:
        self.status_lbl.setText(msg)
        color = "#69F0AE" if ok else "#FFAB40"
        self.status_lbl.setStyleSheet(f"color: {color}; padding: 4px 10px; font-weight: bold;")

    def _on_sample(self, sample: dict) -> None:
        if self.paused:
            return
        self.t_buf.append(sample["t"])
        for k in self.keys:
            self.buffers[k].append(sample[k])

    def _refresh_plots(self) -> None:
        if not self.t_buf:
            return
        t_arr = np.fromiter(self.t_buf, dtype=np.float64, count=len(self.t_buf))
        cur_tab = self.tab_list[self.tabs.currentIndex()]
        cur_tab.update_data(t_arr, self.buffers, self.win_sec)

    def _toggle_pause(self) -> None:
        self.paused = not self.paused
        self.btn_pause.setText("继续" if self.paused else "暂停")

    def _clear_data(self) -> None:
        self.t_buf.clear()
        for b in self.buffers.values():
            b.clear()

    def _on_window_changed(self, idx: int) -> None:
        self.win_sec = [5.0, 10.0, 20.0][idx]

    def _export_csv(self) -> None:
        if not self.t_buf:
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "导出波形 CSV", "aimbot_yaw_log.csv", "CSV (*.csv)"
        )
        if not path:
            return
        with open(path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(["t"] + self.keys)
            n = len(self.t_buf)
            t_list = list(self.t_buf)
            cols = [list(self.buffers[k]) for k in self.keys]
            for i in range(n):
                writer.writerow([f"{t_list[i]:.4f}"] + [f"{c[i]:.4f}" for c in cols])
        self.status_lbl.setText(f"已导出 {n} 行数据至 {os.path.basename(path)}")

    def closeEvent(self, event: QtGui.QCloseEvent) -> None:
        if self.reader and self.reader.isRunning():
            self.reader.stop()
            self.reader.wait(1500)
        event.accept()


def main() -> None:
    parser = argparse.ArgumentParser(description="底盘 C 板自瞄 SWD 实时波形工具")
    parser.add_argument("--axf", default=DEFAULT_AXF, help="chassis_task.axf 路径")
    parser.add_argument("--check", action="store_true", help="仅检查 AXF 符号解析并退出")
    args = parser.parse_args()

    if args.check:
        res = ElfStructResolver(args.axf)
        for v in ("gimbal_para", "vision_cmd", "gimbal_board_rx"):
            addr, sz = res.symbols[v]
            print(f"[OK] {v:16s} @ 0x{addr:08X} ({sz} B), fields={len(res.struct_fields[v])}")
        needed = [
            ("gimbal_para", "yaw_angle_set"),
            ("gimbal_para", "yaw_angle_ins"),
            ("gimbal_para", "yaw_world_gyro_rads"),
            ("gimbal_para", "yaw_pos_out"),
            ("gimbal_para", "yaw_relatively_angle"),
            ("gimbal_para", "yaw_cur_filt"),
            ("gimbal_para", "gimbal_motor[0].speed_set"),
            ("gimbal_para", "aimbot_active"),
            ("gimbal_para", "vision_yaw_vel_ff"),
            ("gimbal_para", "chassis_gyro_z_filt"),
            ("vision_cmd", "yaw"),
            ("vision_cmd", "pitch"),
            ("vision_cmd", "horizon_distance"),
            ("vision_cmd", "control"),
            ("vision_cmd", "shoot"),
            ("gimbal_board_rx", "imu_ready"),
            ("gimbal_board_rx", "dm_folded"),
            ("gimbal_board_rx", "fric_ready"),
            ("gimbal_board_rx", "safe_stop"),
            ("gimbal_board_rx", "reported_bullet_speed"),
        ]
        for v, fld in needed:
            sp = res.struct_fields[v][fld]
            print(f"     {v}.{fld:28s} +0x{sp.offset:03X} ({sp.fmt})")
        return

    app = QtWidgets.QApplication(sys.argv)
    win = MainWindow(args.axf)
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
