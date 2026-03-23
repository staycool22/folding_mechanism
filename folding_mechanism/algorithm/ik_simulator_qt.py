import math
import os
import sys

try:
    from PyQt5.QtCore import Qt, QTimer
    from PyQt5.QtGui import QColor, QPainter, QPen
    from PyQt5.QtWidgets import (
        QApplication,
        QComboBox,
        QCheckBox,
        QDoubleSpinBox,
        QFormLayout,
        QGridLayout,
        QGroupBox,
        QHBoxLayout,
        QLabel,
        QPushButton,
        QTableWidget,
        QTableWidgetItem,
        QVBoxLayout,
        QWidget,
    )
    QT_BACKEND = "PyQt5"
except ImportError:
    from PySide6.QtCore import Qt, QTimer
    from PySide6.QtGui import QColor, QPainter, QPen
    from PySide6.QtWidgets import (
        QApplication,
        QComboBox,
        QCheckBox,
        QDoubleSpinBox,
        QFormLayout,
        QGridLayout,
        QGroupBox,
        QHBoxLayout,
        QLabel,
        QPushButton,
        QTableWidget,
        QTableWidgetItem,
        QVBoxLayout,
        QWidget,
    )
    QT_BACKEND = "PySide6"

ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if ROOT_DIR not in sys.path:
    sys.path.append(ROOT_DIR)

from algorithm.planar_3r_kinematics import (
    ArmLengths,
    DEFAULT_MOTOR_LIMITS_DEG,
    IKCandidate,
    JointLimits,
    forward_kinematics,
    inverse_kinematics,
    solve_all_inverse_kinematics,
    wrist_from_end_effector,
)


def rad2deg(value: float) -> float:
    return value * 180.0 / math.pi


def deg2rad(value: float) -> float:
    return value * math.pi / 180.0


class ArmCanvas(QWidget):
    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setMinimumSize(700, 500)
        self.lengths = ArmLengths(0.35, 0.28, 0.18)
        self.angles = (0.0, 0.0, 0.0)
        self.target = (self.lengths.l1 + self.lengths.l2 + self.lengths.l3, 0.0)
        self.scale_m_to_px = 420.0
        self._left_click_handler = None

    def set_state(
        self,
        lengths: ArmLengths,
        angles: tuple[float, float, float],
        target: tuple[float, float],
    ) -> None:
        self.lengths = lengths
        self.angles = angles
        self.target = target
        self.update()

    def _point(self, x_m: float, z_m: float) -> tuple[int, int]:
        cx = self.width() // 2
        cy = self.height() // 2 + 120
        x_px = int(cx + x_m * self.scale_m_to_px)
        y_px = int(cy - z_m * self.scale_m_to_px)
        return x_px, y_px

    def _world(self, x_px: float, y_px: float) -> tuple[float, float]:
        cx = self.width() // 2
        cy = self.height() // 2 + 120
        x_m = (x_px - cx) / self.scale_m_to_px
        y_m = (cy - y_px) / self.scale_m_to_px
        return x_m, y_m

    def set_left_click_handler(self, handler) -> None:
        self._left_click_handler = handler

    def mousePressEvent(self, event) -> None:
        if event.button() != Qt.LeftButton:
            return super().mousePressEvent(event)
        if hasattr(event, "position"):
            px = event.position().x()
            py = event.position().y()
        else:
            px = event.x()
            py = event.y()
        x, y = self._world(px, py)
        if self._left_click_handler is not None:
            self._left_click_handler(x, y)
        super().mousePressEvent(event)

    def paintEvent(self, event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, True)
        painter.fillRect(self.rect(), QColor(22, 25, 31))

        origin = self._point(0.0, 0.0)
        axis_pen = QPen(QColor(95, 114, 143), 1, Qt.DashLine)
        painter.setPen(axis_pen)
        painter.drawLine(0, origin[1], self.width(), origin[1])
        painter.drawLine(origin[0], 0, origin[0], self.height())

        t1, t2, t3 = self.angles
        l1, l2, l3 = self.lengths.l1, self.lengths.l2, self.lengths.l3
        x1 = l1 * math.cos(t1)
        z1 = l1 * math.sin(t1)
        x2 = x1 + l2 * math.cos(t1 + t2)
        z2 = z1 + l2 * math.sin(t1 + t2)
        x3 = x2 + l3 * math.cos(t1 + t2 + t3)
        z3 = z2 + l3 * math.sin(t1 + t2 + t3)

        p0 = self._point(0.0, 0.0)
        p1 = self._point(x1, z1)
        p2 = self._point(x2, z2)
        p3 = self._point(x3, z3)
        tx, tz = self.target
        pt = self._point(tx, tz)

        painter.setPen(QPen(QColor(83, 180, 255), 6))
        painter.drawLine(*p0, *p1)
        painter.setPen(QPen(QColor(116, 214, 116), 6))
        painter.drawLine(*p1, *p2)
        painter.setPen(QPen(QColor(255, 192, 91), 6))
        painter.drawLine(*p2, *p3)

        painter.setPen(QPen(QColor(245, 245, 245), 2))
        for px, py in (p0, p1, p2, p3):
            painter.setBrush(QColor(245, 245, 245))
            painter.drawEllipse(px - 4, py - 4, 8, 8)

        painter.setPen(QPen(QColor(255, 78, 78), 2))
        painter.setBrush(QColor(255, 78, 78))
        painter.drawEllipse(pt[0] - 5, pt[1] - 5, 10, 10)


class IKSimulatorWindow(QWidget):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle(f"平面3R 逆运动学仿真 ({QT_BACKEND})")
        self.resize(1200, 750)
        self.candidates: list[IKCandidate] = []
        self.current_solution: IKCandidate | None = None
        self.anim_timer = QTimer(self)
        self.anim_timer.timeout.connect(self._on_animation_tick)
        self.anim_path: list[tuple[float, float, float]] = []
        self.auto_running = False
        self.auto_waypoints: list[tuple[float, float]] = []
        self.auto_waypoint_index = 0
        self.auto_success_count = 0
        self.auto_fail_count = 0
        self._build_ui()
        self.canvas.set_left_click_handler(self.on_canvas_left_click)
        self.solve_ik()

    def _spin(self, minimum: float, maximum: float, value: float, step: float = 0.01, decimals: int = 4) -> QDoubleSpinBox:
        widget = QDoubleSpinBox()
        widget.setRange(minimum, maximum)
        widget.setDecimals(decimals)
        widget.setSingleStep(step)
        widget.setValue(value)
        return widget

    def _build_ui(self) -> None:
        main = QHBoxLayout(self)
        left = QVBoxLayout()
        right = QVBoxLayout()
        main.addLayout(left, 5)
        main.addLayout(right, 4)

        self.canvas = ArmCanvas()
        left.addWidget(self.canvas)

        self.status_label = QLabel("")
        self.status_label.setStyleSheet("font-size: 14px; color: #F5F5F5; padding: 6px;")
        left.addWidget(self.status_label)

        model_group = QGroupBox("机械臂参数")
        model_form = QFormLayout(model_group)
        self.l1 = self._spin(0.01, 5.0, 0.35)
        self.l2 = self._spin(0.01, 5.0, 0.28)
        self.l3 = self._spin(0.01, 5.0, 0.18)
        model_form.addRow("L1 (m)", self.l1)
        model_form.addRow("L2 (m)", self.l2)
        model_form.addRow("L3 (m)", self.l3)
        right.addWidget(model_group)

        target_group = QGroupBox("逆运动学目标 (X-Y)")
        target_form = QFormLayout(target_group)
        self.x_input = self._spin(-2.0, 2.0, 0.50)
        self.y_input = self._spin(-2.0, 2.0, 0.10)
        self.phi_deg = self._spin(-180.0, 180.0, 0.0, step=1.0, decimals=2)
        target_form.addRow("X (m)", self.x_input)
        target_form.addRow("Y (m)", self.y_input)
        target_form.addRow("Phi (deg, 0=竖直, 对应θ1=90 θ2=0 θ3=0)", self.phi_deg)
        right.addWidget(target_group)

        limits_group = QGroupBox("电机角度约束 (deg)")
        limits_grid = QGridLayout(limits_group)
        self.t1_min = self._spin(-360.0, 360.0, DEFAULT_MOTOR_LIMITS_DEG.l1[0], step=1.0, decimals=1)
        self.t1_max = self._spin(-360.0, 360.0, DEFAULT_MOTOR_LIMITS_DEG.l1[1], step=1.0, decimals=1)
        self.t2_min = self._spin(-360.0, 360.0, DEFAULT_MOTOR_LIMITS_DEG.l2[0], step=1.0, decimals=1)
        self.t2_max = self._spin(-360.0, 360.0, DEFAULT_MOTOR_LIMITS_DEG.l2[1], step=1.0, decimals=1)
        self.t3_min = self._spin(-360.0, 360.0, DEFAULT_MOTOR_LIMITS_DEG.l3[0], step=1.0, decimals=1)
        self.t3_max = self._spin(-360.0, 360.0, DEFAULT_MOTOR_LIMITS_DEG.l3[1], step=1.0, decimals=1)
        limits_grid.addWidget(QLabel("θ1(L1) min, 90=竖直"), 0, 0)
        limits_grid.addWidget(self.t1_min, 0, 1)
        limits_grid.addWidget(QLabel("θ1(L1) max, 90=竖直"), 0, 2)
        limits_grid.addWidget(self.t1_max, 0, 3)
        limits_grid.addWidget(QLabel("θ2(L2) min"), 1, 0)
        limits_grid.addWidget(self.t2_min, 1, 1)
        limits_grid.addWidget(QLabel("θ2(L2) max"), 1, 2)
        limits_grid.addWidget(self.t2_max, 1, 3)
        limits_grid.addWidget(QLabel("θ3(L3) min"), 2, 0)
        limits_grid.addWidget(self.t3_min, 2, 1)
        limits_grid.addWidget(QLabel("θ3(L3) max"), 2, 2)
        limits_grid.addWidget(self.t3_max, 2, 3)
        right.addWidget(limits_group)

        workspace_group = QGroupBox("工作空间约束")
        workspace_form = QFormLayout(workspace_group)
        self.enforce_upper_half = QCheckBox("连杆与末端保持在 Y 轴上方")
        self.enforce_upper_half.setChecked(True)
        self.min_y_input = self._spin(-2.0, 2.0, 0.0, step=0.01, decimals=3)
        workspace_form.addRow(self.enforce_upper_half)
        workspace_form.addRow("Y 下限 (m)", self.min_y_input)
        right.addWidget(workspace_group)

        motor_motion_group = QGroupBox("电机运动约束")
        motor_motion_form = QFormLayout(motor_motion_group)
        self.max_motor_step_deg = self._spin(1.0, 180.0, 115.0, step=1.0, decimals=1)
        motor_motion_form.addRow("单步最大电机角变化 (deg)", self.max_motor_step_deg)
        right.addWidget(motor_motion_group)

        current_group = QGroupBox("当前电机角度 (deg)")
        current_form = QFormLayout(current_group)
        self.cur_t1 = self._spin(-360.0, 360.0, 0.0, step=1.0, decimals=1)
        self.cur_t2 = self._spin(-360.0, 360.0, 0.0, step=1.0, decimals=1)
        self.cur_t3 = self._spin(-360.0, 360.0, 0.0, step=1.0, decimals=1)
        current_form.addRow("θ1 (L1, 90=竖直)", self.cur_t1)
        current_form.addRow("θ2 (L2, 相对L1)", self.cur_t2)
        current_form.addRow("θ3 (L3, 相对L2)", self.cur_t3)
        right.addWidget(current_group)

        actual_joint_group = QGroupBox("关节实际角度 (deg)")
        actual_joint_form = QFormLayout(actual_joint_group)
        self.actual_j1 = QLabel("0.0")
        self.actual_j2 = QLabel("0.0")
        self.actual_j3 = QLabel("0.0")
        actual_joint_form.addRow("J1 绝对角", self.actual_j1)
        actual_joint_form.addRow("J2 绝对角", self.actual_j2)
        actual_joint_form.addRow("J3 绝对角", self.actual_j3)
        right.addWidget(actual_joint_group)

        pref_group = QGroupBox("多解决策")
        pref_layout = QHBoxLayout(pref_group)
        self.preference = QComboBox()
        self.preference.addItems(["elbow_up"])
        pref_layout.addWidget(QLabel("策略"))
        pref_layout.addWidget(self.preference)
        right.addWidget(pref_group)

        buttons = QHBoxLayout()
        self.btn_solve = QPushButton("求逆解")
        self.btn_solve.clicked.connect(self.solve_ik)
        self.btn_fk = QPushButton("正解校验")
        self.btn_fk.clicked.connect(self.solve_fk)
        self.btn_apply_real = QPushButton("写入当前真实数据")
        self.btn_apply_real.clicked.connect(self.apply_current_real_data)
        self.btn_auto_check = QPushButton("自动巡检轨迹")
        self.btn_auto_check.clicked.connect(self.toggle_auto_check)
        self.solution_selector = QComboBox()
        self.solution_selector.currentIndexChanged.connect(self.select_candidate)
        buttons.addWidget(self.btn_solve)
        buttons.addWidget(self.btn_fk)
        buttons.addWidget(self.btn_apply_real)
        buttons.addWidget(self.btn_auto_check)
        buttons.addWidget(QLabel("候选解"))
        buttons.addWidget(self.solution_selector, 1)
        right.addLayout(buttons)

        self.table = QTableWidget(0, 7)
        self.table.setHorizontalHeaderLabels(["branch", "θ1(L1,deg)", "θ2(L2,deg)", "θ3(L3,deg)", "residual", "limit", "reason"])
        right.addWidget(self.table, 1)

        for widget in (
            self.l1,
            self.l2,
            self.l3,
            self.x_input,
            self.y_input,
            self.phi_deg,
            self.min_y_input,
            self.t1_min,
            self.t1_max,
            self.t2_min,
            self.t2_max,
            self.t3_min,
            self.t3_max,
            self.cur_t1,
            self.cur_t2,
            self.cur_t3,
            self.max_motor_step_deg,
        ):
            widget.valueChanged.connect(self.solve_ik)
        self.l1.valueChanged.connect(self._on_geometry_changed)
        self.l2.valueChanged.connect(self._on_geometry_changed)
        self.l3.valueChanged.connect(self._on_geometry_changed)
        self.preference.currentTextChanged.connect(self.solve_ik)
        self.enforce_upper_half.stateChanged.connect(self.solve_ik)

        self.setStyleSheet(
            """
            QWidget { background: #1E222A; color: #ECECEC; font-size: 13px; }
            QGroupBox { border: 1px solid #3D4658; margin-top: 10px; padding: 10px; }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; }
            QPushButton { background: #3A7BFA; border: 0; border-radius: 4px; padding: 6px 12px; }
            QPushButton:hover { background: #4D8BFF; }
            QTableWidget { gridline-color: #3D4658; }
            """
        )

    def _read_lengths(self) -> ArmLengths:
        return ArmLengths(self.l1.value(), self.l2.value(), self.l3.value())

    def _read_limits(self) -> JointLimits:
        return JointLimits(
            theta1=(deg2rad(self.t1_min.value()), deg2rad(self.t1_max.value())),
            theta2=(deg2rad(self.t2_min.value()), deg2rad(self.t2_max.value())),
            theta3=(deg2rad(self.t3_min.value()), deg2rad(self.t3_max.value())),
        )

    def _read_current(self) -> tuple[float, float, float]:
        return deg2rad(self.cur_t1.value()), deg2rad(self.cur_t2.value()), deg2rad(self.cur_t3.value())

    def _read_motor_step_limit(self) -> float:
        return deg2rad(self.max_motor_step_deg.value())

    def _read_min_y(self) -> float | None:
        if not self.enforce_upper_half.isChecked():
            return None
        return self.min_y_input.value()

    def _set_table(self, candidates: list[IKCandidate]) -> None:
        self.table.setRowCount(len(candidates))
        for row, c in enumerate(candidates):
            values = [
                c.branch,
                f"{rad2deg(c.theta1):.3f}",
                f"{rad2deg(c.theta2):.3f}",
                f"{rad2deg(c.theta3):.3f}",
                f"{c.residual:.3e}",
                "OK" if c.within_limits else "VIOLATE",
                c.reason,
            ]
            for col, text in enumerate(values):
                item = QTableWidgetItem(text)
                if not c.reachable or not c.within_limits:
                    item.setForeground(QColor(255, 92, 92))
                self.table.setItem(row, col, item)

    def _set_status(self, text: str, ok: bool) -> None:
        color = "#73E673" if ok else "#FF6B6B"
        self.status_label.setText(f"<span style='color:{color};'>{text}</span>")

    def _pick_preview_candidate(self, candidates: list[IKCandidate]) -> IKCandidate | None:
        reachable = [c for c in candidates if c.reachable]
        if not reachable:
            return None
        return min(reachable, key=lambda c: c.residual)

    def _current_within_limits(self, current: tuple[float, float, float], limits: JointLimits) -> bool:
        return (
            limits.theta1[0] <= current[0] <= limits.theta1[1]
            and limits.theta2[0] <= current[1] <= limits.theta2[1]
            and limits.theta3[0] <= current[2] <= limits.theta3[1]
        )

    def _pick_valid_candidate_by_current(
        self, candidates: list[IKCandidate], current: tuple[float, float, float]
    ) -> IKCandidate | None:
        valid = [c for c in candidates if c.reachable and c.within_limits]
        if not valid:
            return None
        return min(
            valid,
            key=lambda c: (
                abs(math.atan2(math.sin(c.theta1 - current[0]), math.cos(c.theta1 - current[0])))
                + abs(math.atan2(math.sin(c.theta2 - current[1]), math.cos(c.theta2 - current[1])))
                + abs(math.atan2(math.sin(c.theta3 - current[2]), math.cos(c.theta3 - current[2])))
            ),
        )

    def _update_joint_actual_display(self, t1: float, t2: float, t3: float) -> None:
        j1 = rad2deg(t1)
        j2 = rad2deg(t1 + t2)
        j3 = rad2deg(t1 + t2 + t3)
        self.actual_j1.setText(f"{j1:.2f}")
        self.actual_j2.setText(f"{j2:.2f}")
        self.actual_j3.setText(f"{j3:.2f}")

    def _apply_angles_to_ui(self, t1: float, t2: float, t3: float) -> None:
        self.cur_t1.blockSignals(True)
        self.cur_t2.blockSignals(True)
        self.cur_t3.blockSignals(True)
        self.cur_t1.setValue(rad2deg(t1))
        self.cur_t2.setValue(rad2deg(t2))
        self.cur_t3.setValue(rad2deg(t3))
        self.cur_t1.blockSignals(False)
        self.cur_t2.blockSignals(False)
        self.cur_t3.blockSignals(False)
        self._update_joint_actual_display(t1, t2, t3)

    def _start_animation_path(self, path: list[tuple[float, float, float]]) -> None:
        if not path:
            return
        if self.anim_timer.isActive():
            self.anim_timer.stop()
        self.anim_path = path
        self.anim_timer.start(16)

    def _build_auto_waypoints(self) -> list[tuple[float, float]]:
        lengths = self._read_lengths()
        min_y = self._read_min_y()
        max_motor_step = self._read_motor_step_limit()
        y_floor = min_y if min_y is not None else -2.0
        reach = lengths.l1 + lengths.l2 + lengths.l3
        wrist_reach = lengths.l1 + lengths.l2
        safe_r = max(0.06, wrist_reach * 0.68)
        near_r = max(0.04, wrist_reach * 0.42)
        edge_r = max(0.05, wrist_reach * 0.88)
        center_y = max(y_floor + 0.06, min(reach * 0.55, y_floor + reach * 0.78))
        loop = [
            (safe_r, center_y),
            (near_r, center_y + safe_r * 0.28),
            (-near_r, center_y + safe_r * 0.32),
            (-safe_r, center_y),
            (-near_r, center_y - safe_r * 0.18),
            (near_r, center_y - safe_r * 0.14),
            (safe_r, center_y),
        ]
        cross_x = max(0.05, wrist_reach * 0.72)
        cross_y = max(y_floor + 0.08, center_y + safe_r * 0.1)
        cross = [
            (cross_x, cross_y),
            (-cross_x, cross_y + safe_r * 0.05),
            (cross_x, cross_y),
        ]
        edge_y = max(y_floor + 0.08, min(center_y + safe_r * 0.1, edge_r + lengths.l3 * 0.2))
        edge = [
            (edge_r, edge_y),
            (edge_r * 0.84, edge_y + safe_r * 0.04),
            (edge_r, edge_y),
        ]
        return loop + cross + edge

    def _set_target_xy(self, x: float, y: float) -> None:
        self.x_input.blockSignals(True)
        self.y_input.blockSignals(True)
        self.x_input.setValue(x)
        self.y_input.setValue(y)
        self.x_input.blockSignals(False)
        self.y_input.blockSignals(False)

    def _stop_auto_check(self, reason: str = "") -> None:
        self.auto_running = False
        self.btn_auto_check.setText("自动巡检轨迹")
        if reason:
            self._set_status(reason, False)

    def _advance_auto_waypoint(self) -> None:
        if not self.auto_running:
            return
        while self.auto_waypoint_index < len(self.auto_waypoints):
            x, y = self.auto_waypoints[self.auto_waypoint_index]
            self.auto_waypoint_index += 1
            self._set_target_xy(x, y)
            path = self._plan_path_to_target(x, y)
            if path is None:
                self.auto_fail_count += 1
                continue
            self.auto_success_count += 1
            self._start_animation_path(path)
            return
        summary_ok = self.auto_fail_count == 0
        summary = (
            f"自动巡检完成: 总点位={len(self.auto_waypoints)}, 成功={self.auto_success_count}, 失败={self.auto_fail_count}"
        )
        self.auto_running = False
        self.btn_auto_check.setText("自动巡检轨迹")
        self._set_status(summary, summary_ok)

    def toggle_auto_check(self) -> None:
        if self.auto_running:
            self.auto_running = False
            self.btn_auto_check.setText("自动巡检轨迹")
            return
        if self.anim_timer.isActive():
            self.anim_timer.stop()
            self.anim_path = []
        self.auto_waypoints = self._build_auto_waypoints()
        self.auto_waypoint_index = 0
        self.auto_success_count = 0
        self.auto_fail_count = 0
        self.auto_running = True
        self.btn_auto_check.setText("停止巡检")
        self._advance_auto_waypoint()

    def _on_geometry_changed(self) -> None:
        if not self.auto_running:
            return
        if self.anim_timer.isActive():
            self.anim_timer.stop()
            self.anim_path = []
        self.auto_waypoints = self._build_auto_waypoints()
        self.auto_waypoint_index = 0
        self.auto_success_count = 0
        self.auto_fail_count = 0
        self._advance_auto_waypoint()

    def _plan_path_to_target(self, x_target: float, y_target: float) -> list[tuple[float, float, float]] | None:
        lengths = self._read_lengths()
        limits = self._read_limits()
        min_y = self._read_min_y()
        max_motor_step = self._read_motor_step_limit()
        current = self._read_current()
        start_pose = forward_kinematics(current[0], current[1], current[2], lengths)
        phi = deg2rad(self.phi_deg.value())
        distance = math.hypot(x_target - start_pose.xe, y_target - start_pose.ze)
        steps = max(25, int(distance * 180))
        path: list[tuple[float, float, float]] = []
        prev = current
        for i in range(1, steps + 1):
            alpha = i / steps
            x = start_pose.xe + (x_target - start_pose.xe) * alpha
            y = start_pose.ze + (y_target - start_pose.ze) * alpha
            solved = inverse_kinematics(
                xe=x,
                ze=y,
                phi=phi,
                lengths=lengths,
                limits=limits,
                min_y=min_y,
                current_angles=prev,
                preference=self.preference.currentText(),
                max_joint_step=max_motor_step,
            )
            if solved is None:
                return None
            next_angles = (solved.theta1, solved.theta2, solved.theta3)
            path.append(next_angles)
            prev = next_angles
        return path

    def _on_animation_tick(self) -> None:
        if not self.anim_path:
            self.anim_timer.stop()
            self.solve_ik()
            if self.auto_running:
                self._advance_auto_waypoint()
            return
        t1, t2, t3 = self.anim_path.pop(0)
        self._apply_angles_to_ui(t1, t2, t3)
        lengths = self._read_lengths()
        self.canvas.set_state(lengths, (t1, t2, t3), (self.x_input.value(), self.y_input.value()))
        if not self.anim_path:
            self.anim_timer.stop()
            self.solve_ik()
            if self.auto_running:
                self._advance_auto_waypoint()

    def on_canvas_left_click(self, x: float, y: float) -> None:
        if self.auto_running:
            self.auto_running = False
            self.btn_auto_check.setText("自动巡检轨迹")
        if self.anim_timer.isActive():
            self.anim_timer.stop()
            self.anim_path = []
        self._set_target_xy(x, y)
        path = self._plan_path_to_target(x, y)
        if path is None:
            self.solve_ik()
            self._set_status("路径规划失败：目标过程中会触发约束或不可达。", False)
            return
        self._start_animation_path(path)

    def solve_fk(self) -> None:
        lengths = self._read_lengths()
        theta1, theta2, theta3 = self._read_current()
        pose = forward_kinematics(theta1, theta2, theta3, lengths)
        self.x_input.blockSignals(True)
        self.y_input.blockSignals(True)
        self.phi_deg.blockSignals(True)
        self.x_input.setValue(pose.xe)
        self.y_input.setValue(pose.ze)
        self.phi_deg.setValue(rad2deg(pose.phi))
        self.x_input.blockSignals(False)
        self.y_input.blockSignals(False)
        self.phi_deg.blockSignals(False)
        self.canvas.set_state(lengths, (theta1, theta2, theta3), (pose.xe, pose.ze))
        self._set_status("正运动学计算完成，已回填目标位姿 (X,Y,Phi，0°=竖直)。", True)

    def apply_current_real_data(self) -> None:
        lengths = self._read_lengths()
        theta1, theta2, theta3 = self._read_current()
        pose = forward_kinematics(theta1, theta2, theta3, lengths)
        self.x_input.blockSignals(True)
        self.y_input.blockSignals(True)
        self.phi_deg.blockSignals(True)
        self.x_input.setValue(pose.xe)
        self.y_input.setValue(pose.ze)
        self.phi_deg.setValue(rad2deg(pose.phi))
        self.x_input.blockSignals(False)
        self.y_input.blockSignals(False)
        self.phi_deg.blockSignals(False)
        self._update_joint_actual_display(theta1, theta2, theta3)
        self.canvas.set_state(lengths, (theta1, theta2, theta3), (pose.xe, pose.ze))
        self._set_status("已写入当前真实电机角度并同步位姿。", True)

    def solve_ik(self) -> None:
        lengths = self._read_lengths()
        limits = self._read_limits()
        x = self.x_input.value()
        y = self.y_input.value()
        phi = deg2rad(self.phi_deg.value())
        current = self._read_current()
        min_y = self._read_min_y()
        max_motor_step = self._read_motor_step_limit()

        candidates = solve_all_inverse_kinematics(
            x,
            y,
            phi,
            lengths,
            limits=limits,
            min_y=min_y,
            current_angles=current,
        )
        self.candidates = candidates
        self._set_table(candidates)
        self.solution_selector.blockSignals(True)
        self.solution_selector.clear()
        for idx, c in enumerate(candidates):
            state = "OK" if c.reachable and c.within_limits else "X"
            self.solution_selector.addItem(f"{idx}: {c.branch} [{state}]")
        self.solution_selector.blockSignals(False)

        selected = inverse_kinematics(
            xe=x,
            ze=y,
            phi=phi,
            lengths=lengths,
            limits=limits,
            min_y=min_y,
            current_angles=current,
            preference=self.preference.currentText(),
            max_joint_step=max_motor_step,
        )
        current_out_of_limits = not self._current_within_limits(current, limits)
        recovered_from_out_of_limits = False
        if selected is None and current_out_of_limits:
            selected = self._pick_valid_candidate_by_current(candidates, current)
            if selected is not None:
                recovered_from_out_of_limits = True

        if selected is None:
            xw, yw = wrist_from_end_effector(x, y, phi, lengths)
            preview = self._pick_preview_candidate(candidates)
            has_limit_valid = any(c.reachable and c.within_limits for c in candidates)
            if preview is not None:
                self.canvas.set_state(lengths, (preview.theta1, preview.theta2, preview.theta3), (x, y))
                self._apply_angles_to_ui(preview.theta1, preview.theta2, preview.theta3)
                if preview.within_limits:
                    problem = "受电机运动约束(单步角变化/连续性)限制，当前无法运动到该点"
                else:
                    detail = preview.reason if preview.reason else "电机约束或工作空间约束不满足"
                    problem = f"{detail}，当前无法运动到该点"
                if has_limit_valid and not preview.within_limits:
                    problem = "受电机运动约束(单步角变化/连续性)限制，当前无法运动到该点"
                self._set_status(f"逆解仅预览姿态: {problem} | wrist(X,Y)=({xw:.4f}, {yw:.4f})", False)
            else:
                problem = candidates[0].reason if candidates else "无可行解"
                self._set_status(f"逆解失败: {problem} | wrist(X,Y)=({xw:.4f}, {yw:.4f})", False)
                self.canvas.set_state(lengths, current, (x, y))
                self._update_joint_actual_display(current[0], current[1], current[2])
            self.current_solution = None
            return

        self.current_solution = selected
        self._apply_angles_to_ui(selected.theta1, selected.theta2, selected.theta3)
        self.canvas.set_state(lengths, (selected.theta1, selected.theta2, selected.theta3), (x, y))
        if recovered_from_out_of_limits:
            self._set_status(
                f"逆解成功(脱困): 当前电机角超出约束，已按解析解切换回可行姿态 | branch={selected.branch}, residual={selected.residual:.3e}",
                True,
            )
        else:
            self._set_status(
                f"逆解成功: {selected.branch}, residual={selected.residual:.3e}, limit={'OK' if selected.within_limits else 'VIOLATE'}",
                True,
            )
        for idx, c in enumerate(candidates):
            if c.branch == selected.branch and abs(c.theta1 - selected.theta1) < 1e-10 and abs(c.theta2 - selected.theta2) < 1e-10:
                self.solution_selector.setCurrentIndex(idx)
                break

    def select_candidate(self, index: int) -> None:
        if index < 0 or index >= len(self.candidates):
            return
        c = self.candidates[index]
        if not c.reachable:
            return
        if not c.within_limits:
            lengths = self._read_lengths()
            self.canvas.set_state(lengths, (c.theta1, c.theta2, c.theta3), (self.x_input.value(), self.y_input.value()))
            self._apply_angles_to_ui(c.theta1, c.theta2, c.theta3)
            reason = c.reason if c.reason else "电机约束或工作空间约束不满足"
            self._set_status(f"该候选解仅预览，无法运动到该点: {reason}", False)
            return
        lengths = self._read_lengths()
        self.cur_t1.blockSignals(True)
        self.cur_t2.blockSignals(True)
        self.cur_t3.blockSignals(True)
        self.cur_t1.setValue(rad2deg(c.theta1))
        self.cur_t2.setValue(rad2deg(c.theta2))
        self.cur_t3.setValue(rad2deg(c.theta3))
        self.cur_t1.blockSignals(False)
        self.cur_t2.blockSignals(False)
        self.cur_t3.blockSignals(False)
        self._update_joint_actual_display(c.theta1, c.theta2, c.theta3)
        self.canvas.set_state(lengths, (c.theta1, c.theta2, c.theta3), (self.x_input.value(), self.y_input.value()))
        self._set_status(
            f"已切换候选解: {c.branch}, residual={c.residual:.3e}, limit={'OK' if c.within_limits else 'VIOLATE'}",
            c.within_limits,
        )


def main() -> None:
    app = QApplication(sys.argv)
    window = IKSimulatorWindow()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
