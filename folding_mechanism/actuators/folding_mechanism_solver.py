import math
from typing import Any

from folding_mechanism.algorithm.planar_3r_kinematics import (
    ArmLengths,
    DEFAULT_MOTOR_LIMITS_DEG,
    MotorAngleLimitsDeg,
    inverse_kinematics,
    motor_angles_within_limits_deg,
    motor_limits_deg_to_joint_limits,
    solve_all_inverse_kinematics,
)


class FoldingMechanismSolver:
    def __init__(self, config: dict[str, Any] | None = None) -> None:
        self.config: dict[str, Any] = {
            "l1_id": 5,
            "l2_id": 1,
            "l3_id": 2,
            "invert_l1": False,
            "invert_l2": False,
            "invert_l3": True,
            "l1_len_m": 0.3,
            "l2_len_m": 0.4,
            "l3_len_m": 0.1,
            "l1_min_deg": DEFAULT_MOTOR_LIMITS_DEG.l1[0],
            "l1_max_deg": DEFAULT_MOTOR_LIMITS_DEG.l1[1],
            "l2_min_deg": DEFAULT_MOTOR_LIMITS_DEG.l2[0],
            "l2_max_deg": DEFAULT_MOTOR_LIMITS_DEG.l2[1],
            "l3_min_deg": DEFAULT_MOTOR_LIMITS_DEG.l3[0],
            "l3_max_deg": DEFAULT_MOTOR_LIMITS_DEG.l3[1],
            "enable": True,
            "brake_release": True,
            "profile_acc_rpms": 1000.0,
            "ff_speed_rpm": 10.0,
            "timeout_sec": 20.0,
            "max_step_deg": 115.0,
            "auto_read_current": True,
            "ignore_continuity": True,
            "singular_home_fallback": True,
            "manual_cur_l1_deg": 90.0,
            "manual_cur_l2_deg": 0.0,
            "manual_cur_l3_deg": 0.0,
        }
        if config:
            self.config.update(config)

    def sign_map(self) -> dict[int, float]:
        return {
            int(self.config["l1_id"]): -1.0 if self.config["invert_l1"] else 1.0,
            int(self.config["l2_id"]): -1.0 if self.config["invert_l2"] else 1.0,
            int(self.config["l3_id"]): -1.0 if self.config["invert_l3"] else 1.0,
        }

    def motor_limits_deg(self) -> MotorAngleLimitsDeg:
        l1_min = float(self.config["l1_min_deg"])
        l1_max = float(self.config["l1_max_deg"])
        l2_min = float(self.config["l2_min_deg"])
        l2_max = float(self.config["l2_max_deg"])
        l3_min = float(self.config["l3_min_deg"])
        l3_max = float(self.config["l3_max_deg"])
        return MotorAngleLimitsDeg(
            l1=(min(l1_min, l1_max), max(l1_min, l1_max)),
            l2=(min(l2_min, l2_max), max(l2_min, l2_max)),
            l3=(min(l3_min, l3_max), max(l3_min, l3_max)),
        )

    def solve(
        self, x: float, y: float, deg: float, current_deg: tuple[float, float, float] | None = None
    ) -> dict[str, Any]:
        cfg = self.config
        sign_by_dev = self.sign_map()
        l1_id, l2_id, l3_id = int(cfg["l1_id"]), int(cfg["l2_id"]), int(cfg["l3_id"])
        if current_deg is None:
            cur_l1 = float(cfg["manual_cur_l1_deg"])
            cur_l2 = float(cfg["manual_cur_l2_deg"])
            cur_l3 = float(cfg["manual_cur_l3_deg"])
        else:
            cur_l1, cur_l2, cur_l3 = current_deg
        lengths = ArmLengths(float(cfg["l1_len_m"]), float(cfg["l2_len_m"]), float(cfg["l3_len_m"]))
        motor_limits_deg = self.motor_limits_deg()
        limits = motor_limits_deg_to_joint_limits(motor_limits_deg)
        current = (math.radians(cur_l1), math.radians(cur_l2), math.radians(cur_l3))
        use_continuity = not bool(cfg["ignore_continuity"])
        solved = inverse_kinematics(
            xe=float(x),
            ze=float(y),
            phi=math.radians(float(deg)),
            lengths=lengths,
            limits=limits,
            current_angles=current if use_continuity else None,
            max_joint_step=math.radians(float(cfg["max_step_deg"])),
        )
        cands = solve_all_inverse_kinematics(
            xe=float(x),
            ze=float(y),
            phi=math.radians(float(deg)),
            lengths=lengths,
            limits=limits,
            current_angles=current,
        )
        candidates = [
            {
                "branch": c.branch,
                "l1": round(math.degrees(c.theta1), 2),
                "l2": round(math.degrees(c.theta2), 2),
                "l3": round(math.degrees(c.theta3), 2),
                "within_limits": bool(c.within_limits),
                "reachable": bool(c.reachable),
                "reason": c.reason,
            }
            for c in cands
        ]
        fallback_angles_deg: tuple[float, float, float] | None = None
        if solved is None:
            for c in cands:
                c2_deg = math.degrees(c.theta2)
                c3_deg = math.degrees(c.theta3)
                if abs(abs(c2_deg) - 180.0) < 1e-2 and abs(abs(c3_deg) - 180.0) < 1e-2 and bool(cfg["singular_home_fallback"]):
                    home = (90.0, 0.0, 0.0)
                    if motor_angles_within_limits_deg(home[0], home[1], home[2], motor_limits_deg):
                        fallback_angles_deg = home
                    break
            if fallback_angles_deg is None:
                preview = None
                reachable = [c for c in cands if c.reachable]
                if reachable:
                    preview = min(reachable, key=lambda c: c.residual)
                message = "IK失败"
                solved_deg = None
                within = False
                if preview is not None:
                    solved_deg = (
                        math.degrees(preview.theta1),
                        math.degrees(preview.theta2),
                        math.degrees(preview.theta3),
                    )
                    within = bool(preview.within_limits)
                    if within:
                        message = "IK仅预览姿态: 当前无法运动到该点"
                    else:
                        detail = preview.reason if preview.reason else "电机约束或工作空间约束不满足"
                        message = f"IK仅预览姿态: {detail}，当前无法运动到该点"
                return {
                    "ok": False,
                    "can_move": False,
                    "message": message,
                    "current_deg": (cur_l1, cur_l2, cur_l3),
                    "solved_deg": solved_deg,
                    "within_limits": within,
                    "candidates": candidates,
                    "sign_by_dev": sign_by_dev,
                }
        if fallback_angles_deg is not None:
            l1_deg, l2_deg, l3_deg = fallback_angles_deg
            message = "触发奇异点回退，使用90/0/0"
        else:
            l1_deg, l2_deg, l3_deg = (
                math.degrees(solved.theta1),
                math.degrees(solved.theta2),
                math.degrees(solved.theta3),
            )
            message = "IK成功"
        within = motor_angles_within_limits_deg(l1_deg, l2_deg, l3_deg, motor_limits_deg)
        if not within:
            return {
                "ok": False,
                "can_move": False,
                "message": "IK仅预览姿态: 电机约束超限，当前无法运动到该点",
                "current_deg": (cur_l1, cur_l2, cur_l3),
                "solved_deg": (l1_deg, l2_deg, l3_deg),
                "within_limits": False,
                "candidates": candidates,
                "sign_by_dev": sign_by_dev,
            }
        return {
            "ok": True,
            "can_move": True,
            "message": message,
            "current_deg": (cur_l1, cur_l2, cur_l3),
            "solved_deg": (l1_deg, l2_deg, l3_deg),
            "within_limits": True,
            "candidates": candidates,
            "sign_by_dev": sign_by_dev,
            "dev_ids": (l1_id, l2_id, l3_id),
        }
