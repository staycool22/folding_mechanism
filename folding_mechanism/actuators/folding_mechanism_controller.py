from typing import Any

from .can_feedback_client import CanFeedbackClient
from .folding_mechanism_solver import FoldingMechanismSolver
from folding_mechanism.protocol import FoldMotorMode, FoldMotorProtocol


class Controller:
    def __init__(self, config: dict[str, Any] | None = None) -> None:
        self.config: dict[str, Any] = {}
        self.solver = FoldingMechanismSolver(config=config)
        self.config = self.solver.config

    def move(self, x: float, y: float, deg: float) -> dict[str, Any]:
        tx_class = m_dev = tx = None
        try:
            tx_class, m_dev, tx = CanFeedbackClient.open_device()
            feedback = CanFeedbackClient(tx)
            sign_by_dev = self.solver.sign_map()
            l1_id = int(self.config["l1_id"])
            l2_id = int(self.config["l2_id"])
            l3_id = int(self.config["l3_id"])
            current_deg = None
            if bool(self.config["auto_read_current"]):
                current_map = feedback.read_current_positions_via_sync(
                    [l1_id, l2_id, l3_id], sign_by_dev=sign_by_dev, timeout_sec=1.5
                )
                if l1_id in current_map and l2_id in current_map and l3_id in current_map:
                    current_deg = (current_map[l1_id], current_map[l2_id], current_map[l3_id])
            solved = self.solver.solve(x, y, deg, current_deg=current_deg)
            if not solved.get("can_move"):
                solved["can_result"] = "未下发: 无可用IK结果"
                return solved
            l1_deg, l2_deg, l3_deg = solved["solved_deg"]
            l1_id, l2_id, l3_id = solved["dev_ids"]
            sign_by_dev = solved["sign_by_dev"]
            cmds = [
                {
                    "dev_id": l1_id,
                    "mode": FoldMotorMode.PROFILE_POSITION,
                    "enable": bool(self.config["enable"]),
                    "brake_release": bool(self.config["brake_release"]),
                    "clear_error": False,
                    "target_p1": l1_deg * sign_by_dev.get(l1_id, 1.0),
                    "target_p2": float(self.config["profile_acc_rpms"]),
                    "ff_p": float(self.config["ff_speed_rpm"]),
                },
                {
                    "dev_id": l2_id,
                    "mode": FoldMotorMode.PROFILE_POSITION,
                    "enable": bool(self.config["enable"]),
                    "brake_release": bool(self.config["brake_release"]),
                    "clear_error": False,
                    "target_p1": l2_deg * sign_by_dev.get(l2_id, 1.0),
                    "target_p2": float(self.config["profile_acc_rpms"]),
                    "ff_p": float(self.config["ff_speed_rpm"]),
                },
                {
                    "dev_id": l3_id,
                    "mode": FoldMotorMode.PROFILE_POSITION,
                    "enable": bool(self.config["enable"]),
                    "brake_release": bool(self.config["brake_release"]),
                    "clear_error": False,
                    "target_p1": l3_deg * sign_by_dev.get(l3_id, 1.0),
                    "target_p2": float(self.config["profile_acc_rpms"]),
                    "ff_p": float(self.config["ff_speed_rpm"]),
                },
            ]
            can_id, data = FoldMotorProtocol.encode_multi_control(cmds)
            targets = {l1_id: l1_deg, l2_id: l2_deg, l3_id: l3_deg}
            solved["can_result"] = feedback.wait_targets(
                can_id, data, targets, float(self.config["timeout_sec"]), sign_by_dev
            )
            solved["message"] = "已下发并等待完成"
            return solved
        except Exception as exc:
            return {
                "ok": False,
                "can_move": False,
                "message": f"控制器运行失败: {exc}",
                "can_result": "",
                "candidates": [],
                "within_limits": False,
                "solved_deg": None,
                "current_deg": None,
            }
        finally:
            if tx_class and m_dev:
                tx_class.close_can_device(m_dev)

class controller(Controller):
    pass
