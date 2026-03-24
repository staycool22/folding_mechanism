import time
from pathlib import Path
import sys

_package_root = Path(__file__).resolve().parent.parent
_can_box_dir = _package_root / "can-box"
if str(_can_box_dir) not in sys.path:
    sys.path.insert(0, str(_can_box_dir))

from tzcan.devices.base import CANMessageTransmitter
import tzcan.devices.tzethcan
from protocol import FoldMotorProtocol


class CanFeedbackClient:
    def __init__(self, tx) -> None:
        self.tx = tx

    @staticmethod
    def open_device():
        tx_class, m_dev, ch0, _ = CANMessageTransmitter.open(
            device="TZETHCAN",
            baud_rate=1000000,
            dbit_baud_rate=4000000,
            channels=[2],
            fd=True,
        )
        return tx_class, m_dev, tx_class(ch0)

    def read_current_positions_via_sync(
        self, dev_ids: list[int], sign_by_dev: dict[int, float], timeout_sec: float = 1.5
    ) -> dict[int, float]:
        request_id, request_data = FoldMotorProtocol.encode_sync_frame()
        self.tx._send_can_data(
            send_id=request_id,
            data_list=request_data,
            is_ext_frame=False,
            canfd_mode=True,
            brs=1,
        )
        start_time = time.time()
        out: dict[int, float] = {}
        wait_set = set(dev_ids)
        while time.time() - start_time < timeout_sec and wait_set:
            msg_tuple = self.tx._receive_can_data(timeout=0.05, return_msg=True)
            if not msg_tuple:
                continue
            can_msg = msg_tuple[-1]
            dev_id = can_msg.arbitration_id & 0xFF
            if (can_msg.arbitration_id & 0xF00) != 0x300 or dev_id not in wait_set:
                continue
            parsed = FoldMotorProtocol.decode_feedback(can_msg.arbitration_id, list(can_msg.data))
            out[dev_id] = parsed["position_deg"] * sign_by_dev.get(dev_id, 1.0)
            wait_set.remove(dev_id)
        return out

    def wait_targets(
        self, can_id: int, data: list[int], targets: dict[int, float], timeout_sec: float, sign_by_dev: dict[int, float]
    ) -> str:
        start_time = time.time()
        last_send_time = 0.0
        reached = {k: False for k in targets}
        lines: list[str] = []
        while time.time() - start_time < timeout_sec:
            if time.time() - last_send_time >= 0.01:
                self.tx._send_can_data(
                    send_id=can_id,
                    data_list=data,
                    is_ext_frame=False,
                    canfd_mode=True,
                    brs=1,
                )
                last_send_time = time.time()
            msg_tuple = self.tx._receive_can_data(timeout=0.01, return_msg=True)
            if not msg_tuple:
                continue
            can_msg = msg_tuple[-1]
            for dev_id, target_pos in targets.items():
                if can_msg.arbitration_id != (0x300 | dev_id):
                    continue
                parsed = FoldMotorProtocol.decode_feedback(can_msg.arbitration_id, list(can_msg.data))
                current = parsed["position_deg"] * sign_by_dev.get(dev_id, 1.0)
                err = abs(current - target_pos)
                lines.append(f"电机{dev_id}: 当前{current:.2f} 目标{target_pos:.2f} 误差{err:.2f}")
                if err < 1.0 and not reached[dev_id]:
                    reached[dev_id] = True
                if all(reached.values()):
                    lines.append("全部到位")
                    return "\n".join(lines)
        pending = [d for d, ok in reached.items() if not ok]
        lines.append(f"超时未到位: {pending}")
        return "\n".join(lines)
