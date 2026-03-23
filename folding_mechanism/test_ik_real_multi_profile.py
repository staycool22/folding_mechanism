import math
import os
import sys
import time

current_dir = os.path.dirname(os.path.abspath(__file__))
can_box_dir = os.path.join(current_dir, "can-box")
if can_box_dir not in sys.path:
    sys.path.append(can_box_dir)

protocol_dir = os.path.join(current_dir, "protocol")
if protocol_dir not in sys.path:
    sys.path.append(protocol_dir)

from foldmotor_protocol import FoldMotorMode, FoldMotorProtocol
from algorithm.planar_3r_kinematics import (
    ArmLengths,
    DEFAULT_MOTOR_LIMITS_DEG,
    inverse_kinematics,
    motor_angles_within_limits_deg,
    motor_limits_deg_to_joint_limits,
    solve_all_inverse_kinematics,
)
from tzcan.devices.base import CANMessageTransmitter
import tzcan.devices.tzethcan


CONFIG = {
    "l1_id": 5,
    "l2_id": 1,
    "l3_id": 2,
    "invert_l1": False,
    "invert_l2": False,
    "invert_l3": True,
    "l1_len_m": 0.3,
    "l2_len_m": 0.4,
    "l3_len_m": 0.1,
    "target_x_m": 0.2,
    "target_y_m": 0.57,
    "target_phi_deg": 0.0,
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


def get_float(prompt: str, default: float) -> float:
    val = input(f"{prompt} [默认 {default}]: ").strip()
    if not val:
        return default
    try:
        return float(val)
    except Exception:
        print("输入无效，使用默认值。")
        return default


def print_result(can_id: int, data: list[int]) -> None:
    print("\n" + "-" * 40)
    print(f"[生成结果] CAN ID: 0x{can_id:03X}")
    print(f"[生成结果] Data (长度 {len(data)} 字节):")
    for i in range(8):
        chunk = data[i * 7 : (i + 1) * 7]
        print(f"  分包 {i+1}: {' '.join([f'{b:02X}' for b in chunk])}")
    print(f"  ID 分配: {' '.join([f'{b:02X}' for b in data[56:64]])}")
    print("-" * 40 + "\n")


def wait_targets(
    tx,
    can_id: int,
    data: list[int],
    targets: dict[int, float],
    timeout_sec: float,
    sign_by_dev: dict[int, float],
) -> None:
    start_time = time.time()
    last_send_time = 0.0
    reached = {k: False for k in targets}
    while time.time() - start_time < timeout_sec:
        if time.time() - last_send_time >= 0.01:
            tx._send_can_data(
                send_id=can_id,
                data_list=data,
                is_ext_frame=False,
                canfd_mode=True,
                brs=1,
            )
            last_send_time = time.time()
        msg_tuple = tx._receive_can_data(timeout=0.01, return_msg=True)
        if not msg_tuple:
            continue
        can_msg = msg_tuple[-1]
        for dev_id, target_pos in targets.items():
            if can_msg.arbitration_id != (0x300 | dev_id):
                continue
            parsed = FoldMotorProtocol.decode_feedback(can_msg.arbitration_id, list(can_msg.data))
            sign = sign_by_dev.get(dev_id, 1.0)
            current = parsed["position_deg"] * sign
            err = abs(current - target_pos)
            print(
                f"  -> 电机 {dev_id} 当前位置: {current:.2f}° / 目标: {target_pos:.2f}° | "
                f"误差: {err:.2f}° | 状态: {parsed['status']}"
            )
            if err < 1.0 and not reached[dev_id]:
                reached[dev_id] = True
                print(f"[CAN] ✅ 电机 {dev_id} 到位")
            if all(reached.values()):
                print("[CAN] ✅ 全部电机到位，停止发送")
                return
    pending = [d for d, ok in reached.items() if not ok]
    print(f"[CAN] ❌ 超时，未到位电机: {pending}")


def read_current_positions_via_sync(
    tx, dev_ids: list[int], sign_by_dev: dict[int, float], timeout_sec: float = 1.5
) -> dict[int, float]:
    request_id, request_data = FoldMotorProtocol.encode_sync_frame()
    tx._send_can_data(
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
        msg_tuple = tx._receive_can_data(timeout=0.05, return_msg=True)
        if not msg_tuple:
            continue
        can_msg = msg_tuple[-1]
        dev_id = can_msg.arbitration_id & 0xFF
        if (can_msg.arbitration_id & 0xF00) != 0x300 or dev_id not in wait_set:
            continue
        parsed = FoldMotorProtocol.decode_feedback(can_msg.arbitration_id, list(can_msg.data))
        sign = sign_by_dev.get(dev_id, 1.0)
        out[dev_id] = parsed["position_deg"] * sign
        wait_set.remove(dev_id)
    return out


def main() -> None:
    print("\n=== IK三轴实机多控轮廓位置测试 ===")
    l1_id = CONFIG["l1_id"]
    l2_id = CONFIG["l2_id"]
    l3_id = CONFIG["l3_id"]
    inv_l1 = CONFIG["invert_l1"]
    inv_l2 = CONFIG["invert_l2"]
    inv_l3 = CONFIG["invert_l3"]
    sign_by_dev = {
        l1_id: -1.0 if inv_l1 else 1.0,
        l2_id: -1.0 if inv_l2 else 1.0,
        l3_id: -1.0 if inv_l3 else 1.0,
    }

    l1 = CONFIG["l1_len_m"]
    l2 = CONFIG["l2_len_m"]
    l3 = CONFIG["l3_len_m"]
    x = get_float("目标 X (m)", CONFIG["target_x_m"])
    y = get_float("目标 Y (m)", CONFIG["target_y_m"])
    phi_deg = CONFIG["target_phi_deg"]
    enable = CONFIG["enable"]
    brake = CONFIG["brake_release"]
    profile_acc = CONFIG["profile_acc_rpms"]
    ff_speed = CONFIG["ff_speed_rpm"]
    timeout_sec = CONFIG["timeout_sec"]
    max_step_deg = CONFIG["max_step_deg"]

    print(
        f"使用配置: IDs=({l1_id},{l2_id},{l3_id}), 反向=({inv_l1},{inv_l2},{inv_l3}), "
        f"L=({l1},{l2},{l3}), 目标=({x},{y},phi={phi_deg})"
    )
    print("初始化 TZETHCAN...")
    tx_class, m_dev, ch0, _ = CANMessageTransmitter.open(
        device="TZETHCAN",
        baud_rate=1000000,
        dbit_baud_rate=4000000,
        channels=[2],
        fd=True,
    )
    tx = tx_class(ch0)
    try:
        cur_l1 = None
        cur_l2 = None
        cur_l3 = None
        if CONFIG["auto_read_current"]:
            print("读取当前电机角: 发送同步帧并等待反馈...")
            current_map = read_current_positions_via_sync(
                tx, [l1_id, l2_id, l3_id], sign_by_dev=sign_by_dev, timeout_sec=1.5
            )
            if l1_id in current_map and l2_id in current_map and l3_id in current_map:
                cur_l1 = current_map[l1_id]
                cur_l2 = current_map[l2_id]
                cur_l3 = current_map[l3_id]
                print(f"同步读取成功: L1={cur_l1:.2f}°, L2={cur_l2:.2f}°, L3={cur_l3:.2f}°")
            else:
                print("同步读取不完整，使用代码中的手工默认当前角。")
        if cur_l1 is None:
            cur_l1 = CONFIG["manual_cur_l1_deg"]
        if cur_l2 is None:
            cur_l2 = CONFIG["manual_cur_l2_deg"]
        if cur_l3 is None:
            cur_l3 = CONFIG["manual_cur_l3_deg"]

        lengths = ArmLengths(l1, l2, l3)
        limits = motor_limits_deg_to_joint_limits(DEFAULT_MOTOR_LIMITS_DEG)
        current = (math.radians(cur_l1), math.radians(cur_l2), math.radians(cur_l3))
        use_continuity = not CONFIG["ignore_continuity"]
        solved = inverse_kinematics(
            xe=x,
            ze=y,
            phi=math.radians(phi_deg),
            lengths=lengths,
            limits=limits,
            current_angles=current if use_continuity else None,
            max_joint_step=math.radians(max_step_deg),
        )
        fallback_angles_deg: tuple[float, float, float] | None = None
        if solved is None:
            candidates = solve_all_inverse_kinematics(
                xe=x, ze=y, phi=math.radians(phi_deg), lengths=lengths, limits=limits, current_angles=current
            )
            valid_candidates = [c for c in candidates if c.reachable and c.within_limits]
            if use_continuity and valid_candidates:
                best = valid_candidates[0]
                d1 = abs(math.degrees(math.atan2(math.sin(best.theta1 - current[0]), math.cos(best.theta1 - current[0]))))
                d2 = abs(math.degrees(math.atan2(math.sin(best.theta2 - current[1]), math.cos(best.theta2 - current[1]))))
                d3 = abs(math.degrees(math.atan2(math.sin(best.theta3 - current[2]), math.cos(best.theta3 - current[2]))))
                flip2 = abs(math.degrees(current[1])) > 8 and abs(math.degrees(best.theta2)) > 8 and (current[1] * best.theta2 < 0)
                flip3 = abs(math.degrees(current[2])) > 8 and abs(math.degrees(best.theta3)) > 8 and (current[2] * best.theta3 < 0)
                print("IK 解算失败：满足限位的解存在，但被连续性门控拒绝。")
                print(
                    f"  当前角: L1={math.degrees(current[0]):.2f}°, L2={math.degrees(current[1]):.2f}°, L3={math.degrees(current[2]):.2f}°"
                )
                print(
                    f"  候选角: L1={math.degrees(best.theta1):.2f}°, L2={math.degrees(best.theta2):.2f}°, L3={math.degrees(best.theta3):.2f}°"
                )
                print(
                    f"  单步变化: d1={d1:.2f}°, d2={d2:.2f}°, d3={d3:.2f}° (阈值 {max_step_deg:.2f}°) | "
                    f"符号翻转: L2={flip2}, L3={flip3}"
                )
                print("  如需忽略连续性门控，请添加参数: --ignore-continuity yes")
            print("IK 解算失败，输出候选:")
            for idx, c in enumerate(candidates, start=1):
                print(
                    f"  候选{idx}: branch={c.branch}, L1={math.degrees(c.theta1):.2f}, "
                    f"L2={math.degrees(c.theta2):.2f}, L3={math.degrees(c.theta3):.2f}, reason={c.reason}"
                )
            for c in candidates:
                c2_deg = math.degrees(c.theta2)
                c3_deg = math.degrees(c.theta3)
                if abs(abs(c2_deg) - 180.0) < 1e-2 and abs(abs(c3_deg) - 180.0) < 1e-2:
                    print(
                        "说明: 当前目标位姿在该尺寸下对应折叠边界解（L2≈±180°, L3≈±180°），"
                        "这不是编码错误；由于电机限位 L2[-120,120], L3[-85,85]，该解会被限位拒绝。"
                    )
                    print(
                        "若希望接近 L1=90°, L2=0°, L3=0° 的竖直展开姿态，请将目标点设置在 "
                        f"(X≈0, Y≈{l1 + l2 + l3:.2f}) 附近。"
                    )
                    if CONFIG["singular_home_fallback"]:
                        home = (90.0, 0.0, 0.0)
                        if motor_angles_within_limits_deg(home[0], home[1], home[2], DEFAULT_MOTOR_LIMITS_DEG):
                            fallback_angles_deg = home
                            print("已启用奇异点回退策略：使用 L1=90°, L2=0°, L3=0° 下发。")
                    break
            if fallback_angles_deg is None:
                return

        if fallback_angles_deg is not None:
            l1_deg, l2_deg, l3_deg = fallback_angles_deg
        else:
            l1_deg = math.degrees(solved.theta1)
            l2_deg = math.degrees(solved.theta2)
            l3_deg = math.degrees(solved.theta3)
        within = motor_angles_within_limits_deg(l1_deg, l2_deg, l3_deg, DEFAULT_MOTOR_LIMITS_DEG)
        print(f"IK结果: L1={l1_deg:.2f}°, L2={l2_deg:.2f}°, L3={l3_deg:.2f}° | 约束通过={within}")
        if not within:
            print("解算结果超出电机约束，取消下发。")
            return

        cmds = [
            {
                "dev_id": l1_id,
                "mode": FoldMotorMode.PROFILE_POSITION,
                "enable": enable,
                "brake_release": brake,
                "clear_error": False,
                "target_p1": l1_deg * sign_by_dev.get(l1_id, 1.0),
                "target_p2": profile_acc,
                "ff_p": ff_speed,
            },
            {
                "dev_id": l2_id,
                "mode": FoldMotorMode.PROFILE_POSITION,
                "enable": enable,
                "brake_release": brake,
                "clear_error": False,
                "target_p1": l2_deg * sign_by_dev.get(l2_id, 1.0),
                "target_p2": profile_acc,
                "ff_p": ff_speed,
            },
            {
                "dev_id": l3_id,
                "mode": FoldMotorMode.PROFILE_POSITION,
                "enable": enable,
                "brake_release": brake,
                "clear_error": False,
                "target_p1": l3_deg * sign_by_dev.get(l3_id, 1.0),
                "target_p2": profile_acc,
                "ff_p": ff_speed,
            },
        ]
        can_id, data = FoldMotorProtocol.encode_multi_control(cmds)
        print_result(can_id, data)

        targets = {l1_id: l1_deg, l2_id: l2_deg, l3_id: l3_deg}
        wait_targets(tx, can_id, data, targets, timeout_sec, sign_by_dev=sign_by_dev)
    finally:
        tx_class.close_can_device(m_dev)


if __name__ == "__main__":
    main()
