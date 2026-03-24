import os
import sys

_current_dir = os.path.dirname(os.path.abspath(__file__))
_package_root = os.path.dirname(_current_dir)
_can_box_dir = os.path.join(_package_root, "can-box")
for _p in (_package_root, _can_box_dir):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from actuators import Controller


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


def main() -> None:
    print("\n=== IK三轴实机多控轮廓位置测试 ===")
    x = get_float("目标 X (m)", CONFIG["target_x_m"])
    y = get_float("目标 Y (m)", CONFIG["target_y_m"])
    phi_deg = CONFIG["target_phi_deg"]
    ctl = Controller(config=CONFIG.copy())
    result = ctl.move(x, y, phi_deg)
    print(f"控制结果: {result.get('message', '')}")
    solved = result.get("solved_deg")
    if solved is not None:
        l1_deg, l2_deg, l3_deg = solved
        print(f"目标关节角: L1={l1_deg:.2f}°, L2={l2_deg:.2f}°, L3={l3_deg:.2f}°")
    if result.get("candidates"):
        print("候选解:")
        for idx, c in enumerate(result["candidates"], start=1):
            print(
                f"  候选{idx}: branch={c['branch']}, L1={c['l1']:.2f}, "
                f"L2={c['l2']:.2f}, L3={c['l3']:.2f}, reason={c['reason']}"
            )
    can_result = result.get("can_result")
    if can_result:
        print(can_result)


if __name__ == "__main__":
    main()
