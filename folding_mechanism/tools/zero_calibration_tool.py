import os
import sys
import time
from typing import Tuple, List

try:
    import msvcrt
except Exception:
    msvcrt = None

if msvcrt is None:
    import select
    import termios
    import tty

_current_dir = os.path.dirname(os.path.abspath(__file__))
_package_root = os.path.dirname(_current_dir)
_can_box_dir = os.path.join(_package_root, "can-box")
for _p in (_package_root, _can_box_dir):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from protocol import FoldMotorConfigProtocol, FoldMotorMode, FoldMotorProtocol
from tzcan.devices.base import CANMessageTransmitter
import tzcan.devices.tzethcan

global_tx = None
global_m_dev = None
global_TX_class = None


def get_int(prompt: str, default: int) -> int:
    value = input(f"{prompt} [默认 {default}]: ").strip()
    if not value:
        return default
    try:
        return int(value)
    except Exception:
        print("输入无效，使用默认值。")
        return default


def read_key_nonblocking() -> str:
    if msvcrt is not None:
        if not msvcrt.kbhit():
            return ""
        while msvcrt.kbhit():
            key = msvcrt.getwch()
            if key in ("q", "Q", "ｑ", "Ｑ"):
                return "q"
        return ""
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        readable, _, _ = select.select([sys.stdin], [], [], 0)
        if not readable:
            return ""
        key = sys.stdin.read(1)
        if key in ("q", "Q", "ｑ", "Ｑ"):
            return "q"
        return ""
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)


def print_frame(can_id: int, data: List[int]) -> None:
    hex_str = " ".join([f"{b:02X}" for b in data])
    print(f"CAN ID: 0x{can_id:03X} | Data[{len(data)}]: {hex_str}")


def send_frame(can_id: int, data: List[int], canfd_mode: bool, brs: int) -> None:
    if not global_tx:
        print("[离线模式] 仅打印报文：")
        print_frame(can_id, data)
        return
    global_tx._send_can_data(
        send_id=can_id,
        data_list=data,
        is_ext_frame=False,
        canfd_mode=canfd_mode,
        brs=brs
    )
    print_frame(can_id, data)


def wait_sdo_response(dev_id: int, timeout_sec: float = 1.0) -> None:
    if not global_tx:
        return
    start = time.time()
    while time.time() - start < timeout_sec:
        msg_tuple = global_tx._receive_can_data(timeout=0.1, return_msg=True)
        if not msg_tuple:
            continue
        msg = msg_tuple[-1]
        if msg.arbitration_id == 0x580 + dev_id:
            print(f"SDO应答: ID=0x{msg.arbitration_id:03X} Data={msg.data.hex(' ').upper()}")
            return
    print("未收到SDO应答。")


def build_u32_cmd(dev_id: int, index: int, subindex: int, value: int) -> Tuple[int, List[int]]:
    can_id, data = FoldMotorConfigProtocol.build_sdo_download_frame(dev_id, index, subindex, "UINT32", value)
    return can_id, list(data)


def build_i32_cmd(dev_id: int, index: int, subindex: int, value: int) -> Tuple[int, List[int]]:
    can_id, data = FoldMotorConfigProtocol.build_sdo_download_frame(dev_id, index, subindex, "INTEGER32", value)
    return can_id, list(data)


def cmd_release_limit(dev_id: int) -> None:
    can_id, data = build_u32_cmd(dev_id, 0x2650, 0x00, 1)
    send_frame(can_id, data, canfd_mode=False, brs=0)
    wait_sdo_response(dev_id)


def cmd_profile_velocity_loop(dev_id: int) -> None:
    target_rpm = get_int("请输入目标速度RPM", 100)
    accel_rpms = get_int("请输入目标参数2(加减速RPM/S)", 1000)
    can_id, data = FoldMotorProtocol.encode_single_normal_control(
        dev_id=dev_id,
        mode=FoldMotorMode.PROFILE_VELOCITY,
        enable=True,
        brake_release=True,
        clear_error=False,
        target_p1=target_rpm,
        target_p2=accel_rpms,
        ff_p=0
    )
    print("开始循环发送轮廓速度指令，按一次 q 停止并回到主菜单。")
    count = 0
    while True:
        send_frame(can_id, data, canfd_mode=True, brs=1)
        count += 1
        if count % 20 == 0:
            print(f"已发送 {count} 次，按 q 可停止。")
        end_time = time.time() + 0.02
        while time.time() < end_time:
            key = read_key_nonblocking()
            if key == "q":
                print("已停止循环发送，返回主菜单。")
                return
            time.sleep(0.001)


def cmd_disable_motor(dev_id: int) -> None:
    can_id, data = FoldMotorProtocol.encode_single_normal_control(
        dev_id=dev_id,
        mode=FoldMotorMode.PROFILE_VELOCITY,
        enable=False,
        brake_release=False,
        clear_error=False,
        target_p1=0,
        target_p2=0,
        ff_p=0
    )
    send_frame(can_id, data, canfd_mode=True, brs=1)


def cmd_set_zero(dev_id: int) -> None:
    can_id, data = build_u32_cmd(dev_id, 0x2531, 0x00, 1)
    send_frame(can_id, data, canfd_mode=False, brs=0)
    wait_sdo_response(dev_id)


def cmd_set_negative_limit(dev_id: int) -> None:
    value = get_int("请输入负限位值(-32568~0)", -1000)
    value = max(-32568, min(0, value))
    can_id, data = build_i32_cmd(dev_id, 0x607D, 0x01, value)
    send_frame(can_id, data, canfd_mode=False, brs=0)
    wait_sdo_response(dev_id)


def cmd_set_positive_limit(dev_id: int) -> None:
    value = get_int("请输入正限位值(0~32568)", 1000)
    value = max(0, min(32568, value))
    can_id, data = build_i32_cmd(dev_id, 0x607D, 0x02, value)
    send_frame(can_id, data, canfd_mode=False, brs=0)
    wait_sdo_response(dev_id)


def cmd_save(dev_id: int) -> None:
    can_id, data = build_u32_cmd(dev_id, 0x2539, 0x00, 1)
    send_frame(can_id, data, canfd_mode=False, brs=0)
    wait_sdo_response(dev_id)


def print_menu() -> None:
    print("\n" + "=" * 56)
    print("折叠机构零位校准工具")
    print("=" * 56)
    print("1. 解除限位保护 (23 50 26 00 01 00 00 00)")
    print("2. 循环发送轮廓速度指令 (按 q 停止)")
    print("3. 失能电机 (轮廓速度+使能位/抱闸位=0)")
    print("4. 设置零点 (23 31 25 00 01 00 00 00)")
    print("5. 设置负限位 (23 7D 60 01 XX XX XX XX)")
    print("6. 设置正限位 (23 7D 60 02 XX XX XX XX)")
    print("7. 保存参数 (23 39 25 00 01 00 00 00)")
    print("8. 修改目标电机ID")
    print("0. 退出")
    print("=" * 56)


def init_can() -> None:
    global global_tx, global_m_dev, global_TX_class
    print("开始初始化 TZETHCAN 设备...")
    try:
        global_TX_class, global_m_dev, ch0, _ = CANMessageTransmitter.open(
            device="TZETHCAN",
            baud_rate=1000000,
            dbit_baud_rate=4000000,
            channels=[2],
            fd=True
        )
        global_tx = global_TX_class(ch0)
        print("设备初始化成功，正在 vcan2 上工作。")
    except Exception as e:
        print(f"CAN设备初始化失败: {e}")
        print("将以离线(仅打印)模式运行。")


def close_can() -> None:
    if global_TX_class and global_m_dev:
        print("正在关闭 CAN 设备...")
        global_TX_class.close_can_device(global_m_dev)
        print("设备已关闭。")


def main() -> None:
    init_can()
    dev_id = get_int("请输入目标电机ID", 1)
    try:
        while True:
            print_menu()
            print(f"当前电机ID: {dev_id}")
            choice = input("请输入选项: ").strip()
            if choice == "1":
                cmd_release_limit(dev_id)
            elif choice == "2":
                cmd_profile_velocity_loop(dev_id)
            elif choice == "3":
                cmd_disable_motor(dev_id)
            elif choice == "4":
                cmd_set_zero(dev_id)
            elif choice == "5":
                cmd_set_negative_limit(dev_id)
            elif choice == "6":
                cmd_set_positive_limit(dev_id)
            elif choice == "7":
                cmd_save(dev_id)
            elif choice == "8":
                dev_id = get_int("请输入新的目标电机ID", dev_id)
            elif choice == "0":
                print("退出零位校准工具。")
                break
            else:
                print("无效选项，请重试。")
    finally:
        close_can()


if __name__ == "__main__":
    main()
