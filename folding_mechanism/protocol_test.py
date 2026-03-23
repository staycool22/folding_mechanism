import sys
import os
import time

# 添加 can-box 目录到 sys.path 以便导入 tzcan
current_dir = os.path.dirname(os.path.abspath(__file__))
can_box_dir = os.path.join(current_dir, 'can-box')
if can_box_dir not in sys.path:
    sys.path.append(can_box_dir)

# 添加 protocol 目录以便导入配置协议
protocol_dir = os.path.join(current_dir, 'protocol')
if protocol_dir not in sys.path:
    sys.path.append(protocol_dir)

from foldmotor_protocol import FoldMotorProtocol, FoldMotorMode
from tzcan.devices.base import CANMessageTransmitter
import tzcan.devices.tzethcan
from foldmotor_config_protocol import FoldMotorConfigProtocol, PARAMETERS

# 全局 TX 句柄
global_tx = None
global_m_dev = None
global_TX_class = None

def print_menu():
    print("\n" + "="*50)
    print("   折叠机构电机协议交互测试工具")
    print("="*50)
    print("1. 测试单控报文 (轮廓/CSP/CSV/电流模式)")
    print("2. 测试单控报文 (MIT模式)")
    print("3. 测试多控报文 (轮廓/CSP/CSV/电流模式)")
    print("4. 测试多控报文 (MIT模式)")
    print("5. 发送同步帧读取状态 (ID: 0x80)")
    print("6. 读取 SDO 参数")
    print("7. 写入 SDO 参数")
    print("0. 退出")
    print("="*50)

def get_bool(prompt, default=True):
    val = input(f"{prompt} [Y/n]: ").strip().lower()
    if val == 'n':
        return False
    return True

def get_float(prompt, default=0.0):
    val = input(f"{prompt} [默认 {default}]: ").strip()
    if not val:
        return default
    try:
        return float(val)
    except:
        print("输入无效，使用默认值。")
        return default

def get_int(prompt, default=1):
    val = input(f"{prompt} [默认 {default}]: ").strip()
    if not val:
        return default
    try:
        return int(val)
    except:
        print("输入无效，使用默认值。")
        return default

def select_mode():
    print("\n选择模式:")
    print("1: 轮廓位置  2: 轮廓速度  3: CSP位置  4: CSV速度  5: 电流环")
    val = get_int("请输入模式编号", 1)
    if val in [1, 2, 3, 4, 5]:
        return val
    print("无效选择，默认使用轮廓位置(1)")
    return 1

def print_result(can_id, data):
    print("\n" + "-"*40)
    print(f"[生成结果] CAN ID: 0x{can_id:03X}")
    print(f"[生成结果] Data (长度 {len(data)} 字节):")
    
    # 格式化打印
    hex_str = ' '.join([f'{b:02X}' for b in data])
    if len(data) > 16:
        # 长数据换行打印，每 8/9 字节一行更好看
        print("分包数据:")
        if len(data) == 64:
            if data[56] != 0 or data[57] != 0: # 说明是普通多控
                chunk_len = 7
                for i in range(8):
                    chunk = data[i*chunk_len:(i+1)*chunk_len]
                    print(f"  电机 {i+1}: {' '.join([f'{b:02X}' for b in chunk])}")
                print(f"  ID分配: {' '.join([f'{b:02X}' for b in data[56:64]])}")
    else:
        print(f"  {hex_str}")
    print("-"*40 + "\n")

def send_and_receive(can_id, data, target_pos=None, dev_id=None, timeout_sec=10.0, mode=None, targets=None):
    """通过 CAN 设备发送并等待接收，支持循环发送直到到达目标位置
    :param targets: dict 格式为 {dev_id: target_pos}，用于多控模式等待多个电机到达目标
    """
    if not global_tx:
        print("CAN 设备未初始化，仅打印报文。")
        return

    # 将单个目标转换为字典形式统一处理
    if target_pos is not None and dev_id is not None and targets is None:
        targets = {dev_id: target_pos}

    if targets is not None and len(targets) > 0:
        print(f"[CAN] 开始循环发送并等待到达目标位置: {targets} (超时 {timeout_sec}s)...")
        start_time = time.time()
        last_send_time = 0
        send_count = 0
        recv_count = 0
        
        # 记录每个电机的到达状态
        reached_status = {d_id: False for d_id in targets.keys()}
        
        while time.time() - start_time < timeout_sec:
            # 限制发送频率，例如 10ms 发送一次
            if time.time() - last_send_time >= 0.01:
                # 检查数据长度是否大于 8，如果是则必须用 CAN-FD 发送，为了稳妥，全部开启 CAN-FD
                global_tx._send_can_data(
                    send_id=can_id,
                    data_list=data,
                    is_ext_frame=False,
                    canfd_mode=True,  # 确保是 True
                    brs=1             # 开启数据域波特率切换
                )
                last_send_time = time.time()
                send_count += 1
            
            # 接收反馈
            msg_tuple = global_tx._receive_can_data(timeout=0.01, return_msg=True)
            if msg_tuple:
                recv_count += 1
                can_msg = msg_tuple[-1]
                # 判断是否是对应电机的反馈报文 0x300 | Dev_ID
                for d_id, t_pos in targets.items():
                    if can_msg.arbitration_id == (0x300 | d_id):
                        try:
                            parsed = FoldMotorProtocol.decode_feedback(can_msg.arbitration_id, list(can_msg.data))
                            current_pos = parsed['position_deg']
                            err_code_hex = f"0x{parsed['error_code']:04X}"
                            feedback_mode = parsed.get('mode', None)
                            status_pos_reached = parsed['status'].get('position_reached', False)
                            error_to_target = abs(current_pos - t_pos)
                            
                            # 每次打印都用新行，避免 \r 造成的视觉欺骗和信息遗漏
                            print(
                                f"  -> 电机 {d_id} 当前位置: {current_pos:.2f}° / 目标: {t_pos:.2f}° | "
                                f"误差: {error_to_target:.2f}° | 状态位到位: {status_pos_reached} | "
                                f"模式反馈: {feedback_mode} | 状态: {parsed['status']} | 错误码: {err_code_hex}"
                            )
                            if mode is not None and feedback_mode is not None and int(feedback_mode) != int(mode):
                                print(f"     [模式不一致] 期望模式={mode}, 当前反馈模式={feedback_mode}")
                            
                            # 判断是否到达目标 (容差 1.0 度)
                            if not reached_status[d_id] and error_to_target < 1.0:
                                print(f"\n[CAN] ✅ 电机 {d_id} 已到达目标位置 {current_pos:.2f}°！")
                                reached_status[d_id] = True
                                
                            # 检查是否所有电机都已到达
                            if all(reached_status.values()):
                                print(f"\n[CAN] ✅ 所有电机均已到达目标位置！停止发送。")
                                return
                        except Exception as e:
                            print(f"\n     [解析失败] {e}")
        
        not_reached = [d_id for d_id, reached in reached_status.items() if not reached]
        print(f"\n[CAN] ❌ 等待目标位置超时 ({timeout_sec}s)。未到达电机: {not_reached}")
        print(f"[CAN] 统计: 发送次数={send_count}, 接收报文数={recv_count}")
        
    else:
        # 传统单次发送模式
        print(f"[CAN] 正在发送 -> ID: 0x{can_id:03X} | Data: {' '.join([f'{b:02X}' for b in data])}")
        global_tx._send_can_data(
            send_id=can_id,
            data_list=data,
            is_ext_frame=False,
            canfd_mode=True,
            brs=1
        )
        
        print("[CAN] 等待反馈数据 (1秒超时)...")
        start_time = time.time()
        received_count = 0
        while time.time() - start_time < 1.0:
            msg_tuple = global_tx._receive_can_data(timeout=0.1, return_msg=True)
            if msg_tuple:
                can_msg = msg_tuple[-1]
                data_hex = can_msg.data.hex(' ').upper()
                
                if (can_msg.arbitration_id & 0xF00) == 0x300:
                    print(f"  -> [接收反馈] ID: 0x{can_msg.arbitration_id:03X} | Data: {data_hex}")
                    try:
                        parsed = FoldMotorProtocol.decode_feedback(can_msg.arbitration_id, list(can_msg.data))
                        print(f"     [解析] 电机 {parsed['dev_id']} | 位置: {parsed['position_deg']:.2f}° | "
                              f"速度: {parsed['velocity_rpm']} RPM | 电流: {parsed['current_ma']} mA | "
                              f"模式: {parsed['mode']} | 状态: {parsed['status']}")
                    except Exception as e:
                        print(f"     [解析失败] {e}")
                else:
                    print(f"  -> [接收其他] ID: 0x{can_msg.arbitration_id:03X} | Data: {data_hex}")
                received_count += 1
                
        if received_count == 0:
            print("  -> (无反馈数据)")

def test_single_normal():
    print("\n--- 测试单控报文 ---")
    dev_id = get_int("请输入目标电机 ID", 1)
    mode = select_mode()
    enable = get_bool("是否使能?")
    brake = get_bool("是否释放抱闸?")
    p1 = get_float("请输入目标参数1 (位置度数/速度RPM/电流mA)", 0.0)
    p2 = get_float("请输入目标参数2 (加减速 RPM/S)", 0.0)
    ff = get_float("请输入前馈参数 (输出端速度)", 0.0)

    can_id, data = FoldMotorProtocol.encode_single_normal_control(
        dev_id=dev_id, mode=mode, enable=enable, brake_release=brake, 
        clear_error=False, target_p1=p1, target_p2=p2, ff_p=ff
    )
    print_result(can_id, data)
    
    # 如果是位置模式(1,3)，尝试使用连续发送模式等待到达
    if mode in [FoldMotorMode.PROFILE_POSITION, FoldMotorMode.CSP]:
        send_and_receive(can_id, data, target_pos=p1, dev_id=dev_id, timeout_sec=20.0)
    else:
        send_and_receive(can_id, data)

def test_single_mit():
    print("\n--- 测试单控报文 (MIT模式) ---")
    dev_id = get_int("请输入目标电机 ID", 1)
    enable = get_bool("是否使能?")
    brake = get_bool("是否释放抱闸?")
    pos = get_float("目标位置 (度)", 0.0)
    vel = get_float("目标速度 (RPM)", 0.0)
    kp = get_float("Kp 增益", 1.0)
    kd = get_float("Kd 增益", 1.0)
    torque = get_float("目标力矩 (N.m)", 0.0)
    if kp < 0 or kp > 500:
        print("[提示] Kp 超出协议映射范围[0,500]，将被裁剪。")
    if kd < 0 or kd > 5:
        print("[提示] Kd 超出协议映射范围[0,5]，将被裁剪。")
    if torque < -20 or torque > 20:
        print("[提示] 力矩超出协议映射范围[-20,20]，将被裁剪。")

    can_id, data = FoldMotorProtocol.encode_single_mit_control(
        dev_id=dev_id, pos=pos, vel=vel, kp=kp, kd=kd, torque=torque,
        enable=enable, brake_release=brake
    )
    print_result(can_id, data)
    # MIT 模式同样循环发送等待到达位置
    send_and_receive(can_id, data, target_pos=pos, dev_id=dev_id, timeout_sec=20.0, mode=FoldMotorMode.MIT)

def test_multi_normal():
    print("\n--- 测试多控报文 ---")
    count = get_int("你要同时控制几个电机? (1-8)", 2)
    count = max(1, min(8, count))
    
    cmds = []
    targets = {}
    mode = select_mode()
    use_position_wait = mode in [1, 3]
    print("\n多控参数设置:")
    common_enable = get_bool("是否使能?", True)
    common_brake = get_bool("是否释放抱闸?", True)
    common_p2 = 0.0
    common_ff = 0.0
    if mode in [1, 2]:
        common_p2 = get_float("请输入目标参数2 (轮廓加减速 RPM/S)", 1000.0)
    if mode == 1:
        common_ff = get_float("请输入前馈参数 (输出端速度 RPM)", 0.0)

    for i in range(count):
        print(f"\n> 配置第 {i+1} 个电机:")
        dev_id = get_int("电机 ID", i+1)
        p1 = get_float("目标参数1 (位置度数/速度RPM/电流mA)", 10.0 * (i+1))
        cmds.append({
            'dev_id': dev_id, 'mode': mode, 'enable': common_enable, 'brake_release': common_brake,
            'clear_error': False, 'target_p1': p1, 'target_p2': common_p2, 'ff_p': common_ff
        })
        if use_position_wait:
            targets[dev_id] = p1
    
    can_id, data = FoldMotorProtocol.encode_multi_control(cmds)
    
    print("\n" + "-"*40)
    print(f"[生成结果] CAN ID: 0x{can_id:03X}")
    print(f"[生成结果] Data (长度 {len(data)} 字节):")
    for i in range(8):
        chunk = data[i*7:(i+1)*7]
        print(f"  分包 {i+1}: {' '.join([f'{b:02X}' for b in chunk])}")
    print(f"  ID 分配: {' '.join([f'{b:02X}' for b in data[56:64]])}")
    print("-"*40 + "\n")
    
    if use_position_wait and targets:
        send_and_receive(can_id, data, targets=targets, timeout_sec=20.0)
    else:
        send_and_receive(can_id, data)

def test_multi_mit():
    print("\n--- 测试多控报文 (MIT模式) ---")
    count = get_int("你要同时控制几个电机? (1-6)", 2)
    count = max(1, min(6, count))
    
    cmds = []
    targets = {}
    common_enable = get_bool("是否使能?", True)
    common_brake = get_bool("是否释放抱闸?", True)
    common_vel = get_float("目标速度 (RPM)", 100.0)
    common_kp = get_float("Kp 增益", 1.0)
    common_kd = get_float("Kd 增益", 1.0)
    common_torque = get_float("目标力矩 (N.m)", 1.0)
    if common_kp < 0 or common_kp > 500:
        print("[提示] Kp 超出协议映射范围[0,500]，将被裁剪。")
    if common_kd < 0 or common_kd > 5:
        print("[提示] Kd 超出协议映射范围[0,5]，将被裁剪。")
    if common_torque < -20 or common_torque > 20:
        print("[提示] 力矩超出协议映射范围[-20,20]，将被裁剪。")
    for i in range(count):
        print(f"\n> 配置第 {i+1} 个电机:")
        dev_id = get_int("电机 ID", i+1)
        pos = get_float("目标位置 (度)", 15.0)
        cmds.append({
            'dev_id': dev_id, 'pos': pos, 'vel': common_vel, 'kp': common_kp, 'kd': common_kd, 
            'torque': common_torque, 'enable': common_enable, 'brake_release': common_brake, 'clear_error': False
        })
        targets[dev_id] = pos
    
    can_id, data = FoldMotorProtocol.encode_multi_mit_control(cmds)
    
    print("\n" + "-"*40)
    print(f"[生成结果] CAN ID: 0x{can_id:03X}")
    print(f"[生成结果] Data (长度 {len(data)} 字节):")
    for i in range(6):
        chunk = data[i*9:(i+1)*9]
        print(f"  分包 {i+1}: {' '.join([f'{b:02X}' for b in chunk])}")
    print(f"  预留区 : {' '.join([f'{b:02X}' for b in data[54:56]])}")
    print(f"  ID 分配: {' '.join([f'{b:02X}' for b in data[56:64]])}")
    print("-"*40 + "\n")
    send_and_receive(can_id, data, targets=targets, timeout_sec=20.0, mode=FoldMotorMode.MIT)

def test_sync_frame():
    print("\n--- 发送同步帧读取状态 ---")
    can_id, data = FoldMotorProtocol.encode_sync_frame()
    print_result(can_id, data)
    send_and_receive(can_id, data)

def test_read_sdo():
    print("\n--- 读取 SDO 参数 ---")
    dev_id = get_int("请输入目标电机 ID", 1)
    
    print("可用参数列表:")
    keys = list(PARAMETERS.keys())
    for i, key in enumerate(keys):
        print(f"{i+1}. {key} ({PARAMETERS[key].cn_name})")
    
    idx = get_int("请选择参数编号", 1) - 1
    if idx < 0 or idx >= len(keys):
        print("无效的选择")
        return
        
    key = keys[idx]
    definition = PARAMETERS[key]
    
    can_id, data = FoldMotorConfigProtocol.build_sdo_upload_frame(dev_id, definition.index, definition.subindex)
    
    if not global_tx:
        print("CAN 设备未初始化，仅打印报文。")
        print_result(can_id, data)
        return
        
    global_tx._send_can_data(
        send_id=can_id,
        data_list=list(data),
        is_ext_frame=False,
        canfd_mode=False,
        brs=0
    )
    
    print("[CAN] 等待 SDO 反馈数据 (1秒超时)...")
    start_time = time.time()
    while time.time() - start_time < 1.0:
        msg_tuple = global_tx._receive_can_data(timeout=0.1, return_msg=True)
        if msg_tuple:
            can_msg = msg_tuple[-1]
            if can_msg.arbitration_id == 0x580 + dev_id:
                try:
                    val = FoldMotorConfigProtocol.parse_sdo_upload_response(can_msg.data, definition.data_type)
                    print(f"  -> [接收反馈] ID: 0x{can_msg.arbitration_id:03X} | Data: {can_msg.data.hex(' ').upper()}")
                    print(f"     [解析 SDO] 参数 {key} ({definition.cn_name}) 的值为: {val}")
                except Exception as e:
                    print(f"  -> [解析失败] {e} | Data: {can_msg.data.hex(' ').upper()}")
                return
    print("  -> (无 SDO 反馈数据)")

def test_write_sdo():
    print("\n--- 写入 SDO 参数 ---")
    dev_id = get_int("请输入目标电机 ID", 1)
    
    print("可用参数列表:")
    keys = list(PARAMETERS.keys())
    for i, key in enumerate(keys):
        if PARAMETERS[key].access != "RO":
            print(f"{i+1}. {key} ({PARAMETERS[key].cn_name})")
    
    idx = get_int("请选择参数编号", 1) - 1
    if idx < 0 or idx >= len(keys):
        print("无效的选择")
        return
        
    key = keys[idx]
    definition = PARAMETERS[key]
    
    if definition.access == "RO":
        print(f"参数 {key} 为只读，无法写入。")
        return
    
    val = get_int(f"请输入要写入的值 ({definition.data_type})", 0)
    
    can_id, data = FoldMotorConfigProtocol.build_sdo_download_frame(dev_id, definition.index, definition.subindex, definition.data_type, val)
    
    if not global_tx:
        print("CAN 设备未初始化，仅打印报文。")
        print_result(can_id, data)
        return
        
    global_tx._send_can_data(
        send_id=can_id,
        data_list=list(data),
        is_ext_frame=False,
        canfd_mode=False,
        brs=0
    )
    
    print("[CAN] 等待 SDO 写入确认 (1秒超时)...")
    start_time = time.time()
    while time.time() - start_time < 1.0:
        msg_tuple = global_tx._receive_can_data(timeout=0.1, return_msg=True)
        if msg_tuple:
            can_msg = msg_tuple[-1]
            if can_msg.arbitration_id == 0x580 + dev_id:
                print(f"  -> [接收反馈] ID: 0x{can_msg.arbitration_id:03X} | Data: {can_msg.data.hex(' ').upper()}")
                print(f"     [写入确认] 参数 {key} ({definition.cn_name}) 写入指令已发送并收到电机应答")
                return
    print("  -> (无 SDO 反馈数据)")

def main():
    global global_tx, global_m_dev, global_TX_class
    
    print("开始初始化 TZETHCAN 设备...")
    try:
        global_TX_class, global_m_dev, ch0, _ = CANMessageTransmitter.open(
            device="TZETHCAN",
            baud_rate=1000000,
            dbit_baud_rate=4000000,
            channels=[2],  # 使用 vcan2
            fd=True
        )
        global_tx = global_TX_class(ch0)
        print("设备初始化成功，正在 vcan2 上工作...")
    except Exception as e:
        print(f"CAN设备初始化失败: {e}")
        print("将以离线(仅打印)模式运行...")

    try:
        while True:
            print_menu()
            choice = input("请输入选项: ").strip()
            
            if choice == '1':
                test_single_normal()
            elif choice == '2':
                test_single_mit()
            elif choice == '3':
                test_multi_normal()
            elif choice == '4':
                test_multi_mit()
            elif choice == '5':
                test_sync_frame()
            elif choice == '6':
                test_read_sdo()
            elif choice == '7':
                test_write_sdo()
            elif choice == '0':
                print("退出测试。")
                break
            else:
                print("无效的选项，请重新输入。")
    finally:
        if global_TX_class and global_m_dev:
            print("正在关闭 CAN 设备...")
            global_TX_class.close_can_device(global_m_dev)
            print("设备已关闭。")

if __name__ == "__main__":
    main()
