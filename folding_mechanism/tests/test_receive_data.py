import os
import sys
import time

_current_dir = os.path.dirname(os.path.abspath(__file__))
_package_root = os.path.dirname(_current_dir)
_can_box_dir = os.path.join(_package_root, "can-box")
for _p in (_package_root, _can_box_dir):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from tzcan.devices.base import CANMessageTransmitter
import tzcan.devices.tzethcan

def main():
    print("开始初始化 TZETHCAN 设备...")
    print("配置参数: 波特率 1M, 数据域波特率 4M, 通道 vcan2, CAN-FD")
    
    TX = None
    m_dev = None
    
    try:
        # 打开设备
        # channels=[2] 对应 vcan2
        TX, m_dev, ch0, _ = CANMessageTransmitter.open(
            device="TZETHCAN",
            baud_rate=1000000,
            dbit_baud_rate=4000000,
            channels=[2],
            fd=True
        )
        
        tx = TX(ch0)
        print("设备初始化成功，正在 vcan2 上工作... (按 Ctrl+C 退出)")
        
        # 向多个目标节点发送指定消息 (CANopen 读取 0x6064 位置)
        target_ids = [0x601, 0x602, 0x605]
        send_data = [0x40, 0x64, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00]
        
        for node_id in target_ids:
            print(f"发送消息 -> ID: 0x{node_id:03X} | Data: {' '.join([f'{b:02X}' for b in send_data])}")
            tx._send_can_data(
                send_id=node_id,
                data_list=send_data,
                is_ext_frame=False,
                canfd_mode=True,
                brs=1  # BRS=1 表示开启数据域波特率切换(使用4M)
            )
            time.sleep(0.01) # 短暂延时，避免连续发送导致拥堵
        
        print("开始监听返回数据...")
        while True:
            # 接收 CAN 数据
            msg_tuple = tx._receive_can_data(timeout=1.0, return_msg=True)
            
            if msg_tuple:
                can_msg = msg_tuple[-1]
                timestamp = time.strftime("%H:%M:%S", time.localtime(can_msg.timestamp)) if can_msg.timestamp else time.strftime("%H:%M:%S")
                
                data_hex = can_msg.data.hex(' ').upper()
                frame_type = "EXT" if can_msg.is_extended_id else "STD"
                fd_flag = "FD" if can_msg.is_fd else "2.0"
                brs_flag = "BRS" if can_msg.bitrate_switch else "   "
                
                print(f"[{timestamp}] {frame_type} {fd_flag} {brs_flag} | ID: 0x{can_msg.arbitration_id:08X} | Data: {data_hex}")
                
    except KeyboardInterrupt:
        print("\n已停止接收。")
    except Exception as e:
        print(f"\n运行发生错误: {e}")
    finally:
        if TX and m_dev:
            print("正在关闭 CAN 设备...")
            TX.close_can_device(m_dev)
            print("设备已关闭。")

if __name__ == "__main__":
    main()
