import struct
from typing import Dict, Tuple, List

class FoldMotorMode:
    """电机控制模式枚举"""
    PROFILE_POSITION = 0x01  # 轮廓位置模式
    PROFILE_VELOCITY = 0x02  # 轮廓速度模式
    CSP = 0x03               # CSP位置模式
    CSV = 0x04               # CSV速度模式
    CURRENT = 0x05           # 电流环模式
    MIT = 0x06               # MIT模式

class FoldMotorProtocol:
    """
    折叠机构电机 CAN/CAN-FD 通信协议工具类
    基于《执行器反馈报文配置表.csv》编写
    大端模式 (Big-Endian)
    """

    @staticmethod
    def pos_deg_to_int(deg: float) -> int:
        """
        角度转为内部整型数值 (-180° ~ 180° -> -32768 ~ 32767)
        """
        val = int(deg * 32768.0 / 180.0)
        return max(-32768, min(32767, val))

    @staticmethod
    def pos_int_to_deg(val: int) -> float:
        """
        内部整型数值转为角度 (-32768 ~ 32767 -> -180° ~ 180°)
        """
        return val * 180.0 / 32768.0

    @classmethod
    def encode_single_normal_control(cls, dev_id: int, mode: int, 
                              enable: bool = True, 
                              brake_release: bool = True, 
                              clear_error: bool = False,
                              target_p1: float = 0.0, 
                              target_p2: float = 0.0, 
                              ff_p: float = 0.0) -> Tuple[int, List[int]]:
        """
        打包【单执行器控制报文】(上位机发给执行器)
        """
        can_id = 0x100 | (dev_id & 0xFF)
        data = cls._build_single_control_payload(mode, enable, brake_release, clear_error, target_p1, target_p2, ff_p)
        return can_id, data

    @classmethod
    def _build_single_control_payload(cls, mode: int, enable: bool, brake_release: bool, clear_error: bool,
                                      target_p1: float, target_p2: float, ff_p: float) -> List[int]:
        """构建单轴控制的 7 字节 payload (供单控或多控复用)"""
        # Byte[0]: 控制字节
        ctrl_byte = 0
        if enable: ctrl_byte |= (1 << 7)
        if brake_release: ctrl_byte |= (1 << 6)
        if clear_error: ctrl_byte |= (1 << 5)
        ctrl_byte |= ((mode & 0x0F) << 1)
        
        # Byte[1~2]: 目标参数1处理
        p1_int = 0
        if mode in (FoldMotorMode.PROFILE_POSITION, FoldMotorMode.CSP):
            p1_int = cls.pos_deg_to_int(target_p1)
        else:
            p1_int = int(target_p1)
            
        p2_int = int(target_p2)
        ff_int = int(ff_p)
        
        # 限制范围在 int16
        p1_int = max(-32768, min(32767, p1_int))
        p2_int = max(-32768, min(32767, p2_int))
        ff_int = max(-32768, min(32767, ff_int))
        
        # 打包为 7 字节大端数据
        data = bytearray(7)
        data[0] = ctrl_byte
        struct.pack_into('>hhh', data, 1, p1_int, p2_int, ff_int)
        return list(data)

    @classmethod
    def encode_multi_control(cls, motor_cmds: List[Dict]) -> Tuple[int, List[int]]:
        """
        打包【执行器多控报文】(功能用于广播指令同时控制最多8个电机)
        CAN ID: 0x200, DLC: 64
        
        :param motor_cmds: 包含多个电机控制参数字典的列表，最大长度为 8。
                           每个字典需包含: dev_id, mode, enable, brake_release, clear_error, target_p1, target_p2, ff_p
        :return: (0x200, data_list[64])
        """
        if len(motor_cmds) > 8:
            raise ValueError("多控报文最多同时控制 8 个电机")
            
        can_id = 0x200
        data = bytearray(64)
        
        for i, cmd in enumerate(motor_cmds):
            # 获取单控 7 字节 payload
            payload = cls._build_single_control_payload(
                mode=cmd.get('mode', FoldMotorMode.PROFILE_POSITION),
                enable=cmd.get('enable', True),
                brake_release=cmd.get('brake_release', True),
                clear_error=cmd.get('clear_error', False),
                target_p1=cmd.get('target_p1', 0.0),
                target_p2=cmd.get('target_p2', 0.0),
                ff_p=cmd.get('ff_p', 0.0)
            )
            # 填入分包区域 (每个分包 7 字节, 放在 0~55 字节)
            data[i*7 : (i+1)*7] = payload
            # 填入对应的执行器 ID (放在 56~63 字节)
            data[56 + i] = cmd.get('dev_id', 0) & 0xFF
            
        return can_id, list(data)

    @classmethod
    def encode_single_mit_control(cls, dev_id: int, pos: float, vel: float, kp: float, kd: float, torque: float,
                                  enable: bool = True, brake_release: bool = True, clear_error: bool = False) -> Tuple[int, List[int]]:
        """
        打包【MIT模式下单执行器控制报文】
        CAN ID: 0x110 | Dev_ID, DLC: 9
        """
        can_id = 0x110 | (dev_id & 0xFF)
        data = cls._build_single_mit_payload(pos, vel, kp, kd, torque, enable, brake_release, clear_error)
        return can_id, data

    @classmethod
    def _build_single_mit_payload(cls, pos: float, vel: float, kp: float, kd: float, torque: float,
                                  enable: bool, brake_release: bool, clear_error: bool) -> List[int]:
        """构建 MIT 单控的 9 字节 payload (供单控或多控复用)"""
        # Byte[0]: 控制字节
        ctrl_byte = 0
        if enable: ctrl_byte |= (1 << 7)
        if brake_release: ctrl_byte |= (1 << 6)
        if clear_error: ctrl_byte |= (1 << 5)
        ctrl_byte |= ((FoldMotorMode.MIT & 0x0F) << 1)
        
        # 参数映射计算 (基于常见的 MIT 模式线性映射机制)
        # 注意: 这里的边界值需要根据实际电机的配置(Pos Max, Vel Max等)进行调整，以下提供通用线性映射框架
        # 为了与表格中描述对齐，这里假设已经知道了相应的 Max 值。若未提供具体 Max 值，你需要根据电机手册替换下面的 MAX 常量。
        POS_MAX = 180.0    # 假设最大位置为 180度
        VEL_MAX = 4000.0   # 假设最大速度为 4000 RPM
        KP_MAX = 500.0     # 表格中明确 Kp [0~500] 对应 [0~4095]
        KD_MAX = 5.0       # 表格中明确 Kd [0~5] 对应 [0~4095]
        T_MAX = 20.0       # 假设最大扭矩为 20 Nm
        
        def map_val(val, val_min, val_max, int_min, int_max):
            val = max(val_min, min(val_max, val))
            return int((val - val_min) * (int_max - int_min) / (val_max - val_min) + int_min)

        pos_int = map_val(pos, -POS_MAX, POS_MAX, 0, 65535)
        vel_int = map_val(vel, -VEL_MAX, VEL_MAX, 0, 4095)
        kp_int  = map_val(kp, 0, KP_MAX, 0, 4095)
        kd_int  = map_val(kd, 0, KD_MAX, 0, 4095)
        t_int   = map_val(torque, -T_MAX, T_MAX, 0, 4095)

        data = bytearray(9)
        data[0] = ctrl_byte
        
        # Byte[1~2]: 目标位置 16bit (0~65535)
        data[1] = (pos_int >> 8) & 0xFF
        data[2] = pos_int & 0xFF
        
        # Byte[3]: 目标速度高8位 (12bit中的高8位)
        data[3] = (vel_int >> 4) & 0xFF
        
        # Byte[4]: 目标速度低4位 (Bit7:4) + Kp高4位 (Bit3:0)
        data[4] = ((vel_int & 0x0F) << 4) | ((kp_int >> 8) & 0x0F)
        
        # Byte[5]: Kp低8位
        data[5] = kp_int & 0xFF
        
        # Byte[6]: Kd高8位 (12bit中的高8位)
        data[6] = (kd_int >> 4) & 0xFF
        
        # Byte[7]: Kd低4位 (Bit7:4) + 目标力矩高4位 (Bit3:0)
        data[7] = ((kd_int & 0x0F) << 4) | ((t_int >> 8) & 0x0F)
        
        # Byte[8]: 目标力矩低8位
        data[8] = t_int & 0xFF
        
        return list(data)

    @classmethod
    def encode_multi_mit_control(cls, motor_cmds: List[Dict]) -> Tuple[int, List[int]]:
        """
        打包【MIT模式下执行器多控报文】(广播指令同时控制最多6个电机)
        CAN ID: 0x210, DLC: 64
        
        :param motor_cmds: 包含多个MIT电机控制参数字典的列表，最大长度为 6。
                           每个字典需包含: dev_id, pos, vel, kp, kd, torque, (可选: enable, brake_release, clear_error)
        :return: (0x210, data_list[64])
        """
        if len(motor_cmds) > 6:
            raise ValueError("MIT多控报文最多同时控制 6 个电机")
            
        can_id = 0x210
        data = bytearray(64)
        
        for i, cmd in enumerate(motor_cmds):
            payload = cls._build_single_mit_payload(
                pos=cmd.get('pos', 0.0),
                vel=cmd.get('vel', 0.0),
                kp=cmd.get('kp', 0.0),
                kd=cmd.get('kd', 0.0),
                torque=cmd.get('torque', 0.0),
                enable=cmd.get('enable', True),
                brake_release=cmd.get('brake_release', True),
                clear_error=cmd.get('clear_error', False)
            )
            # 填入分包区域 (每个分包 9 字节, 放在 0~53 字节)
            data[i*9 : (i+1)*9] = payload
            # 填入对应的执行器 ID (放在 56~61 字节)
            data[56 + i] = cmd.get('dev_id', 0) & 0xFF
            
        return can_id, list(data)

    @classmethod
    def decode_feedback(cls, can_id: int, data: List[int]) -> Dict:
        """
        解析【执行器反馈报文】(执行器发给上位机)
        
        :param can_id: CAN ID (应该为 0x300 | Dev_ID)
        :param data: CAN数据列表 (长度应为 12 bytes)
        :return: 包含所有解析参数的字典
        """
        if (can_id & 0xF00) != 0x300:
            raise ValueError(f"不是标准的反馈报文ID: 0x{can_id:03X}")
            
        if len(data) < 12:
            raise ValueError(f"反馈数据长度不足 12 字节，当前长度: {len(data)}")
            
        dev_id = can_id & 0x0FF
        
        # 使用 struct 解包大端 (Big-Endian) 的 5 个 int16 数据
        # data[0:10] 对应 pos_int, vel_int, iq_int, err_code, temp_int
        pos_int, vel_int, iq_int, err_code, temp_int = struct.unpack('>hhhhh', bytes(data[0:10]))
        
        mode = data[10]
        status_byte = data[11]
        
        # 解析状态字节
        enable_state = (status_byte >> 7) & 0x01
        brake_state  = (status_byte >> 6) & 0x01
        error_state  = (status_byte >> 5) & 0x01
        pos_reached  = (status_byte >> 4) & 0x01
        
        return {
            "dev_id": dev_id,
            "position_deg": cls.pos_int_to_deg(pos_int),  # 负载端实际位置 (度)
            "velocity_rpm": vel_int,                      # 电机端实际速度 (RPM)
            "current_ma": iq_int,                         # 实际电流 (mA)
            "error_code": err_code,                       # 错误代码
            "temperature_c": temp_int * 0.1,              # 电机线圈温度 (℃)
            "mode": mode,                                 # 当前控制模式
            "status": {
                "enabled": bool(enable_state),            # 使能状态
                "brake_released": bool(brake_state),      # 抱闸状态 (True=释放/工作, False=吸合/抱死)
                "error": bool(error_state),               # 报错状态
                "position_reached": bool(pos_reached)     # 位置到位状态
            },
            "raw_pos_int": pos_int                        # 原始位置数据(-32768~32767)
        }

    @staticmethod
    def encode_sync_frame() -> Tuple[int, List[int]]:
        """
        打包【同步报文】
        :return: (can_id, data_list) -> (0x80, [])
        """
        return 0x80, []
