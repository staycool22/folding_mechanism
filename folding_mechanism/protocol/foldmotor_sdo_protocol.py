from __future__ import annotations

import argparse
import json
from dataclasses import dataclass
from typing import Dict, Iterable, Optional, Tuple

try:
    import canopen
    from canopen.objectdictionary import ObjectDictionary
except Exception:
    canopen = None
    ObjectDictionary = None


@dataclass(frozen=True)
class ParameterDefinition:
    key: str
    cn_name: str
    index: int
    subindex: int
    access: str
    data_type: str
    default: Optional[int]
    min_value: Optional[int]
    max_value: Optional[int]
    unit: str
    description: str


class DS402Mode:
    PROFILE_POSITION = 1
    PROFILE_VELOCITY = 3
    CYCLIC_SYNC_POSITION = 8
    CYCLIC_SYNC_VELOCITY = 9
    CYCLIC_SYNC_TORQUE = 10


ERROR_BITS: Dict[int, str] = {
    0x0001: "过压",
    0x0002: "欠压",
    0x0004: "过温报错",
    0x0008: "堵转",
    0x0010: "过载",
    0x0020: "保护/采样异常",
    0x0040: "正限位保护",
    0x0080: "负限位保护",
    0x0100: "编码器读数/通信异常",
    0x0200: "超过最大速度",
    0x0400: "上电初始化失败",
    0x1000: "位置误差过大",
    0x2000: "编码器故障",
}


PARAMETERS: Dict[str, ParameterDefinition] = {
    "can_node_id": ParameterDefinition("can_node_id", "CAN节点ID", 0x2530, 0x00, "RW", "UINT32", 1, 1, 127, "-", "修改完成后需要重启生效"),
    "can_baudrate": ParameterDefinition("can_baudrate", "CAN数据段通讯波特率", 0x2540, 0x00, "RW", "UINT32", 1, 1, 3, "-", "1-5M, 2-4M, 3-2M, 4-1M"),
    "zero_set": ParameterDefinition("zero_set", "设置电机输出端零位", 0x2531, 0x00, "RW", "UINT32", 0, 0, 2, "-", "电机失能状态写1"),
    "torqueflux_p": ParameterDefinition("torqueflux_p", "电流环P参数", 0x2532, 0x00, "RW", "UINT32", None, 0, 32768, "-", ""),
    "torqueflux_i": ParameterDefinition("torqueflux_i", "电流环I参数", 0x2533, 0x00, "RW", "UINT32", None, 0, 32768, "-", ""),
    "velocity_p": ParameterDefinition("velocity_p", "速度环P参数", 0x2534, 0x00, "RW", "UINT32", None, 0, 32768, "-", ""),
    "velocity_i": ParameterDefinition("velocity_i", "速度环I参数", 0x2535, 0x00, "RW", "UINT32", None, 0, 32768, "-", ""),
    "position_p": ParameterDefinition("position_p", "位置环P参数", 0x2536, 0x00, "RW", "UINT32", None, 0, 32768, "-", ""),
    "position_i": ParameterDefinition("position_i", "位置环I参数", 0x2537, 0x00, "RW", "UINT32", None, 0, 32768, "-", ""),
    "max_torque": ParameterDefinition("max_torque", "电机峰值电流", 0x2538, 0x00, "RW", "UINT32", None, 0, 32768, "mA", ""),
    "flash_code": ParameterDefinition("flash_code", "Flash保存参数代码", 0x2539, 0x00, "RW", "UINT32", 0, 0, 4294967295, "-", "1-写Flash,2-正限位,4-负限位"),
    "mos_temperature": ParameterDefinition("mos_temperature", "驱动器温度", 0x2662, 0x00, "RO", "UINT32", None, -400, 1500, "0.1°", ""),
    "motor_temperature": ParameterDefinition("motor_temperature", "电机线圈温度", 0x2663, 0x00, "RO", "UINT32", None, -400, 1500, "0.1°", ""),
    "error_code": ParameterDefinition("error_code", "错误码", 0x603F, 0x00, "RO", "UNS16", 0, 0, 65535, "-", ""),
    "controlword": ParameterDefinition("controlword", "402控制字", 0x6040, 0x00, "RW", "UNS16", 0, 0, 65535, "-", ""),
    "statusword": ParameterDefinition("statusword", "402状态字", 0x6041, 0x00, "RO", "UNS16", 0, 0, 65535, "-", ""),
    "torque_target": ParameterDefinition("torque_target", "电流环目标值", 0x6071, 0x00, "RW", "INTEGER16", 0, -32768, 32767, "mA", ""),
    "current_actual": ParameterDefinition("current_actual", "电流当前值", 0x6078, 0x00, "RO", "INTEGER16", 0, -32768, 32767, "mA", ""),
    "bus_voltage_actual": ParameterDefinition("bus_voltage_actual", "母线电压当前值", 0x6079, 0x00, "RO", "UNS32", 0, 0, 4294967295, "0.1V", ""),
    "load_position_target": ParameterDefinition("load_position_target", "负载端位置目标值", 0x607A, 0x00, "RW", "INTEGER32", 0, -32767, 32768, "cnt", ""),
    "load_position_lower_limit": ParameterDefinition("load_position_lower_limit", "负载位置下限", 0x607D, 0x01, "RW", "INTEGER32", -32767, -32767, 32768, "cnt", ""),
    "load_position_upper_limit": ParameterDefinition("load_position_upper_limit", "负载位置上限", 0x607D, 0x02, "RW", "INTEGER32", 32768, -32767, 32768, "cnt", ""),
    "motor_max_speed_rpm": ParameterDefinition("motor_max_speed_rpm", "电机最大转速", 0x6080, 0x00, "RW", "UNS32", 2000, 1, 4294967295, "RPM", ""),
    "profile_velocity": ParameterDefinition("profile_velocity", "负载端轮廓速度", 0x6081, 0x00, "RW", "UNS32", 10, 1, 40, "RPM", ""),
    "profile_acceleration": ParameterDefinition("profile_acceleration", "轮廓加速度", 0x6083, 0x00, "RW", "UNS32", 50, 1, 200, "RPM/S", ""),
    "profile_deceleration": ParameterDefinition("profile_deceleration", "轮廓减速度", 0x6084, 0x00, "RW", "UNS32", 50, 1, 200, "RPM/S", ""),
    "operation_mode": ParameterDefinition("operation_mode", "运行模式指令", 0x6060, 0x00, "RW", "INTEGER8", 0, -128, 127, "-", "1位置 3速度 8CSP 9CSV 10CST"),
    "velocity_target": ParameterDefinition("velocity_target", "速度目标值", 0x60FF, 0x00, "RW", "INTEGER32", 0, -2147483648, 2147483647, "RPM", ""),
    "velocity_actual": ParameterDefinition("velocity_actual", "电机端速度当前值", 0x606C, 0x00, "RO", "INTEGER32", 0, -2147483648, 2147483647, "RPM", ""),
    "load_position_actual": ParameterDefinition("load_position_actual", "负载端位置当前值", 0x6064, 0x00, "RO", "INTEGER32", 0, -32767, 32768, "cnt", ""),
    "load_position_error": ParameterDefinition("load_position_error", "负端位置误差值", 0x60F4, 0x00, "RO", "INTEGER32", 0, -32767, 32768, "cnt", ""),
}


class FoldMotorConfigProtocol:
    def __init__(
        self,
        node_id: int,
        channel: str = "can0",
        bustype: str = "socketcan",
        bitrate: int = 1000000,
    ) -> None:
        self.node_id = node_id
        self.channel = channel
        self.bustype = bustype
        self.bitrate = bitrate
        self._network = None
        self._node = None

    @staticmethod
    def _type_size(data_type: str) -> int:
        if data_type in {"INTEGER8"}:
            return 1
        if data_type in {"UNS16", "INTEGER16"}:
            return 2
        return 4

    @staticmethod
    def _encode_value(data_type: str, value: int) -> bytes:
        size = FoldMotorConfigProtocol._type_size(data_type)
        signed = data_type.startswith("INTEGER")
        return int(value).to_bytes(size, byteorder="little", signed=signed)

    @staticmethod
    def _decode_value(data_type: str, payload: bytes) -> int:
        size = FoldMotorConfigProtocol._type_size(data_type)
        signed = data_type.startswith("INTEGER")
        return int.from_bytes(payload[:size], byteorder="little", signed=signed)

    @staticmethod
    def _validate_range(definition: ParameterDefinition, value: int) -> None:
        if definition.min_value is not None and value < definition.min_value:
            raise ValueError(f"{definition.key} 不能小于 {definition.min_value}")
        if definition.max_value is not None and value > definition.max_value:
            raise ValueError(f"{definition.key} 不能大于 {definition.max_value}")

    @staticmethod
    def list_parameters() -> Iterable[ParameterDefinition]:
        return PARAMETERS.values()

    def connect(self) -> None:
        if canopen is None or ObjectDictionary is None:
            raise RuntimeError("未检测到 canopen 库，请先安装: pip install canopen")
        self._network = canopen.Network()
        self._network.connect(bustype=self.bustype, channel=self.channel, bitrate=self.bitrate)
        self._node = canopen.RemoteNode(self.node_id, ObjectDictionary())
        self._network.add_node(self._node)

    def disconnect(self) -> None:
        if self._network is not None:
            self._network.disconnect()
        self._network = None
        self._node = None

    def _ensure_node(self) -> None:
        if self._node is None:
            raise RuntimeError("尚未连接CANopen网络，请先调用 connect()")

    def read_sdo(self, index: int, subindex: int, data_type: str) -> int:
        self._ensure_node()
        payload = self._node.sdo.upload(index, subindex)
        return self._decode_value(data_type, payload)

    def write_sdo(self, index: int, subindex: int, data_type: str, value: int) -> None:
        self._ensure_node()
        payload = self._encode_value(data_type, value)
        self._node.sdo.download(index, subindex, payload)

    def read_param(self, key: str) -> int:
        definition = PARAMETERS[key]
        return self.read_sdo(definition.index, definition.subindex, definition.data_type)

    def write_param(self, key: str, value: int) -> None:
        definition = PARAMETERS[key]
        if definition.access == "RO":
            raise PermissionError(f"{key} 为只读参数")
        self._validate_range(definition, value)
        self.write_sdo(definition.index, definition.subindex, definition.data_type, value)

    @staticmethod
    def build_sdo_download_frame(node_id: int, index: int, subindex: int, data_type: str, value: int) -> Tuple[int, bytes]:
        size = FoldMotorConfigProtocol._type_size(data_type)
        cs = {1: 0x2F, 2: 0x2B, 4: 0x23}[size]
        payload = FoldMotorConfigProtocol._encode_value(data_type, value).ljust(4, b"\x00")
        frame = bytes([cs, index & 0xFF, (index >> 8) & 0xFF, subindex]) + payload
        return 0x600 + node_id, frame

    @staticmethod
    def build_sdo_upload_frame(node_id: int, index: int, subindex: int) -> Tuple[int, bytes]:
        frame = bytes([0x40, index & 0xFF, (index >> 8) & 0xFF, subindex, 0, 0, 0, 0])
        return 0x600 + node_id, frame

    @staticmethod
    def parse_sdo_upload_response(frame_data: bytes, data_type: str) -> int:
        if len(frame_data) != 8:
            raise ValueError("SDO响应帧长度必须为8字节")
        cs = frame_data[0]
        if cs not in {0x4F, 0x4B, 0x43}:
            raise ValueError(f"不支持的SDO响应命令字: 0x{cs:02X}")
        return FoldMotorConfigProtocol._decode_value(data_type, frame_data[4:8])

    @staticmethod
    def decode_error_code(error_code: int) -> Dict[str, object]:
        active = [desc for bit, desc in ERROR_BITS.items() if error_code & bit]
        return {"raw": error_code, "hex": f"0x{error_code:04X}", "active": active}

    @staticmethod
    def decode_statusword(statusword: int) -> Dict[str, bool]:
        return {
            "ready_to_switch_on": bool(statusword & (1 << 0)),
            "switched_on": bool(statusword & (1 << 1)),
            "operation_enabled": bool(statusword & (1 << 2)),
            "fault": bool(statusword & (1 << 3)),
            "voltage_enabled": bool(statusword & (1 << 4)),
            "quick_stop": bool(statusword & (1 << 5)),
            "switch_on_disabled": bool(statusword & (1 << 6)),
            "warning": bool(statusword & (1 << 7)),
            "target_reached": bool(statusword & (1 << 10)),
        }

    def set_operation_mode(self, mode: int) -> None:
        self.write_param("operation_mode", mode)

    def send_controlword(self, value: int) -> None:
        self.write_param("controlword", value)

    def enable_motor(self) -> None:
        for value in (0x0006, 0x0007, 0x000F):
            self.send_controlword(value)

    def stop_motion(self) -> None:
        self.send_controlword(0x000F)

    def move_absolute_position(self, target_cnt: int, velocity_rpm: int, accel_rpms: int, decel_rpms: int) -> None:
        self.set_operation_mode(DS402Mode.PROFILE_POSITION)
        self.write_param("profile_acceleration", accel_rpms)
        self.write_param("profile_deceleration", decel_rpms)
        self.write_param("profile_velocity", velocity_rpm)
        self.write_param("load_position_target", target_cnt)
        self.send_controlword(0x004F)

    def set_velocity_mode_target(self, target_rpm: int, accel_rpms: int, decel_rpms: int) -> None:
        self.set_operation_mode(DS402Mode.PROFILE_VELOCITY)
        self.write_param("profile_acceleration", accel_rpms)
        self.write_param("profile_deceleration", decel_rpms)
        self.write_param("velocity_target", target_rpm)

    def set_current_mode_target(self, target_ma: int) -> None:
        self.set_operation_mode(DS402Mode.CYCLIC_SYNC_TORQUE)
        self.write_param("torque_target", target_ma)

    def set_zero_position(self) -> None:
        self.write_param("zero_set", 1)

    def save_parameters_to_flash(self) -> None:
        self.write_param("flash_code", 1)

    def set_positive_limit_from_current_position(self) -> None:
        self.write_param("flash_code", 2)

    def set_negative_limit_from_current_position(self) -> None:
        self.write_param("flash_code", 4)

    def query_runtime_summary(self) -> Dict[str, object]:
        statusword = self.read_param("statusword")
        error_code = self.read_param("error_code")
        return {
            "statusword_raw": statusword,
            "statusword": self.decode_statusword(statusword),
            "error_code": self.decode_error_code(error_code),
            "load_position_actual": self.read_param("load_position_actual"),
            "velocity_actual_rpm": self.read_param("velocity_actual"),
            "current_actual_ma": self.read_param("current_actual"),
            "bus_voltage_0_1v": self.read_param("bus_voltage_actual"),
            "mos_temperature_0_1c": self.read_param("mos_temperature"),
            "motor_temperature_0_1c": self.read_param("motor_temperature"),
            "operation_mode": self.read_param("operation_mode"),
        }


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Fold Motor CANopen 配置协议工具")
    parser.add_argument("--node-id", type=int, default=1)
    parser.add_argument("--channel", type=str, default="can0")
    parser.add_argument("--bustype", type=str, default="socketcan")
    parser.add_argument("--bitrate", type=int, default=1000000)
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("query")
    sub.add_parser("enable")
    sub.add_parser("stop")
    sub.add_parser("set-zero")
    sub.add_parser("save-flash")
    sub.add_parser("list-params")

    p_read = sub.add_parser("read-param")
    p_read.add_argument("key", type=str)

    p_write = sub.add_parser("write-param")
    p_write.add_argument("key", type=str)
    p_write.add_argument("value", type=int)

    p_pos = sub.add_parser("move-pos")
    p_pos.add_argument("--target-cnt", type=int, required=True)
    p_pos.add_argument("--vel-rpm", type=int, default=10)
    p_pos.add_argument("--acc-rpms", type=int, default=50)
    p_pos.add_argument("--dec-rpms", type=int, default=50)

    p_vel = sub.add_parser("set-vel")
    p_vel.add_argument("--target-rpm", type=int, required=True)
    p_vel.add_argument("--acc-rpms", type=int, default=1000)
    p_vel.add_argument("--dec-rpms", type=int, default=1000)

    p_cur = sub.add_parser("set-current")
    p_cur.add_argument("--target-ma", type=int, required=True)

    p_frame = sub.add_parser("build-frame")
    p_frame.add_argument("key", type=str)
    p_frame.add_argument("--value", type=int)
    p_frame.add_argument("--rw", choices=["read", "write"], default="read")
    return parser


def main() -> None:
    parser = _build_parser()
    args = parser.parse_args()

    if args.cmd == "list-params":
        rows = []
        for item in FoldMotorConfigProtocol.list_parameters():
            rows.append(
                {
                    "key": item.key,
                    "cn_name": item.cn_name,
                    "index": f"0x{item.index:04X}",
                    "subindex": f"0x{item.subindex:02X}",
                    "access": item.access,
                    "data_type": item.data_type,
                }
            )
        print(json.dumps(rows, ensure_ascii=False, indent=2))
        return

    if args.cmd == "build-frame":
        definition = PARAMETERS[args.key]
        if args.rw == "read":
            can_id, data = FoldMotorConfigProtocol.build_sdo_upload_frame(args.node_id, definition.index, definition.subindex)
        else:
            if args.value is None:
                raise ValueError("write 模式必须提供 --value")
            can_id, data = FoldMotorConfigProtocol.build_sdo_download_frame(
                args.node_id, definition.index, definition.subindex, definition.data_type, args.value
            )
        print(json.dumps({"can_id": f"0x{can_id:03X}", "data_hex": data.hex(" ").upper()}, ensure_ascii=False, indent=2))
        return

    protocol = FoldMotorConfigProtocol(
        node_id=args.node_id,
        channel=args.channel,
        bustype=args.bustype,
        bitrate=args.bitrate,
    )
    protocol.connect()
    try:
        if args.cmd == "query":
            print(json.dumps(protocol.query_runtime_summary(), ensure_ascii=False, indent=2))
        elif args.cmd == "enable":
            protocol.enable_motor()
            print("ok")
        elif args.cmd == "stop":
            protocol.stop_motion()
            print("ok")
        elif args.cmd == "set-zero":
            protocol.set_zero_position()
            print("ok")
        elif args.cmd == "save-flash":
            protocol.save_parameters_to_flash()
            print("ok")
        elif args.cmd == "read-param":
            value = protocol.read_param(args.key)
            print(json.dumps({"key": args.key, "value": value}, ensure_ascii=False, indent=2))
        elif args.cmd == "write-param":
            protocol.write_param(args.key, args.value)
            print("ok")
        elif args.cmd == "move-pos":
            protocol.move_absolute_position(args.target_cnt, args.vel_rpm, args.acc_rpms, args.dec_rpms)
            print("ok")
        elif args.cmd == "set-vel":
            protocol.set_velocity_mode_target(args.target_rpm, args.acc_rpms, args.dec_rpms)
            print("ok")
        elif args.cmd == "set-current":
            protocol.set_current_mode_target(args.target_ma)
            print("ok")
    finally:
        protocol.disconnect()


if __name__ == "__main__":
    main()
