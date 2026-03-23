import argparse
import json
from typing import Dict

from foldmotor_config_protocol import FoldMotorConfigProtocol, PARAMETERS


def _create_protocol(args: argparse.Namespace) -> FoldMotorConfigProtocol:
    return FoldMotorConfigProtocol(
        node_id=args.node_id,
        channel=args.channel,
        bustype=args.bustype,
        bitrate=args.bitrate,
    )


def run_query(args: argparse.Namespace) -> Dict[str, object]:
    protocol = _create_protocol(args)
    protocol.connect()
    try:
        return protocol.query_runtime_summary()
    finally:
        protocol.disconnect()


def run_config(args: argparse.Namespace) -> Dict[str, object]:
    protocol = _create_protocol(args)
    protocol.connect()
    try:
        for item in args.write or []:
            key, value = item.split("=", 1)
            protocol.write_param(key, int(value))
        out: Dict[str, object] = {"written": args.write or []}
        if args.enable:
            protocol.enable_motor()
            out["enable"] = True
        if args.set_zero:
            protocol.set_zero_position()
            out["set_zero"] = True
        if args.save_flash:
            protocol.save_parameters_to_flash()
            out["save_flash"] = True
        return out
    finally:
        protocol.disconnect()


def run_frame_demo(args: argparse.Namespace) -> Dict[str, object]:
    key = args.key
    definition = PARAMETERS[key]
    read_id, read_data = FoldMotorConfigProtocol.build_sdo_upload_frame(args.node_id, definition.index, definition.subindex)
    result: Dict[str, object] = {"read_frame": {"can_id": f"0x{read_id:03X}", "data": read_data.hex(' ').upper()}}
    if args.value is not None:
        write_id, write_data = FoldMotorConfigProtocol.build_sdo_download_frame(
            args.node_id, definition.index, definition.subindex, definition.data_type, args.value
        )
        result["write_frame"] = {"can_id": f"0x{write_id:03X}", "data": write_data.hex(' ').upper()}
    return result


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="折叠机构电机 CANopen 协议测试脚本")
    parser.add_argument("--node-id", type=int, default=1)
    parser.add_argument("--channel", type=str, default="can0")
    parser.add_argument("--bustype", type=str, default="socketcan")
    parser.add_argument("--bitrate", type=int, default=1000000)
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("query", help="查询常用运行参数")

    p_cfg = sub.add_parser("config", help="批量配置参数")
    p_cfg.add_argument("--write", action="append", help="格式: key=value，可重复")
    p_cfg.add_argument("--enable", action="store_true")
    p_cfg.add_argument("--set-zero", action="store_true")
    p_cfg.add_argument("--save-flash", action="store_true")

    p_frame = sub.add_parser("frame-demo", help="生成SDO读写帧用于自定义协议联调")
    p_frame.add_argument("key", choices=sorted(PARAMETERS.keys()))
    p_frame.add_argument("--value", type=int)
    return parser


def main() -> None:
    parser = build_parser()
    args = parser.parse_args()
    if args.command == "query":
        output = run_query(args)
    elif args.command == "config":
        output = run_config(args)
    elif args.command == "frame-demo":
        output = run_frame_demo(args)
    else:
        raise ValueError(args.command)
    print(json.dumps(output, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
