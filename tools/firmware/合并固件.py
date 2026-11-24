#!/usr/bin/env python3
"""生成带 Flash 身份的首次烧录固件，分类导出 Boot、App、完整镜像。"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import struct


def ihex(segments):
    lines = []
    upper = None
    def record(address, kind, data):
        raw = bytes((len(data), address >> 8, address & 255, kind)) + data
        lines.append(':' + (raw + bytes((-sum(raw) & 255,))).hex().upper())
    for address, data in sorted(segments):
        for offset in range(0, len(data), 16):
            absolute = address + offset
            if absolute >> 16 != upper:
                upper = absolute >> 16
                record(0, 4, struct.pack('>H', upper))
            record(absolute & 65535, 0, data[offset:offset + 16])
    record(0, 1, b'')
    return '\n'.join(lines) + '\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('build', type=Path)
    parser.add_argument('--hand', type=int, choices=(0, 1), default=0, help='完整固件中的初始手别，0右手1左手')
    parser.add_argument('--slot', type=int, choices=range(0, 6), default=0)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    boot = (args.build / 'O30i_GD32F503_Boot.bin').read_bytes()
    app = (args.build / 'O30i_GD32F503.bin').read_bytes()
    assert 8 <= len(boot) <= 0x8000 and 8 <= len(app) <= 0x3AFF0, '固件分区越界'
    for data, begin, end in ((boot, 0x08000000, 0x08008000), (app, 0x08008000, 0x08043000)):
        sp, reset = struct.unpack_from('<II', data)
        assert 0x20000000 <= sp <= 0x2000FC00 and sp % 8 == 0, '固件栈地址无效'
        assert reset & 1 and begin <= (reset & ~1) < end, '固件复位向量分区无效'
    identity = (struct.pack('<IBBBB', 0x4F334943, args.hand, args.hand ^ 255, args.slot, args.slot ^ 255)
                if args.slot else bytes([255]) * 8)
    device_id = 4 * args.slot - 1 if args.slot else 99
    programmed_id = (22 - device_id if args.hand else device_id) if args.slot else 99
    hand_label = "左手" if args.hand else "右手"
    # 完整固件用于首次部署或重新分配身份；清除暂存元数据，避免旧升级镜像覆盖刚烧录的应用。
    segments = [(0x08000000, boot), (0x08008000, app),
                (0x0807DFF0, bytes(16)), (0x0807F000, identity)]
    combined = bytearray(b'\xff' * 0x7F008)
    for address, data in segments:
        combined[address - 0x08000000:address - 0x08000000 + len(data)] = data
    (args.build / 'O30i_GD32F503_Full.bin').write_bytes(combined)
    (args.build / 'O30i_GD32F503_Full.hex').write_text(ihex(segments))
    if args.output is None:
        return
    output = args.output
    for folder, name in (('完整固件', 'O30i_GD32F503_Full'), ('App单固件', 'O30i_GD32F503'),
                         ('Boot单固件', 'O30i_GD32F503_Boot')):
        dest = output / folder
        dest.mkdir(parents=True, exist_ok=True)
        for extension in ('.bin', '.hex', '.elf'):
            source = args.build / (name + extension)
            if source.exists():
                shutil.copy2(source, dest / source.name)
    dest = output / '身份参数'
    dest.mkdir(parents=True, exist_ok=True)
    (dest / '身份.bin').write_bytes(identity)
    (dest / '身份.hex').write_text(ihex([(0x0807F000, identity)]))
    files = {str(p.relative_to(output)): hashlib.sha256(p.read_bytes()).hexdigest()
             for p in output.rglob('*') if p.suffix in ('.bin', '.hex', '.elf')}
    (output / '固件清单.json').write_text(json.dumps({
        '默认左右手': hand_label + '（上位机可切换）', '出厂手别': args.hand, '烧录ID': programmed_id,
        '电机序号': args.slot, '基础ID': device_id, '左手ID': 22 - device_id if args.slot else 99,
        '身份地址': '0x0807F000', 'App地址': '0x08008000', 'Boot地址': '0x08000000',
        '完整BIN长度': len(combined), 'SHA256': files,
    }, ensure_ascii=False, indent=2) + '\n')
    (output / '烧录说明.txt').write_text(
        f'{hand_label} 电机{args.slot}，基础ID={device_id}，本次烧录后ID={programmed_id}。\n'
        '首次部署/重新分配基础ID：使用完整固件 HEX（包含 Boot、App、身份及清除升级元数据）。\n'
        '完整 BIN 起始地址 0x08000000，包含填充区，会覆盖暂存区及外环增益页，限首次部署。\n'
        '普通应用升级：只使用 App单固件，不改变已有 Flash 身份。\n'
        'App BIN 地址 0x08008000；Boot BIN 地址 0x08000000。HEX 自带地址。\n'
        '单独更新 Boot 或 App 均保留有效身份；通用程序空白身份使用 ID99，等待分配电机序号。\n'
        '左右手通过上位机寄存器0x1A配置，0右手、1左手；复位后 App 与 Boot 共用新 ID。\n'
        '仅擦除身份页 0x0807F000 后才写入新身份，勿整片擦除以免丢失其他参数。\n', encoding='utf-8-sig')


if __name__ == '__main__':
    main()
