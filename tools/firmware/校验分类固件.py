#!/usr/bin/env python3
"""独立核对分类目录中的 HEX 校验和、烧录地址、身份记录、BIN 内容与文件摘要。"""
import hashlib
import json
from pathlib import Path
import struct
import sys


def read_hex(path):
    result = {}
    upper = 0
    eof = False
    for line in path.read_text().splitlines():
        assert not eof and line.startswith(':'), f'{path} 格式错误'
        record = bytes.fromhex(line[1:])
        length = record[0]
        assert len(record) == length + 5 and sum(record) & 255 == 0, f'{path} 校验错误'
        address = int.from_bytes(record[1:3], 'big')
        kind = record[3]
        data = record[4:-1]
        if kind == 4:
            upper = int.from_bytes(data, 'big') << 16
        elif kind == 0:
            for offset, value in enumerate(data):
                absolute = upper + address + offset
                assert absolute not in result, f'{path} 地址重叠'
                result[absolute] = value
        elif kind == 1:
            eof = True
        else:
            assert kind in (3, 5), f'{path} 未支持的记录类型'
    assert eof
    return result


def verify(root):
    found = [root / '固件清单.json'] if (root / '固件清单.json').exists() else list(root.glob('*/固件清单.json'))
    grouped = not found
    if grouped:
        found = list(root.glob('*/*/固件清单.json'))
    assert found, '未找到固件清单'
    identities = set()
    for manifest in found:
        folder = manifest.parent
        info = json.loads(manifest.read_text())
        hand = info.get('出厂手别', 0)
        slot = info['电机序号']
        assert slot in range(0, 6) and hand in (0, 1)
        expected_id = (23 - 4 * slot if hand else 4 * slot - 1) if slot else 99
        assert info['基础ID'] == (4 * slot - 1 if slot else 99)
        assert info.get('烧录ID', expected_id) == expected_id
        identity = (folder / '身份参数/身份.bin').read_bytes()
        if slot:
            assert struct.unpack('<IBBBB', identity) == (0x4F334943, hand, hand ^ 255, slot, slot ^ 255)
        else:
            assert identity == bytes([255]) * 8
        identities.add((hand, slot))
        for file, digest in info['SHA256'].items():
            assert hashlib.sha256((folder / file).read_bytes()).hexdigest() == digest
        full = (folder / '完整固件/O30i_GD32F503_Full.bin').read_bytes()
        for sub, name, base in (('App单固件', 'O30i_GD32F503', 0x08008000),
                                ('Boot单固件', 'O30i_GD32F503_Boot', 0x08000000)):
            binary = (folder / sub / (name + '.bin')).read_bytes()
            assert full[base - 0x08000000:base - 0x08000000 + len(binary)] == binary
            mapping = read_hex(folder / sub / (name + '.hex'))
            assert all(base <= address < base + len(binary) and binary[address - base] == value
                       for address, value in mapping.items())
            assert not any(0x0807DFF0 <= address for address in mapping), '单固件不能包含身份和升级元数据'
        assert full[0x7F000:0x7F008] == identity
        assert full[0x7DFF0:0x7E000] == bytes(16)
        mapping = read_hex(folder / '完整固件/O30i_GD32F503_Full.hex')
        assert all(full[address - 0x08000000] == value for address, value in mapping.items())
        assert all(mapping[0x0807F000 + i] == v for i, v in enumerate(identity))
        assert not any(0x0807E000 <= address < 0x0807F000 for address in mapping), '稀疏完整 HEX 不覆盖增益页'
        print(f'{"左手" if hand else "右手"} 电机{slot} ID{expected_id}：校验通过')
    if grouped:
        assert identities == {(hand, slot) for hand in (0, 1) for slot in range(1, 6)}
    elif len(found) > 1:
        assert {(0, slot) for slot in range(1, 6)} <= identities


if __name__ == '__main__':
    verify(Path(sys.argv[1] if len(sys.argv) > 1 else '固件输出/Release'))
