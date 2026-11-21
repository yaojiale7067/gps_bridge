# -*- coding: utf-8 -*-
import sys, struct
sys.stdout.reconfigure(encoding="utf-8", errors="backslashreplace")


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if (crc & 1) else (crc >> 1)
    return crc & 0xFFFF


def frame(cmd, seq, payload):
    body = bytes([cmd, seq, len(payload) & 0xFF, (len(payload) >> 8) & 0xFF]) + payload
    c = crc16(body)
    return bytes([0xAA, 0x55]) + body + bytes([c & 0xFF, c >> 8])


def stats_payload(rx_frames=0, uptime=0):
    st = struct.pack("<IIIHHHHII", 0, 0, 0, 0, 0, 0, 0, rx_frames, uptime)
    return bytes([0x00]) + st


print("=== GET_STATS 应答: 用不同 uptime 重算, 看哪个 CRC 是 47 F1 ===")
for uptime in (0, 1, 100, 200, 300, 500, 1000, 2000, 5000):
    f = frame(0xB0, 0x04, stats_payload(rx_frames=4, uptime=uptime))
    mark = "  <== 匹配 47 F1" if f[-2:] == bytes([0x47, 0xF1]) else ""
    print("  uptime=%-5d  CRC %02X %02X%s" % (uptime, f[-2], f[-1], mark))

print()
print("=== 用你给的原始字节直接复核 ===")
raw = bytes.fromhex(
    "AA55B0041D00"
    "00000000" "00000000" "00000000"
    "0000" "0000" "0000" "0000"
    "04000000"
    "00000000"
    "47F1")
print("  总长 %d 字节 (期望 6+29+2=37)" % len(raw))
calc = crc16(raw[2:-2])
got = raw[-2] | (raw[-1] << 8)
print("  重算 CRC = %04X, 帧内 = %04X -> %s" % (
    calc, got, "一致, 帧是真的" if calc == got else "不一致"))
print("  uptime 字段 = %d" % struct.unpack_from("<I", raw, 6 + 25)[0])
print("  rx_frames  = %d" % struct.unpack_from("<I", raw, 6 + 21)[0])

print()
print("=== GET_FIX 应答复核 ===")
fixraw = bytes.fromhex(
    "AA55A0032500" + "00" + "00" * 32 + "FFFFFFFF" + "6F6E")
print("  总长 %d 字节 (期望 6+37+2=45)" % len(fixraw))
print("  重算 CRC = %04X" % crc16(fixraw[2:-2]))
print("  fix=0 dim=0 sats=0 hdop=0, lat/lon/alt/spd/crs/utc 全 0, age=0xFFFFFFFF")
