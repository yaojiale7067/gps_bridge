#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gps_console.py - STM32F103 GPS 桥的 PC 端主机工具

把 CH340 插到 STM32 的 PA9/PA10（USART1），电脑就等价于 ESP32 主机，
发的是同一套二进制帧，可以配置 GPS、取定位、开周期上报、看诊断计数。

依赖: pip install pyserial

用法:
    python gps_console.py                      自动找串口, 进交互
    python gps_console.py -p COM5              指定串口
    python gps_console.py -p COM5 -c ping      执行一条命令就退出
    python gps_console.py -p COM5 stream 200   开 5Hz 上报
    python gps_console.py --selftest           无硬件自检(协议编解码)
    python gps_console.py -p COM5 mon          只监视, 不发送

交互命令:
    ping / ver / cfg / stats / clear / reset
    fix                         取一次定位
    stream <ms> | stream off    开/关周期上报
    rate <100|200|500|1000>     设 GPS 更新率
    baud <n>                    设 GPS 波特率(模块和软串口一起切)
    mode <1|2|3>                星座: 1=GPS 2=北斗 3=双模
    proto <1|2>                 模块协议: 1=CASIC 2=u-blox
    save                        写模块 Flash
    raw [len]                   最近一帧 NMEA 原文
    mon                         只监视(HEX), Ctrl+C 退出
    hex <AA 55 ...>             原样发送字节
    seq                         开关 SEQ 打印
    quit
"""

import sys
import time
import struct
import argparse
import threading

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("缺少 pyserial, 先执行:  python -m pip install pyserial")
    sys.exit(1)

# Windows 控制台中文
if sys.platform == "win32":
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

# ============================================================================
# 协议常量 (必须与 link.h 保持一致)
# ============================================================================
SYNC1, SYNC2 = 0xAA, 0x55
REPLY_FLAG = 0x80

CMD_PING        = 0x01
CMD_GET_VERSION = 0x02
CMD_SOFT_RESET  = 0x03
CMD_SET_BAUD    = 0x10
CMD_SET_RATE    = 0x11
CMD_SET_MODE    = 0x12
CMD_SAVE_CFG    = 0x13
CMD_RAW_CMD     = 0x14
CMD_SET_PROTO   = 0x15
CMD_GET_CFG     = 0x16
CMD_GET_FIX     = 0x20
CMD_FIX_REPORT  = 0x21
CMD_STREAM_ON   = 0x22
CMD_STREAM_OFF  = 0x23
CMD_GET_RAW     = 0x24
CMD_GET_STATS   = 0x30
CMD_CLEAR_STATS = 0x31

CMD_NAME = {
    CMD_PING: "PING", CMD_GET_VERSION: "GET_VERSION", CMD_SOFT_RESET: "SOFT_RESET",
    CMD_SET_BAUD: "SET_BAUD", CMD_SET_RATE: "SET_RATE", CMD_SET_MODE: "SET_MODE",
    CMD_SAVE_CFG: "SAVE_CFG", CMD_RAW_CMD: "RAW_CMD", CMD_SET_PROTO: "SET_PROTO",
    CMD_GET_CFG: "GET_CFG", CMD_GET_FIX: "GET_FIX", CMD_FIX_REPORT: "FIX_REPORT",
    CMD_STREAM_ON: "STREAM_ON", CMD_STREAM_OFF: "STREAM_OFF", CMD_GET_RAW: "GET_RAW",
    CMD_GET_STATS: "GET_STATS", CMD_CLEAR_STATS: "CLEAR_STATS",
}

STATUS = {
    0x00: "OK", 0x01: "UNKNOWN_CMD", 0x02: "BAD_LEN", 0x03: "BAD_PARAM",
    0x04: "GPS_FAIL", 0x05: "NO_FIX", 0x06: "BUSY", 0x07: "UNSUPPORTED",
}

# 36 字节, 小端, 无 padding:
#   4×u8 (fix,dim,sats,hdop) + 5×i32 (lat,lon,alt,spd,crs)
#   + u32 utc + u16 year + 2×u8 (month,day) + u32 age
FIX_FMT = "<BBBBiiiiiIHBBI"
FIX_LEN = 36

assert struct.calcsize(FIX_FMT) == FIX_LEN, "fix 结构对齐错误"


# ============================================================================
# 编解码
# ============================================================================
def crc16(data: bytes) -> int:
    """CRC-16/MODBUS: poly 0xA001, init 0xFFFF"""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if (crc & 1) else (crc >> 1)
    return crc & 0xFFFF


def build_frame(cmd: int, seq: int, payload: bytes = b"") -> bytes:
    body = bytes([cmd, seq, len(payload) & 0xFF, (len(payload) >> 8) & 0xFF]) + payload
    c = crc16(body)
    return bytes([SYNC1, SYNC2]) + body + bytes([c & 0xFF, (c >> 8) & 0xFF])


class FrameParser:
    """流式解帧, 不假设一次 read 能拿到完整帧"""

    def __init__(self):
        self.buf = bytearray()
        self.bad_crc = 0
        self.dropped = 0

    def feed(self, data: bytes):
        self.buf += data
        out = []
        while len(self.buf) >= 6:
            if self.buf[0] != SYNC1 or self.buf[1] != SYNC2:
                # 跳到下一个可能的同步头
                idx = self.buf.find(bytes([SYNC1]), 1)
                if idx < 0:
                    self.dropped += len(self.buf)
                    self.buf.clear()
                    return out
                self.dropped += idx
                del self.buf[:idx]
                continue
            length = self.buf[4] | (self.buf[5] << 8)
            if length > 128:
                self.dropped += 1
                del self.buf[:1]
                continue
            total = 6 + length + 2
            if len(self.buf) < total:
                break
            body = bytes(self.buf[2:6 + length])
            got = self.buf[total - 2] | (self.buf[total - 1] << 8)
            if crc16(body) != got:
                self.bad_crc += 1
                del self.buf[:1]
                continue
            out.append((self.buf[2], self.buf[3], bytes(self.buf[6:6 + length])))
            del self.buf[:total]
        return out


# ============================================================================
# 显示
# ============================================================================
def fmt_coord(e7: int, pos_hemi: str, neg_hemi: str) -> str:
    hemi = pos_hemi if e7 >= 0 else neg_hemi
    v = abs(e7)
    deg = v // 10_000_000
    minutes = (v % 10_000_000) * 60.0 / 10_000_000
    width = 2 if pos_hemi == "N" else 3
    return f"{deg:0{width}d}°{minutes:07.4f}'{hemi}"


def show_fix(p: bytes, tag="FIX"):
    (fix, dim, sats, hdop, lat, lon, alt, spd, crs,
     utc, year, mon, day, age) = struct.unpack(FIX_FMT, p)

    dim_s = {0: "--", 2: "2D", 3: "3D"}.get(dim, "?")
    fix_s = {0: "no-fix", 1: "single", 2: "dgps", 4: "rtk-fix", 5: "rtk-float"}.get(fix, f"?{fix}")
    age_s = "never" if age == 0xFFFFFFFF else f"{age}ms"

    hh, mm, ss = utc // 3600000, (utc // 60000) % 60, (utc // 1000) % 60
    print(f"[{tag}] {fix_s} {dim_s} sats={sats} hdop={hdop/10:.1f} age={age_s}")
    print(f"      {fmt_coord(lat, 'N', 'S')}  {fmt_coord(lon, 'E', 'W')}")
    print(f"      alt {alt/1000:.3f}m  spd {spd*0.0036:.2f}km/h  crs {crs/1000:.1f}°")
    print(f"      utc {hh:02d}:{mm:02d}:{ss:02d}  date {year:04d}-{mon:02d}-{day:02d}")


def show_stats(p: bytes):
    if len(p) < 28:
        print("  stats 长度不足")
        return
    (ok, ck, fld, su_ovf, su_ferr, uart_ovf, crc_err, rx_frames, up) = \
        struct.unpack("<IIIHHHHII", p[:28])
    print(f"  NMEA  ok={ok} cksum_err={ck} field_err={fld}")
    print(f"  软串口 ovf={su_ovf} stop_err={su_ferr}")
    print(f"  USART1 ovf={uart_ovf} crc_err={crc_err} rx_frames={rx_frames}")
    print(f"  uptime {up}ms")


def show_cfg(p: bytes):
    if len(p) < 9:
        print("  cfg 长度不足")
        return
    proto = p[0]
    baud = struct.unpack_from("<I", p, 1)[0]
    rate = struct.unpack_from("<H", p, 5)[0]
    stream = struct.unpack_from("<H", p, 7)[0]
    print(f"  proto={'CASIC' if proto == 1 else 'u-blox'}  gps_baud={baud}  "
          f"rate={rate}ms  stream={'off' if stream == 0 else str(stream) + 'ms'}")


def hexs(b: bytes) -> str:
    return " ".join(f"{x:02X}" for x in b)


# ============================================================================
# 链路
# ============================================================================
class Bridge:
    def __init__(self, port: str, baud: int, verbose=True):
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.parser = FrameParser()
        self.seq = 0
        self.verbose = verbose
        self.pending = {}
        self.lock = threading.Lock()
        self.events = []
        self._stop = False
        self._rx = threading.Thread(target=self._reader, daemon=True)
        self._rx.start()

    def _reader(self):
        while not self._stop:
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except Exception:
                return
            if not data:
                continue
            for cmd, seq, payload in self.parser.feed(data):
                with self.lock:
                    self.pending[seq] = (cmd, payload)
                    self.events.append((cmd, seq, payload))

    def send(self, cmd: int, payload: bytes = b"") -> int:
        self.seq = (self.seq + 1) & 0xFF
        frame = build_frame(cmd, self.seq, payload)
        if self.verbose:
            print(f"  -> {CMD_NAME.get(cmd, f'0x{cmd:02X}')} seq={self.seq}  [{hexs(frame)}]")
        self.ser.write(frame)
        return self.seq

    def wait(self, seq: int, timeout=1.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self.lock:
                if seq in self.pending:
                    return self.pending.pop(seq)
            time.sleep(0.005)
        return None

    def request(self, cmd: int, payload: bytes = b"", timeout=1.0):
        seq = self.send(cmd, payload)
        r = self.wait(seq, timeout)
        if r is None:
            return None, None
        rcmd, rpayload = r
        status = rpayload[0] if rpayload else 0xFF
        return status, rpayload[1:] if len(rpayload) > 1 else b""

    def drain_events(self):
        with self.lock:
            ev = self.events[:]
            self.events.clear()
        return ev

    def close(self):
        self._stop = True
        try:
            self.ser.close()
        except Exception:
            pass


# ============================================================================
# 命令
# ============================================================================
def do_command(br: Bridge, line: str, quiet=False):
    parts = line.split()
    if not parts:
        return True
    c = parts[0].lower()
    arg = parts[1] if len(parts) > 1 else ""

    def rep(cmd, payload=b"", timeout=1.0, show=None):
        st, data = br.request(cmd, payload, timeout)
        if st is None:
            print("  超时: 从机没回应 (查接线/共地/波特率)")
            return False
        print(f"  status={STATUS.get(st, hex(st))}")
        if st == 0 and show:
            show(data)
        return st == 0

    if c == "ping":
        rep(CMD_PING)

    elif c == "ver":
        def _v(d):
            if len(d) >= 4:
                print(f"  firmware v{d[0]}.{d[1]}.{d[2]}  flags=0x{d[3]:02X}"
                      + ("  (supports stream)" if d[3] & 1 else ""))
        rep(CMD_GET_VERSION, show=_v)

    elif c == "cfg":
        rep(CMD_GET_CFG, show=show_cfg)

    elif c == "stats":
        rep(CMD_GET_STATS, show=show_stats)

    elif c == "clear":
        rep(CMD_CLEAR_STATS)

    elif c == "reset":
        br.send(CMD_SOFT_RESET)
        time.sleep(0.3)
        print("  已发送复位")

    elif c == "fix":
        rep(CMD_GET_FIX, show=show_fix, timeout=1.0)

    elif c == "stream":
        if arg.lower() in ("off", "0", ""):
            rep(CMD_STREAM_OFF)
        else:
            ms = int(arg)
            ok = rep(CMD_STREAM_ON, struct.pack("<H", ms))
            if ok:
                print(f"  已开上报, 每 {ms}ms 一帧, 按回车让输出刷新, Ctrl+C 退出")

    elif c == "rate":
        if not arg:
            print("  用法: rate 200")
            return True
        ms = int(arg)
        if ms not in (100, 200, 500, 1000):
            print("  只支持 100/200/500/1000")
            return True
        rep(CMD_SET_RATE, struct.pack("<H", ms))

    elif c == "baud":
        if not arg:
            print("  用法: baud 9600")
            return True
        n = int(arg)
        print(f"  切波特率到 {n}, 模块和软串口会一起变, 约 60ms")
        rep(CMD_SET_BAUD, struct.pack("<I", n), timeout=1.5)

    elif c == "mode":
        if arg not in ("1", "2", "3"):
            print("  用法: mode 1|2|3   1=GPS 2=北斗 3=双模")
            return True
        rep(CMD_SET_MODE, bytes([int(arg)]))

    elif c == "proto":
        if arg not in ("1", "2"):
            print("  用法: proto 1|2   1=CASIC 2=u-blox")
            return True
        rep(CMD_SET_PROTO, bytes([int(arg)]))

    elif c == "save":
        rep(CMD_SAVE_CFG)

    elif c == "raw":
        n = int(arg) if arg else 120
        def _r(d):
            print("  " + d.decode("ascii", "replace"))
        rep(CMD_GET_RAW, bytes([n]), show=_r)

    elif c == "hex":
        raw = bytes(int(x, 16) for x in arg.replace(",", " ").split())
        br.ser.write(raw)
        print(f"  -> {hexs(raw)}")

    elif c == "mon":
        print("  监视模式: 只收不发, Ctrl+C 退出")
        try:
            while True:
                time.sleep(0.1)
                for cmd, seq, payload in br.drain_events():
                    nm = CMD_NAME.get(cmd & ~REPLY_FLAG if cmd & REPLY_FLAG else cmd, f"0x{cmd:02X}")
                    tag = "REPLY" if cmd & REPLY_FLAG else "EVENT"
                    print(f"  <- [{tag}] {nm} seq={seq} len={len(payload)}  {hexs(payload[:40])}"
                          + (" ..." if len(payload) > 40 else ""))
        except KeyboardInterrupt:
            pass
        return False

    elif c in ("quit", "exit", "q"):
        return False

    elif c == "seq":
        br.verbose = not br.verbose
        print(f"  SEQ/HEX 打印 {'开' if br.verbose else '关'}")

    else:
        print(f"  未知命令: {c}   (输入 help 看全部)")

    return True


HELP = """
命令:
  ping                 探活
  ver                  固件版本
  cfg                  读当前配置
  fix                  取一次定位(格式化输出)
  stream <ms>|off      开/关周期上报
  rate <100|200|500|1000>   设 GPS 更新率
  baud <n>             设 GPS 波特率
  mode <1|2|3>         GPS/北斗/双模
  proto <1|2>          CASIC / u-blox
  save                 写模块 Flash
  raw [len]            最近一帧 NMEA
  stats / clear        诊断计数
  reset                软复位
  mon                  只监视(HEX)
  hex <AA 55 ...>      原样发字节
  seq                  开关帧的 HEX 打印
  quit
"""


# ============================================================================
# 自检 (无硬件)
# ============================================================================
def selftest() -> int:
    fail = 0

    def chk(cond, msg):
        nonlocal fail
        print(("  PASS  " if cond else "  FAIL  ") + msg)
        if not cond:
            fail += 1

    print("== 1. CRC-16/MODBUS 标准向量 ==")
    chk(crc16(bytes([0x01, 0x03, 0x00, 0x00, 0x00, 0x01])) == 0x0A84, "01 03 00 00 00 01 -> 0x0A84")

    print("== 2. 组帧与文档样例逐字节一致 ==")
    chk(build_frame(0x01, 0x01) == bytes([0xAA,0x55,0x01,0x01,0x00,0x00,0x50,0x18]),
        "PING req")
    chk(build_frame(0x22, 0x02, struct.pack("<H", 200))
        == bytes([0xAA,0x55,0x22,0x02,0x02,0x00,0xC8,0x00,0x29,0x21]), "STREAM_ON 200")
    chk(build_frame(0x10, 0x04, struct.pack("<I", 9600))
        == bytes([0xAA,0x55,0x10,0x04,0x04,0x00,0x80,0x25,0x00,0x00,0x3D,0x48]), "SET_BAUD 9600")
    chk(build_frame(0x11, 0x06, struct.pack("<H", 200))
        == bytes([0xAA,0x55,0x11,0x06,0x02,0x00,0xC8,0x00,0xDD,0x22]), "SET_RATE 200")
    chk(build_frame(0x20, 0x03) == bytes([0xAA,0x55,0x20,0x03,0x00,0x00,0xFB,0xE4]), "GET_FIX req")

    print("== 3. 解帧 (喂文档里的 GET_FIX 应答) ==")
    resp = bytes([
        0xAA,0x55,0xA0,0x03,0x25,0x00,
        0x00, 0x01,0x03,0x08,0x0A, 0x36,0x33,0xD0,0x17,
        0x30,0xB3,0x5A,0x45, 0xB4,0xD6,0x01,0x00,
        0x02,0x00,0x00,0x00, 0x00,0x00,0x00,0x00,
        0x48,0x7C,0x07,0x02, 0xEA,0x07,0x0B,0x15,
        0x96,0x00,0x00,0x00,
        0xF2,0x13])
    p = FrameParser()
    frames = p.feed(resp)
    chk(len(frames) == 1, "解出 1 帧")
    if frames:
        cmd, seq, payload = frames[0]
        chk(cmd == 0xA0 and seq == 0x03, "cmd=0xA0 seq=0x03")
        chk(len(payload) == 37 and payload[0] == 0x00, "payload 37 字节, status=0")
        fix = struct.unpack(FIX_FMT, payload[1:])
        chk(fix[4] == 399520566, f"lat_e7 = {fix[4]}")
        chk(fix[5] == 1163572016, f"lon_e7 = {fix[5]}")
        chk(fix[6] == 120500, f"alt_mm = {fix[6]}")
        chk(fix[9] == 34045000, f"utc_ms = {fix[9]}")
        chk(fix[10] == 2026 and fix[11] == 11 and fix[12] == 21, "date 2026-11-21")
        chk(fix[13] == 150, f"age_ms = {fix[13]}")
        print("  解析结果:")
        show_fix(payload[1:], tag="SELFTEST")

    print("== 4. 半包/粘包 ==")
    p2 = FrameParser()
    got = []
    for i in range(0, len(resp), 7):
        got += p2.feed(resp[i:i + 7])
    chk(len(got) == 1, "按 7 字节切片喂入仍解出 1 帧")

    p3 = FrameParser()
    got = p3.feed(resp + resp)
    chk(len(got) == 2, "粘包 2 帧")

    print("== 5. 噪声后重新对齐 ==")
    p4 = FrameParser()
    got = p4.feed(b"\x00\x11\x22" + resp)
    chk(len(got) == 1, "前面 3 个垃圾字节后仍能对齐")

    print("== 6. 坏 CRC 必须丢弃 ==")
    bad = bytearray(resp)
    bad[-1] ^= 0xFF
    p5 = FrameParser()
    chk(len(p5.feed(bytes(bad))) == 0, "CRC 错的帧不产出")
    chk(p5.bad_crc >= 1, f"bad_crc 计数 = {p5.bad_crc}")

    print("== 7. 组帧/解帧对称 ==")
    p6 = FrameParser()
    for cmd, seq, pl in [(0x20, 0, b""), (0x14, 9, b"PCAS02,200"), (0x02, 0xFF, b"\x00\x01")]:
        got = p6.feed(build_frame(cmd, seq, pl))
        chk(len(got) == 1 and got[0] == (cmd, seq, pl), f"cmd=0x{cmd:02X} 往返一致")

    print()
    print("全部通过" if fail == 0 else f"*** {fail} 项失败 ***")
    return fail


# ============================================================================
# main
# ============================================================================
def pick_port():
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("没找到任何串口, 确认 CH340 插好了、驱动装了")
        sys.exit(1)
    if len(ports) == 1:
        print(f"自动选串口: {ports[0].device}  ({ports[0].description})")
        return ports[0].device
    print("检测到多个串口:")
    for i, p in enumerate(ports):
        print(f"  [{i}] {p.device}  {p.description}")
    idx = input("选哪个(默认 0): ").strip() or "0"
    return ports[int(idx)].device


def main():
    ap = argparse.ArgumentParser(add_help=True)
    ap.add_argument("-p", "--port", help="串口号, 如 COM5")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("-c", "--cmd", help="只执行一条命令然后退出")
    ap.add_argument("--selftest", action="store_true", help="无硬件自检")
    ap.add_argument("rest", nargs="*", help="命令")
    a = ap.parse_args()

    if a.selftest:
        sys.exit(selftest())

    port = a.port or pick_port()
    try:
        br = Bridge(port, a.baud)
    except Exception as e:
        print(f"打开 {port} 失败: {e}")
        sys.exit(1)

    print(f"已连接 {port} @ {a.baud} 8N1")
    print("输入 help 看命令, quit 退出\n")

    try:
        if a.cmd:
            do_command(br, a.cmd + (" " + " ".join(a.rest) if a.rest else ""))
        elif a.rest:
            do_command(br, " ".join(a.rest))
            if a.rest[0].lower() in ("stream", "mon"):
                print("按 Ctrl+C 退出")
                while True:
                    time.sleep(0.1)
                    for cmd, seq, payload in br.drain_events():
                        if cmd == CMD_FIX_REPORT:
                            show_fix(payload, tag="STREAM")
                        elif cmd & REPLY_FLAG:
                            print(f"  <- {CMD_NAME.get(cmd & ~REPLY_FLAG, hex(cmd))} seq={seq}")
        else:
            while True:
                try:
                    line = input("> ").strip()
                except EOFError:
                    break
                if line in ("help", "?", "h"):
                    print(HELP)
                    continue
                # 顺带把攒下的事件打出来
                for cmd, seq, payload in br.drain_events():
                    if cmd == CMD_FIX_REPORT:
                        show_fix(payload, tag="STREAM")
                if not do_command(br, line):
                    break
    except KeyboardInterrupt:
        print("\n中断")
    finally:
        br.close()


if __name__ == "__main__":
    main()
