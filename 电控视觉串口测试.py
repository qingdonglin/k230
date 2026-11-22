# ==================================================================
#  电控 → K230 串口接收测试（只收不发、不打开相机）
# ==================================================================
#  【用途】单独验证"电控能不能把 pitch 发过来"
#  【协议】['D']['X'][LEN=4][float32 pitch(度)][CRC8]  8 字节
#          CRC8: poly 0x07, init 0x00，覆盖前 7 字节
#  【这个固件的坑】
#    • 串口没有接收中断，只能轮询
#    • uart.read(n) 一次只返回 1 字节 → 必须连读几十次
#    • uart.read() 不带参数会阻塞 → 禁用
# ==================================================================

import time, math
import struct
from machine import UART, FPIOA

# ---------------- 参数 ----------------
BAUDRATE    = 115200
DRAIN_N     = 80          # 一次循环连读几次

PRINT_MODE  = 1           # 0=只打每秒统计
                          # 1=每 SHOW_EVERY 帧打一行
                          # 2=值变化超过 CHANGE_DEG 才打
SHOW_EVERY  = 50
CHANGE_DEG  = 0.10

PITCH_UNIT_DEG = True     # 电控发的是"度"

# ---------------- 协议 ----------------
HDR0        = 0x44        # 'D'
HDR1        = 0x58        # 'X'
PAYLOAD_LEN = 4
FRAME_MAX   = 20


def _crc8(buf, n):
    crc = 0
    for i in range(n):
        crc ^= buf[i]
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


# ---------------- 串口 ----------------
fpioa = FPIOA()
fpioa.set_function(11, FPIOA.UART2_TXD)
fpioa.set_function(12, FPIOA.UART2_RXD)
uart = UART(UART.UART2, BAUDRATE)

print("# ============ 串口接收测试 ============")
print("# UART2  GPIO11=TX  GPIO12=RX  %d bps" % BAUDRATE)
print("# 每次循环连读 %d 次" % DRAIN_N)

# ---------------- 接收 ----------------
_rx_buf     = bytearray()
_rx_bytes   = 0           # 累计原始字节
_crc_err    = 0           # CRC 失败次数
first_hex   = None


def recv_value():
    """读一次串口并尝试解出一帧，返回 pitch【弧度】；没有返回 None"""
    global _rx_buf, _rx_bytes, _crc_err, first_hex

    # 收字节（一次最多 1 个）
    try:
        n = uart.any()
    except Exception:
        n = 0
    if n:
        try:
            d = uart.read(n)
        except Exception:
            d = None
        if d:
            _rx_bytes += len(d)
            _rx_buf.extend(d)

            if first_hex is None and len(_rx_buf) >= 8:
                s = ""
                for q in range(min(16, len(_rx_buf))):
                    s += "%02X " % _rx_buf[q]
                first_hex = s
                print("# 原始字节: " + s)

            if len(_rx_buf) > 4096:
                _rx_buf = _rx_buf[-4096:]

    val = None

    while True:
        i = -1
        for k in range(len(_rx_buf) - 1):
            if _rx_buf[k] == HDR0 and _rx_buf[k + 1] == HDR1:
                i = k
                break

        if i < 0:
            if len(_rx_buf) > 1:
                _rx_buf = _rx_buf[-1:]
            break

        if len(_rx_buf) - i < 3:
            _rx_buf = _rx_buf[i:]
            break

        plen  = _rx_buf[i + 2]
        total = 3 + plen + 1

        if total > FRAME_MAX:
            _rx_buf = _rx_buf[i + 1:]
            continue

        if len(_rx_buf) - i < total:
            _rx_buf = _rx_buf[i:]
            break

        if _crc8(_rx_buf[i:i + total - 1], total - 1) == _rx_buf[i + total - 1]:
            if plen == PAYLOAD_LEN:
                raw = struct.unpack('<f', bytes(_rx_buf[i + 3:i + 7]))[0]
                if PITCH_UNIT_DEG:
                    raw = raw * 0.017453292519943295
                if -1.6 < raw < 1.6:
                    val = raw
            _rx_buf = _rx_buf[i + total:]
            continue
        else:
            _crc_err += 1
            _rx_buf = _rx_buf[i + 1:]

    return val


# ---------------- 统计 ----------------
n_frames   = 0
last_pitch = None
print_pitch = None

sec         = 0
stat_ms     = time.ticks_ms()
base_bytes  = 0
base_frames = 0
win_min     = 9.0
win_max     = -9.0

print("")
print("# 开始接收...")
print("")

try:
    while True:
        # ---- 连读 DRAIN_N 次，把缓冲抽干 ----
        for _k in range(DRAIN_N):
            v = recv_value()
            if v is not None:
                n_frames += 1
                last_pitch = v

                if v < win_min: win_min = v
                if v > win_max: win_max = v

                if PRINT_MODE == 1 and (n_frames % SHOW_EVERY) == 0:
                    print("#   帧 %6d  pitch = %+.4f°  (%.6f rad)"
                          % (n_frames, math.degrees(v), v))
                elif PRINT_MODE == 2:
                    if (print_pitch is None or
                            abs(v - print_pitch) > CHANGE_DEG * 0.0174532925):
                        print_pitch = v
                        print("#   变化   pitch = %+.4f°  (%.6f rad)"
                              % (math.degrees(v), v))

        # ---- 每秒统计 ----
        now = time.ticks_ms()
        if time.ticks_diff(now, stat_ms) >= 1000:
            sec += 1
            db = _rx_bytes - base_bytes
            df = n_frames - base_frames

            if last_pitch is None:
                cur = "  --  "
            else:
                cur = "%+.4f°" % math.degrees(last_pitch)

            if win_min > 8.0:
                mm = ""
            else:
                mm = "  (min %+.4f / max %+.4f)" % (
                    math.degrees(win_min), math.degrees(win_max))

            print("# [%2ds] 字节 %4d/s  帧 %3d/s  CRC错 %d  当前 %s%s"
                  % (sec, db, df, _crc_err, cur, mm))

            base_bytes  = _rx_bytes
            base_frames = n_frames
            win_min = 9.0
            win_max = -9.0
            stat_ms = now

except KeyboardInterrupt:
    print("user stop")
except BaseException as e:
    print("Exception '%s'" % e)
finally:
    try:
        uart.deinit()
    except Exception:
        pass