# ==================================================================
#  实战主程序  v5.4  ——  AprilTag 测高度差 + 电控 H7 双向串口
# ==================================================================
#  【v5.4 新增】
#    ★ H_CAL_BIAS：标定偏差（"标定那一刻真实的高度差"）
#       有了它就不用费力让两个平面完全对齐
#       例：中间垫 3mm 量块 → H_CAL_BIAS = +0.0030
#       建议H_FIX 会自动扣掉这个偏差
#
#  【几何】
#      h  = ty·cosθ + tz·sinθ      投影到世界竖直方向
#      d1 = h − H_FIX              减去齐平零点
#
#  【协议】
#     收： ['D']['X'][LEN=4][float32 pitch(度)][CRC8]   8 字节
#     发： ['D']['X'][LEN=4][float32 d1(米)]  [CRC8]   8 字节
#     CRC8: poly 0x07, init 0x00, 覆盖前 7 字节（含帧头）
#
#  【标定流程】
#     ① 跑标定脚本，得到 IMU_SIGN 和 THETA_MOUNT
#     ② 让标签和车平台大致齐平（或垫一个已知厚度的量块）
#     ③ 把「建议H_FIX」抄进 H_FIX
#     ④ 把 H_CAL_BIAS 改回 0
# ==================================================================

import time, math, os, gc
import struct
from machine import UART, FPIOA
from media.sensor import *
from media.display import *
from media.media import *

# ==================================================================
#  ① 运行开关
# ==================================================================
DEBUG       = True      # True  = 打印每帧数据（调试用）
                        # False = 只在启动时打参数，正式跑用
USE_DISPLAY = True      # False = 不开屏幕与ide，可再省一点时间

# ==================================================================
#  ② 相机（320x240 专用，换分辨率必须整套换内参）
# ==================================================================
DETECT_WIDTH  = 320
DETECT_HEIGHT = 240
f_x = 395.3
f_y = 395.2
c_x = 160.2
c_y = 123.6

# ==================================================================
#  ③ 几何常数（只剩两个）
# ==================================================================
SIZE     = 0.01975      # 半码长(米) = 黑框外边长 ÷ 2
                      #   ★ PnP 的"标尺"，改它所有距离按比例变

H_FIX    = -0.0440    # ★ 零点：标签与车平台"齐平"时量到的 h
                      #   怎么得到：数值上等于两者齐平时的h，如果说不好对齐，就靠偏移量得到对齐时的h应该是多少
                      #             「建议H_FIX=」，抄到这里。
                      #   旧版等效值 = SIZE + D3 − D2
                      #d1_raw = h - H_FIX，(正为车台升高，负为车台降低)所以在标定完后如果想不改suggest而是直接对这个hfix下手的话，比如我想要车平台比头平台低5mm，就可以把它变小5mm，比如H_FIX    = -0.0367，可以改成H_FIX    = -0.0317，这样就可以让对接时车平台比头平台低5mm
                      #本质上就是我要给电控发的高度差，想要不升那么高就把减数H_FIX改大，d1为正=0.01代表电控要抬升0.01m的高度
                      #如果想要车平台比头平台对接时高一点，就把H_FIX改小，比如H_FIX=-0.0367可以改成H_FIX=-0.0417，这样就可以让对接时车平台比头平台高5mm
# ==================================================================
#  ③.5 ★ 标定偏差（只在标定时用，标完改回 0）
# ==================================================================
H_CAL_BIAS = -0.092   # 想得到接头时(对齐or头要高一点)的h应该是多少，h本质上是头在相机系下的高度，所以头低了就加上不够的量，高了就减去多余的量
                      #   完全齐平     →  0.0000
                      #   负数 = 头比车高；正数 = 头比车低
                      #   头部比车低 2mm → +0.0020
                      #   头部比车高 5mm → -0.0050
                      #   作用：建议H_FIX = h + H_CAL_BIAS
                      #如果你想要的不是对齐的h，而是要接头时头比平台高一些的话，就把H_CAL_BIAS改大，比如-0.092是对齐时的，可以改成-0.082，这样就可以让对接时车平台比头平台低1mm

# ==================================================================
#  ④ ★ 标定结果（跑完标定脚本后填这里）
# ==================================================================
IMU_SIGN    = 1.0        # pitch 正方向若和相机相反 → -1.0
                         #   ★ 改这个必须重新标定
THETA_MOUNT =  +0.04554 # 相机相对云台的安装角（弧度）θ_mount

# ==================================================================
#  ⑤ 运行时参数
# ==================================================================
TAG_ID      = None             # 只认这个 ID；None = 不限制
TZ_MIN      = 0.08          # 距离下限（米）
TZ_MAX      = 0.90          # 距离上限（米）
ALPHA       = 0.25          # EMA 系数（越小越稳越慢）   ALPHA    = 1.0     # 不平滑
MEDIAN_N    = 7             # 中值窗口帧数（奇数）   MEDIAN_N = 1       # 不中值
PRINT_EVERY = 1             # 调试时每多少帧打一行
EDGE_MARGIN = 0             # 标签离画面边缘的最小像素
IMU_TIMEOUT_MS = 1000       # 多久没收到 IMU 判 LOST

# 串口抽干次数：一帧里连续读多少次
#   80 次 × 1 字节 = 上限 80 字节/轮
#   30 帧/s 时两轮之间到 27 字节，80 次足够
RX_DRAIN_N  = 80

# ==================================================================
#  ⑥ 串口帧格式
# ==================================================================
HDR0           = 0x44     # 'D'
HDR1           = 0x58     # 'X'
PAYLOAD_LEN    = 4        # 只装一个 float
FRAME_MAX      = 20       # 和电控 VIS_FRAME_MAX 一致
FRAME_LEN      = 3 + PAYLOAD_LEN + 1      # = 8 字节

PITCH_UNIT_DEG = True     # 电控发的是"度"


# ==================================================================
#  CRC8（必须和电控 vis_crc8() 逐位一致）
# ==================================================================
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

1
# ==================================================================
#  发送：K230 → 电控（只有 d1）
# ==================================================================
def send_value(v):
    """组装 8 字节帧：'D' 'X' LEN=4 <float32 小端> CRC8(前7字节)"""
    frame = bytearray(FRAME_LEN)
    frame[0] = HDR0
    frame[1] = HDR1
    frame[2] = PAYLOAD_LEN
    frame[3:7] = struct.pack('<f', v)
    frame[7] = _crc8(frame, 7)
    uart.write(bytes(frame))


# ==================================================================
#  接收：电控 → K230（pitch，转弧度）
# ==================================================================
_rx_buf     = bytearray()
_rx_bytes   = 0           # 累计原始字节（保留备用）
_hex_dumped = False       # 原始字节是否已打印
_err_cnt    = 0           # uart 异常计数


def recv_value():
    """
    从字节流里拼出一帧，返回 pitch【弧度】；没有完整帧返回 None。

    注意：
      • uart.read(n) 一次只返回 1 字节 → 调用方要循环多次
      • uart.read() 不带参数会阻塞 → 绝对不用
      • bytearray 不支持 del 切片 → 用切片赋值
    """
    global _rx_buf, _rx_bytes, _hex_dumped, _err_cnt

    # ---- 1. 收字节（一次最多 1 个）----
    try:
        n = uart.any()
    except Exception as e:
        _err_cnt += 1
        if _err_cnt <= 3 or (_err_cnt % 500) == 0:
            print("# uart.any() 异常 x%d: %s" % (_err_cnt, e))
        n = 0

    if n:
        try:
            d = uart.read(n)
        except Exception as e:
            _err_cnt += 1
            if _err_cnt <= 3 or (_err_cnt % 500) == 0:
                print("# uart.read() 异常 x%d: %s" % (_err_cnt, e))
            d = None

        if d:
            _rx_bytes += len(d)
            _rx_buf.extend(d)

            # 第一次收到足够数据时打一次原始 hex
            if DEBUG and (not _hex_dumped) and len(_rx_buf) >= 8:
                _hex_dumped = True
                s = ""
                for q in range(min(16, len(_rx_buf))):
                    s += "%02X " % _rx_buf[q]
                print("# 原始字节: " + s)

            if len(_rx_buf) > 4096:
                _rx_buf = _rx_buf[-4096:]

    val = None

    # ---- 2. 反复找帧、解帧，返回最新的那个 ----
    while True:
        # 2.1 找帧头
        i = -1
        for k in range(len(_rx_buf) - 1):
            if _rx_buf[k] == HDR0 and _rx_buf[k + 1] == HDR1:
                i = k
                break

        # 2.2 没找到：只留最后 1 字节
        if i < 0:
            if len(_rx_buf) > 1:
                _rx_buf = _rx_buf[-1:]
            break

        # 2.3 不够读 LEN
        if len(_rx_buf) - i < 3:
            _rx_buf = _rx_buf[i:]
            break

        plen  = _rx_buf[i + 2]
        total = 3 + plen + 1

        # 2.4 长度非法：假帧头
        if total > FRAME_MAX:
            _rx_buf = _rx_buf[i + 1:]
            continue

        # 2.5 整帧还没收齐
        if len(_rx_buf) - i < total:
            _rx_buf = _rx_buf[i:]
            break

        # 2.6 CRC 校验
        if _crc8(_rx_buf[i:i + total - 1], total - 1) == _rx_buf[i + total - 1]:
            if plen == PAYLOAD_LEN:
                raw = struct.unpack('<f', bytes(_rx_buf[i + 3:i + 7]))[0]

                # 度 → 弧度
                if PITCH_UNIT_DEG:
                    raw = raw * 0.017453292519943295

                # 合理性检查（±91°）
                if -1.6 < raw < 1.6:
                    val = raw

            _rx_buf = _rx_buf[i + total:]
            continue
        else:
            _rx_buf = _rx_buf[i + 1:]

    return val


# ==================================================================
#  主程序
# ==================================================================
sensor = None
try:
    # ---------------- 相机 ----------------
    sensor = Sensor(width=DETECT_WIDTH, height=DETECT_HEIGHT)
    sensor.reset()
    sensor.set_framesize(width=DETECT_WIDTH, height=DETECT_HEIGHT)
    sensor.set_pixformat(Sensor.GRAYSCALE)      # AprilTag 只需灰度

    # ---------------- 显示 ----------------
    if USE_DISPLAY:
        Display.init(Display.VIRT, width=DETECT_WIDTH, height=DETECT_HEIGHT, fps=60, to_ide=True)#只ide

    sensor.run()

    # ---------------- ★ UART 在相机之后创建 ----------------
    # 有些固件在 Sensor/Display 初始化时会重置 FPIOA，
    # 提前创建的 UART 会失效（表现为收不到任何字节）
    fpioa = FPIOA()
    fpioa.set_function(11, FPIOA.UART2_TXD)
    fpioa.set_function(12, FPIOA.UART2_RXD)
    uart = UART(UART.UART2, 115200)

    # ---------------- 启动参数打印 ----------------
    print("# ================ 实战程序 v5.4 ================")
    print("# 相机 %dx%d   f=(%.2f, %.2f)   c=(%.2f, %.2f)"
          % (DETECT_WIDTH, DETECT_HEIGHT, f_x, f_y, c_x, c_y))
    print("# 几何 SIZE=%.4f m   H_FIX=%+.4f m"
          % (SIZE, H_FIX))
    print("# 标定 IMU_SIGN=%+.1f   THETA_MOUNT=%+.5f rad (%+.3f°)"
          % (IMU_SIGN, THETA_MOUNT, math.degrees(THETA_MOUNT)))
    print("# 标签 TAG_ID=%s   TZ=[%.2f, %.2f] m   ALPHA=%.2f   MEDIAN_N=%d"
          % (str(TAG_ID), TZ_MIN, TZ_MAX, ALPHA, MEDIAN_N))
    print("# 显示 %s   调试 %s   每帧连读 %d 次"
          % ("ST7701" if USE_DISPLAY else "关闭",
             "开" if DEBUG else "关",
             RX_DRAIN_N))

    # ---------------- 启动自检：500ms 收字节 ----------------
    print("# 自检：测 500ms 串口接收（期望约 400 字节）...")
    _t0  = time.ticks_ms()
    _tot = 0
    _ex  = None
    while time.ticks_diff(time.ticks_ms(), _t0) < 500:
        try:
            _n = uart.any()
            if _n:
                _d = uart.read(_n)
                if _d:
                    _tot += len(_d)
        except Exception as e:
            _ex = e
            break

    if _ex is not None:
        print("# ✗ 自检失败：uart 异常 -> %s" % _ex)
    elif _tot == 0:
        print("# ✗ 自检失败：0 字节。查接线 / 共地 / 电控没发")
    elif _tot < 200:
        print("# △ 自检偏低：%d 字节（期望 400）" % _tot)
    else:
        print("# ✓ 自检通过：%d 字节" % _tot)
    print("")

    # ---------------- 主循环 ----------------
    fps = time.clock()

    d1_f      = None      # 平滑后的 d1
    d1_buf    = []        # 中值窗口
    n         = 0         # 帧计数
    imu_pitch = 0.0       # 最近一次收到的 pitch（弧度）
    imu_ms    = 0         # 最近一次收到的时刻
    imu_lost  = True      # 是否已超时

    while True:
        fps.tick()
        os.exitpoint()
        img = sensor.snapshot()
        n += 1
        now = time.ticks_ms()

        # ----------------------------------------------------
        # 1. 收 IMU：连读 RX_DRAIN_N 次把串口抽干
        #    （每 8 次插 exitpoint，保证 IDE 点"停止"能立刻响应）
        # ----------------------------------------------------
        v = None
        for _k in range(RX_DRAIN_N):
            _r = recv_value()
            if _r is not None:
                v = _r
            if (_k & 7) == 0:
                os.exitpoint()

        if v is not None:
            imu_pitch = v
            imu_ms = now
            imu_lost = False
        elif (not imu_lost) and time.ticks_diff(now, imu_ms) > IMU_TIMEOUT_MS:
            imu_lost = True
            # 注意：不清零 imu_pitch，继续用最后已知值更安全

        # ----------------------------------------------------
        # 2. 找面积最大的目标标签
        # ----------------------------------------------------
        best = None
        best_a = 0
        for t in img.find_apriltags(fx=f_x, fy=f_y, cx=c_x, cy=c_y):
            if TAG_ID is not None and t.id() != TAG_ID:
                continue
            r = t.rect()
            a = r[2] * r[3]
            if a > best_a:
                best_a, best = a, t

        if best is not None:
            r = best.rect()
            in_view = (r[0] >= EDGE_MARGIN and r[1] >= EDGE_MARGIN and
                       r[0] + r[2] <= DETECT_WIDTH - EDGE_MARGIN and
                       r[1] + r[3] <= DETECT_HEIGHT - EDGE_MARGIN)

            if in_view:
                # ==========================================
                # 3. PnP 原始输出（乘 SIZE 转米）
                # ==========================================
                tx = best.x_translation() * SIZE
                ty = best.y_translation() * SIZE
                tz = best.z_translation() * SIZE
                dist_raw = math.sqrt(tx * tx + ty * ty + tz * tz)

                # NaN 检查（NaN 不等于自己）
                if (TZ_MIN <= dist_raw <= TZ_MAX
                        and ty == ty and tz == tz and dist_raw == dist_raw):

                    # ==========================================
                    # 4. ★ 相机俯仰角（每帧现算）
                    # ==========================================
                    #相机相对于水平面的夹角等于相机相对于云台的夹角加上云台相对于水平面的夹角
                    #想尝试不用imu可以改成theta  = THETA_MOUNT，然后这个THETA_MOUNT就用相机光心相对于水平面的夹角
                    theta  = THETA_MOUNT + IMU_SIGN * imu_pitch
                    SIN_TH = math.sin(theta)
                    COS_TH = math.cos(theta)

                    # 把 (ty, tz) 投影到世界竖直方向
                    #   θ=0   → h = ty
                    #   θ=90° → h = tz
                    h = ty * COS_TH + tz * SIN_TH

                    # 减去"齐平"时的零点
                    d1_raw = h - H_FIX

                    # 建议的 H_FIX：令当前读数变成 0 的那个值
                    #   = h − H_CAL_BIAS
                    #   H_CAL_BIAS=0 时就是 h 本身
                    h_fix_suggest = h + H_CAL_BIAS

                    # ==========================================
                    # 5. 中值 + EMA
                    # ==========================================
                    d1_buf.append(d1_raw)
                    if len(d1_buf) > MEDIAN_N:
                        d1_buf.pop(0)
                    med = sorted(d1_buf)[len(d1_buf)//2]

                    if d1_f is None:
                        d1_f = med
                    else:
                        d1_f = ALPHA * med + (1.0 - ALPHA) * d1_f

                    # NaN 保护：发 nan 会让电控所有比较失效
                    if d1_f != d1_f:
                        d1_f = 0.0

                    # ==========================================
                    # 6. 发串口
                    # ==========================================
                    send_value(d1_f)

                    # 画面标记
                    img.draw_rectangle([r[0], r[1], r[2], r[3]],
                                       color=(255, 0, 0))
                    img.draw_cross(best.cx(), best.cy(), color=(0, 255, 0))

                    # ==========================================
                    # 7. 调试打印（限流，帧率已并入）
                    # ==========================================
                    if DEBUG and (n % PRINT_EVERY == 0):
                        print("#%d tx=%+.4f ty=%+.4f tz=%+.4f w=%d"
                              % (n, tx, ty, tz, r[2]))
                        print("     h=%+.4f | d1=%+.4f d1f=%+.4f"
                              " | th=%+.2f p0=%+.2f imu=%s"
                              " | 建议H_FIX=%+.4f | fps=%.1f"
                              % (h, d1_raw, d1_f,
                                 math.degrees(theta),
                                 math.degrees(imu_pitch),
                                 "LOST" if imu_lost else "OK",
                                 h_fix_suggest,
                                 fps.fps()))

        # ----------------------------------------------------
        # 8. 推屏幕
        # ----------------------------------------------------
        if USE_DISPLAY:
            Display.show_image(img)

        if n % 100 == 0:
            gc.collect()

except KeyboardInterrupt:
    print("user stop")
except BaseException as e:
    print("Exception '%s'" % e)
finally:
    if isinstance(sensor, Sensor):
        sensor.stop()
    if USE_DISPLAY:
        Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)