# ==================================================================
#  实战主程序  v5.0  ——  AprilTag 测高度差 + 电控 H7 双向串口
# ==================================================================
#  【功能】
#    1. 从电控收 pitch（度），转弧度
#    2. 每帧算相机俯仰角 theta = THETA_MOUNT + IMU_SIGN * pitch
#    3. 用 theta 把 PnP 的 (ty, tz) 解成高度差 d1
#    4. 中值 + EMA 平滑，发回电控
#
#  【协议】(必须和电控 uart_api.c 完全一致)
#     收： ['D']['X'][LEN=4][float32 pitch(度)][CRC8]   8 字节
#     发： ['D']['X'][LEN=4][float32 d1(米)]  [CRC8]   8 字节
#     CRC8: poly 0x07, init 0x00, 不反转, 不末尾异或
#           覆盖前 7 字节（含帧头 D X LEN）
#
#  【使用流程】
#     ① 先跑标定脚本，得到 IMU_SIGN 和 THETA_MOUNT，填到下面
#     ② 本程序启动后，看自检和每秒统计是否正常
#     ③ 正常后把 DEBUG 设成 False，跑正式
#
#  【本版关键约束（踩过的坑）】
#     • K230 串口【没有接收中断】，只能轮询
#     • uart.read(n) 一次只返回 1 字节 → 必须一帧连读 80 次
#     • uart.read() 不带参数会【阻塞】，禁用
#     • bytearray 不支持 del 切片 → 用切片赋值
#     • 分辨率用 320x240（640 帧率只有 12，串口会丢数据）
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
DEBUG       = True      # True = 打印每秒统计 / 逐帧数据（调试用）
                        # False = 只在启动时打几行，正式跑用
USE_DISPLAY = True      # False = 不开屏幕，可再省一点时间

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
#  ③ 尺寸常量（卡尺量，不能用标称值）
# ==================================================================
SIZE = 0.024      # 半码长(米) = 黑框外边长 ÷ 2
D3   = 0.0155     # 码底 → 头部平台面
D2   = 0.0595     # 零点偏移（"齐平"时校准）

# ==================================================================
#  ④ ★ 标定结果（跑完标定脚本后填这里）
# ==================================================================
IMU_SIGN    = 1.0        # pitch 正方向若和相机相反 → -1.0
                         #   ★ 改这个必须重新标定
THETA_MOUNT = 0.00000    # 相机相对云台的安装角（弧度）

# ==================================================================
#  ⑤ 运行时参数
# ==================================================================
TAG_ID      = 0             # 只认这个 ID；None = 不限制
TZ_MIN      = 0.08          # 距离下限（米）
TZ_MAX      = 0.90          # 距离上限（米）
ALPHA       = 0.25          # EMA 系数（越小越稳越慢）
MEDIAN_N    = 7             # 中值窗口帧数（奇数）
PRINT_EVERY = 20            # 每多少帧打一行完整数据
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
_rx_bytes   = 0           # 累计原始字节（诊断用）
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
#  旋转矩阵（只为打印 uup，检查标签有没有贴歪）
# ==================================================================
def _rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def _rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _mm(A, B):
    return ((A[0][0]*B[0][0] + A[0][1]*B[1][0] + A[0][2]*B[2][0],
             A[0][0]*B[0][1] + A[0][1]*B[1][1] + A[0][2]*B[2][1],
             A[0][0]*B[0][2] + A[0][1]*B[1][2] + A[0][2]*B[2][2]),
            (A[1][0]*B[0][0] + A[1][1]*B[1][0] + A[1][2]*B[2][0],
             A[1][0]*B[0][1] + A[1][1]*B[1][1] + A[1][2]*B[2][1],
             A[1][0]*B[0][2] + A[1][1]*B[1][2] + A[1][2]*B[2][2]),
            (A[2][0]*B[0][0] + A[2][1]*B[1][0] + A[2][2]*B[2][0],
             A[2][0]*B[0][1] + A[2][1]*B[1][1] + A[2][2]*B[2][1],
             A[2][0]*B[0][2] + A[2][1]*B[1][2] + A[2][2]*B[2][2]))


def build_R(rx, ry, rz):
    return _mm(_mm(_rot_z(rz), _rot_y(ry)), _rot_x(rx))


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
        Display.init(Display.ST7701, to_ide=False)   # 小屏直出，最快

    sensor.run()

    # ---------------- ★ UART 在相机之后创建 ----------------
    # 有些固件在 Sensor/Display 初始化时会重置 FPIOA，
    # 提前创建的 UART 会失效（表现为收不到任何字节）
    fpioa = FPIOA()
    fpioa.set_function(11, FPIOA.UART2_TXD)
    fpioa.set_function(12, FPIOA.UART2_RXD)
    uart = UART(UART.UART2, 115200)

    print("# ================ 实战程序 v5.0 ================")
    print("# 分辨率 %dx%d  显示 %s  调试 %s"
          % (DETECT_WIDTH, DETECT_HEIGHT,
             "ST7701" if USE_DISPLAY else "关闭",
             "开" if DEBUG else "关"))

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

    # 诊断统计
    imu_cnt    = 0
    stat_ms    = time.ticks_ms()
    last_bytes = 0
    last_imu   = 0
    last_n     = 0
    sec        = 0
    got_sum    = 0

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
        _b_before = _rx_bytes
        for _k in range(RX_DRAIN_N):
            _r = recv_value()
            if _r is not None:
                v = _r
            if (_k & 7) == 0:
                os.exitpoint()
        got_sum += _rx_bytes - _b_before

        if v is not None:
            imu_pitch = v
            imu_ms = now
            imu_lost = False
            imu_cnt += 1
        elif (not imu_lost) and time.ticks_diff(now, imu_ms) > IMU_TIMEOUT_MS:
            imu_lost = True
            # 注意：不清零 imu_pitch，继续用最后已知值更安全

        # ----------------------------------------------------
        # 2. 调试统计
        # ----------------------------------------------------
        if DEBUG and time.ticks_diff(now, stat_ms) >= 1000:
            sec += 1
            bps  = _rx_bytes - last_bytes
            ifps = imu_cnt - last_imu
            lps  = n - last_n
            per  = (got_sum / lps) if lps else 0.0
            print("# [%2ds] 字节 %d/s  帧 %d/s  循环 %d 次/s  每轮 %.1f 字节"
                  "  p0=%+.3f°  imu=%s"
                  % (sec, bps, ifps, lps, per,
                     math.degrees(imu_pitch),
                     "LOST" if imu_lost else "OK"))
            last_bytes = _rx_bytes
            last_imu   = imu_cnt
            last_n     = n
            got_sum    = 0
            stat_ms    = now

        # ----------------------------------------------------
        # 3. 找面积最大的目标标签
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
                # 4. PnP 原始输出（乘 SIZE 转米）
                # ==========================================
                tx = best.x_translation() * SIZE
                ty = best.y_translation() * SIZE
                tz = best.z_translation() * SIZE
                dist_raw = math.sqrt(tx * tx + ty * ty + tz * tz)

                # NaN 检查（NaN 不等于自己）
                if (TZ_MIN <= dist_raw <= TZ_MAX
                        and ty == ty and tz == tz and dist_raw == dist_raw):

                    # ==========================================
                    # 5. ★ 相机俯仰角（每帧现算）
                    # ==========================================
                    theta  = THETA_MOUNT + IMU_SIGN * imu_pitch
                    SIN_TH = math.sin(theta)
                    COS_TH = math.cos(theta)

                    # 两式联立，D 已消掉：
                    #   ty =  D·sinθ + h·cosθ
                    #   tz = −D·cosθ + h·sinθ
                    h = ty * COS_TH + tz * SIN_TH      # 码中心相对相机的高度
                    D = ty * SIN_TH - tz * COS_TH      # 水平距离

                    h_platform = h - SIZE - D3
                    d1_raw = h_platform + D2

                    # ==========================================
                    # 6. 中值 + EMA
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
                    # 7. 发串口
                    # ==========================================
                    send_value(d1_f)

                    # 画面标记
                    img.draw_rectangle([r[0], r[1], r[2], r[3]],
                                       color=(255, 0, 0))
                    img.draw_cross(best.cx(), best.cy(), color=(0, 255, 0))

                    # ==========================================
                    # 8. 逐帧打印（限流）
                    # ==========================================
                    if DEBUG and (n % PRINT_EVERY == 0):
                        R = build_R(best.x_rotation(),
                                    best.y_rotation(),
                                    best.z_rotation())
                        uup = (R[0][1], R[1][1], R[2][1])

                        print("#%d tx=%+.4f ty=%+.4f tz=%+.4f"
                              " uup=(%+.2f,%+.2f,%+.2f)"
                              % (n, tx, ty, tz, uup[0], uup[1], uup[2]))
                        print("     D=%.4f h=%+.4f hp=%+.4f"
                              " | d1=%+.4f d1f=%+.4f"
                              " | th=%+.2f P0=%+.2f imu=%s"
                              % (D, h, h_platform, d1_raw, d1_f,
                                 math.degrees(theta),
                                 math.degrees(imu_pitch),
                                 "LOST" if imu_lost else "OK"))

        # ----------------------------------------------------
        # 9. 推屏幕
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