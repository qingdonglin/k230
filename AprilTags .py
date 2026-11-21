# ==================================================================
#  脚本 2/2  ——  实战（电控 H7 协议版）
# ==================================================================
#  【本版改动】
#    ① 发送帧：15 字节 AA55+3float+XOR  →  8 字节 'DX'+LEN+float+CRC8
#       而且只发 d1（电控不再需要 lat 和 D）
#    ② 新增接收：从电控收 pitch（度），转弧度
#    ③ SIN_TH 常数废弃 → 每帧现算 theta = THETA_MOUNT + IMU_SIGN*pitch
#
#  【协议】（必须和电控 uart_api 完全一致）
#     收： ['D']['X'][LEN=4][float32 pitch(度)][CRC8]   8 字节
#     发： ['D']['X'][LEN=4][float32 d1(米)]  [CRC8]   8 字节
#     CRC8: poly 0x07, init 0x00, 覆盖前 7 字节（含帧头）
#
#  【打印内容】每 PRINT_EVERY 帧打一次，两行：
#    #120 tx=-0.0012 ty=-0.0023 tz=-0.2460 uup=(+0.01,-1.00,-0.07)
#         D=0.2455 h=-0.0160 hp=-0.0500 | d1=+0.0000 d1f=+0.0000
#         | th=+3.62 P0=+3.62 imu=OK fps=22.3
# ==================================================================

import time, math, os, gc
import struct
from machine import UART, FPIOA
from media.sensor import *
from media.display import *
from media.media import *

# ============================================================
#  串口
# ============================================================
fpioa = FPIOA()
fpioa.set_function(11, FPIOA.UART2_TXD)
fpioa.set_function(12, FPIOA.UART2_RXD)
uart = UART(UART.UART2, 115200)

# ============================================================
#  分辨率与内参（640x480 专用，换 320 要整套换）
# ============================================================
DETECT_WIDTH  = 640
DETECT_HEIGHT = 480

f_x = 790.62
f_y = 790.41
c_x = 320.36
c_y = 247.18

# ============================================================
#  尺寸常量
# ============================================================
SIZE = 0.024      # 半码长(米) = 黑框外边长 ÷ 2
D3   = 0.0155     # 码底 → 头部平台面
D2   = 0.0595     # 零点偏移（按"建议D2"重标后填）

# ============================================================
#  ★ 标定结果（跑完脚本 1 后抄过来）
# ============================================================
IMU_SIGN    = 1.0        # IMU pitch 正方向若和相机相反 → -1.0
                         #   ★ 改这个必须回脚本 1 重新标定
THETA_MOUNT = 0.00000    # 相机相对云台的安装角（弧度）
                         #   脚本 1 会直接打印这个数，别自己换算

# ============================================================
#  运行时参数
# ============================================================
TAG_ID = 0                  # 只认这个 ID；None = 不限制
TZ_MIN, TZ_MAX = 0.08, 0.90 # 有效距离窗口（米）
ALPHA       = 0.25          # EMA 系数（越小越稳越慢）
MEDIAN_N    = 7             # 中值窗口帧数（抗单帧野值）
PRINT_EVERY = 20            # 每多少帧打印一次
                            #   原来是 1，每帧两行会把帧率拖到 11
                            #   改成 20，帧率能上去
EDGE_MARGIN = 0             # 标签离画面边缘的最小像素（0 = 不限制）
IMU_TIMEOUT_MS = 500        # 多久没收到 IMU 判 LOST（毫秒）

# ============================================================
#  串口帧格式（与电控 H7 严格对齐）
# ============================================================
#  一帧 8 字节：
#     [0]  'D'  = 0x44
#     [1]  'X'  = 0x58
#     [2]  LEN  = payload 长度 = 4
#     [3..6]    float32 小端
#     [7]  CRC8 = 覆盖前 7 字节（含帧头 D X LEN）
#
#  CRC8 参数：poly = 0x07，init = 0x00，无反转、无末尾异或
#             —— 和电控 vis_crc8() 逐位一致
HDR0           = 0x44     # 'D'
HDR1           = 0x58     # 'X'
PAYLOAD_LEN    = 4        # 只装一个 float
FRAME_MAX      = 20       # 和电控 VIS_FRAME_MAX 一致
FRAME_LEN      = 3 + PAYLOAD_LEN + 1      # = 8 字节

PITCH_UNIT_DEG = True     # ★ 电控发的是"度"（imu->Angles.pitch），
                          #   这里转成弧度再用。
                          #   以后电控改成发弧度就设 False


# ============================================================
#  CRC8（必须和电控一致）
# ============================================================
def _crc8(buf, n):
    """
    CRC-8/ATM：poly = 0x07，init = 0x00
    电控那边 vis_crc8() 用的是同一套参数，差一点就全帧校验失败。
    """
    crc = 0
    for i in range(n):
        crc ^= buf[i]                    # 先把字节异或进来
        for _ in range(8):               # 再逐位处理
            if crc & 0x80:               # 最高位为 1
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:                        # 最高位为 0
                crc = (crc << 1) & 0xFF
    return crc


# ============================================================
#  发送：K230 → 电控（只发 d1）
# ============================================================
def send_value(v):
    """
    组装 8 字节帧：
        'D' 'X'  LEN=4  <float32 v 小端>  CRC8(前7字节)
    """
    frame = bytearray(3 + PAYLOAD_LEN + 1)
    frame[0] = HDR0
    frame[1] = HDR1
    frame[2] = PAYLOAD_LEN
    frame[3:7] = struct.pack('<f', v)      # 小端 float
    frame[7] = _crc8(frame, 7)             # 覆盖前 7 字节
    uart.write(bytes(frame))


# ============================================================
#  接收：电控 → K230（收 pitch）
# ============================================================
_rx_buf = bytearray()     # 攒半截帧用的缓冲区


def recv_value():
    """
    从字节流里拼出一帧，返回 pitch【弧度】；没有完整帧返回 None。

    为什么需要它：串口只给字节顺序，不告诉你哪几个字节是一帧。
    所以要靠帧头定位、靠 LEN 定长、靠 CRC8 确认。
    """
    global _rx_buf

    # ---- 1. 把硬件里积压的字节搬进缓冲区（不阻塞）----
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
            _rx_buf.extend(d)
            if len(_rx_buf) > 256:         # 防垃圾堆积爆内存
                del _rx_buf[0:len(_rx_buf) - 256]

    val = None

    # ---- 2. 反复找帧、解帧，返回最新的那个 ----
    while True:
        # 2.1 找帧头 'D''X'
        i = -1
        for k in range(len(_rx_buf) - 1):
            if _rx_buf[k] == HDR0 and _rx_buf[k + 1] == HDR1:
                i = k
                break

        # 2.2 没找到：只留最后 1 字节（可能是半个 'DX'）
        if i < 0:
            if len(_rx_buf) > 1:
                del _rx_buf[0:len(_rx_buf) - 1]
            break

        # 2.3 至少要 3 字节才能读到 LEN
        if len(_rx_buf) - i < 3:
            if i:
                del _rx_buf[0:i]
            break

        plen  = _rx_buf[i + 2]
        total = 3 + plen + 1

        # 2.4 长度非法 → 假帧头，丢 1 字节重找
        if total > FRAME_MAX:
            del _rx_buf[0:i + 1]
            continue

        # 2.5 整帧还没收齐 → 等下次
        if len(_rx_buf) - i < total:
            if i:
                del _rx_buf[0:i]
            break

        # 2.6 校验（覆盖前 total-1 字节，含帧头）
        if _crc8(_rx_buf[i:i + total - 1], total - 1) == _rx_buf[i + total - 1]:
            if plen == PAYLOAD_LEN:
                raw = struct.unpack('<f', bytes(_rx_buf[i + 3:i + 7]))[0]

                # ★ 度 → 弧度
                if PITCH_UNIT_DEG:
                    raw = raw * 0.017453292519943295

                # 弧度合理性检查（±1.6 rad ≈ ±91°）
                if -1.6 < raw < 1.6:
                    val = raw

            del _rx_buf[0:i + total]
            continue                        # 继续清缓冲，要最新的
        else:
            del _rx_buf[0:i + 1]            # 假帧头，只丢 1 字节

    return val


# ============================================================
#  旋转矩阵（只为打印 uup，检查标签有没有贴歪）
# ============================================================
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
    """R = Rz·Ry·Rx，R 的列 = 标签各轴在相机系中的方向"""
    return _mm(_mm(_rot_z(rz), _rot_y(ry)), _rot_x(rx))


# ============================================================
#  主程序
# ============================================================
sensor = None
try:
    sensor = Sensor(width=DETECT_WIDTH, height=DETECT_HEIGHT)
    sensor.reset()
    sensor.set_framesize(width=DETECT_WIDTH, height=DETECT_HEIGHT)
    sensor.set_pixformat(Sensor.GRAYSCALE)
    Display.init(Display.VIRT, width=DETECT_WIDTH, height=DETECT_HEIGHT,
                 fps=60, to_ide=True)
    sensor.run()

    fps = time.clock()

    d1_f     = None      # 平滑后的 d1
    d1_buf   = []        # 中值窗口
    n        = 0         # 帧计数
    imu_pitch = 0.0      # 最近一次收到的 pitch（弧度）
    imu_ms    = 0        # 最近一次收到的时刻
    imu_lost  = True     # 是否已超时

    while True:
        fps.tick()
        os.exitpoint()
        img = sensor.snapshot()
        n += 1
        now = time.ticks_ms()

        # ----------------------------------------------------
        # 1. 收 IMU
        # ----------------------------------------------------
        v = recv_value()
        if v is not None:
            imu_pitch = v                    # 更新最新值（弧度）
            imu_ms = now                     # 刷新时间戳
            imu_lost = False
        elif (not imu_lost) and time.ticks_diff(now, imu_ms) > IMU_TIMEOUT_MS:
            imu_lost = True
            # 注意：这里不清零 imu_pitch！
            # 断了之后继续用最后已知值，比突然归零安全得多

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
                # ===== PnP 原始输出（米） =====
                tx = best.x_translation() * SIZE
                ty = best.y_translation() * SIZE
                tz = best.z_translation() * SIZE
                dist_raw = math.sqrt(tx * tx + ty * ty + tz * tz)

                # NaN 检查：NaN 不等于自己，比较会返回 False
                if (TZ_MIN <= dist_raw <= TZ_MAX
                        and ty == ty and tz == tz and dist_raw == dist_raw):

                    # ==========================================
                    # 3. ★ 每帧算相机俯仰角
                    # ==========================================
                    # 马 imu 的 pitch（云台相对水平）
                    # 加上相机相对云台的安装角 θ_mount
                    theta  = THETA_MOUNT + IMU_SIGN * imu_pitch
                    SIN_TH = math.sin(theta)
                    COS_TH = math.cos(theta)

                    # ===== 精确解（两式联立，D 已消掉） =====
                    #   ty =  D·sinθ + h·cosθ
                    #   tz = −D·cosθ + h·sinθ
                    h = ty * COS_TH + tz * SIN_TH      # 码中心相对相机的高度
                    D = ty * SIN_TH - tz * COS_TH      # 水平距离

                    h_platform = h - SIZE - D3
                    d1_raw = h_platform + D2

                    # ==========================================
                    # 4. 中值 + EMA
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
                    # 5. ★ 发串口（8 字节，只发 d1）
                    # ==========================================
                    send_value(d1_f)

                    # ===== 画面标记 =====
                    img.draw_rectangle([r[0], r[1], r[2], r[3]], color=(255, 0, 0))
                    img.draw_cross(best.cx(), best.cy(), color=(0, 255, 0))

                    # ==========================================
                    # 6. 打印（限流）
                    # ==========================================
                    if n % PRINT_EVERY == 0:
                        # 顺便算一下"实测姿态"，方便检查标签有没有贴歪
                        R = build_R(best.x_rotation(),
                                    best.y_rotation(),
                                    best.z_rotation())
                        uup = (R[0][1], R[1][1], R[2][1])

                        print("#%d tx=%+.4f ty=%+.4f tz=%+.4f uup=(%+.2f,%+.2f,%+.2f)" %
                              (n, tx, ty, tz, uup[0], uup[1], uup[2]))
                        print("     D=%.4f h=%+.4f hp=%+.4f | d1=%+.4f d1f=%+.4f"
                              " | th=%+.2f P0=%+.2f imu=%s fps=%.1f" %
                              (D, h, h_platform, d1_raw, d1_f,
                               math.degrees(theta),
                               math.degrees(imu_pitch),
                               "LOST" if imu_lost else "OK",
                               fps.fps()))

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
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)