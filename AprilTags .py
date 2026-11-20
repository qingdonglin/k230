# ==================================================================
#  脚本 2/2  ——  实战：θ_cam = θ_mount + IMU_SIGN·imu_pitch
# ==================================================================
#  【必须先做】跑脚本 1 标定，把 THETA_MOUNT / IMU_SIGN 填到这里
#  【验收】车原地倾斜 3°，d1 变化应 < 1 mm
#          变了 → 两个脚本的 IMU_SIGN 都改 -1.0，重标
# ==================================================================

import time, math, os, gc
import struct
from machine import UART, FPIOA
from media.sensor import *
from media.display import *
from media.media import *

# ---------------- 串口 ----------------
fpioa = FPIOA()
fpioa.set_function(11, FPIOA.UART2_TXD)
fpioa.set_function(12, FPIOA.UART2_RXD)
uart = UART(UART.UART2, 115200)

# ---------------- 内参 ----------------
DETECT_WIDTH  = 640
DETECT_HEIGHT = 480
f_x = 790.62
f_y = 790.41
c_x = 320.36
c_y = 247.18

# ---------------- 尺寸常量 ----------------
SIZE = 0.024      # 半码长(米)
D3   = 0.0155     # 码底 → 头部平台面
D2   = 0.0548     # 零点偏移（平齐时 D2 = SIZE + D3 − h）

# ---------------- ★ 标定结果（来自脚本 1） ----------------
IMU_SIGN    = 1.0        # ★
THETA_MOUNT = 0.00000    # ★ 填脚本 1 给的 THETA_MOUNT (rad)

# ---------------- 其它 ----------------
TAG_ID = 0
TZ_MIN, TZ_MAX = 0.08, 0.90
ALPHA = 0.25
MEDIAN_N = 7
PRINT_EVERY = 20
EDGE_MARGIN = 0
IMU_TIMEOUT_MS = 500


# ---------------- UART 发送 ----------------
def send_frame(lat, dist, d1):
    payload = struct.pack('<fff', lat, dist, d1)
    chk = 0
    for b in payload:
        chk ^= b
    uart.write(bytes([0xAA, 0x55]) + payload + bytes([chk]))


# ---------------- ★ IMU 接收 ----------------
IMU_LEN = 7
_imu_buf = bytearray()
imu_pitch = 0.0
imu_ms = 0
imu_lost = True


def imu_poll():
    global _imu_buf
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
            _imu_buf.extend(d)
            if len(_imu_buf) > 256:
                del _imu_buf[0:len(_imu_buf) - 256]

    val = None
    while True:
        i = -1
        for k in range(len(_imu_buf) - 1):
            if _imu_buf[k] == 0xAA and _imu_buf[k+1] == 0x55:
                i = k
                break
        if i < 0:
            if len(_imu_buf) > 1:
                del _imu_buf[0:len(_imu_buf) - 1]
            break
        if len(_imu_buf) - i < IMU_LEN:
            if i:
                del _imu_buf[0:i]
            break
        pay = _imu_buf[i+2:i+6]
        chk = 0
        for b in pay:
            chk ^= b
        if chk == _imu_buf[i+6]:
            p = struct.unpack('<f', bytes(pay))[0]
            del _imu_buf[0:i+IMU_LEN]
            if -1.6 < p < 1.6:
                val = p
            break
        else:
            del _imu_buf[0:i+2]
    return val


def update_imu(now):
    global imu_pitch, imu_ms, imu_lost
    v = imu_poll()
    if v is not None:
        imu_pitch = v
        imu_ms = now
        imu_lost = False
    elif (not imu_lost) and time.ticks_diff(now, imu_ms) > IMU_TIMEOUT_MS:
        imu_lost = True        # 只是标记，继续用最后已知值


# ---------------- 旋转矩阵（只为打印 uup） ----------------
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
    d1_f = None
    d1_buf = []
    n = 0

    while True:
        fps.tick()
        os.exitpoint()
        img = sensor.snapshot()
        n += 1
        now = time.ticks_ms()

        update_imu(now)                                    # ★

        # ---------- 找面积最大的目标标签 ----------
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
                tx = best.x_translation() * SIZE
                ty = best.y_translation() * SIZE
                tz = best.z_translation() * SIZE
                dist_raw = math.sqrt(tx*tx + ty*ty + tz*tz)

                if TZ_MIN <= dist_raw <= TZ_MAX:

                    # ===== ★ 每帧算 θ_cam =====
                    theta  = THETA_MOUNT + IMU_SIGN * imu_pitch
                    SIN_TH = math.sin(theta)
                    COS_TH = math.cos(theta)

                    h = ty * COS_TH + tz * SIN_TH
                    D = ty * SIN_TH - tz * COS_TH

                    h_platform = h - SIZE - D3
                    d1_raw = h_platform + D2

                    d1_buf.append(d1_raw)
                    if len(d1_buf) > MEDIAN_N:
                        d1_buf.pop(0)
                    med = sorted(d1_buf)[len(d1_buf)//2]
                    if d1_f is None:
                        d1_f = med
                    else:
                        d1_f = ALPHA * med + (1.0 - ALPHA) * d1_f

                    send_frame(tx, D, d1_f)

                    img.draw_rectangle([r[0], r[1], r[2], r[3]], color=(255, 0, 0))
                    img.draw_cross(best.cx(), best.cy(), color=(0, 255, 0))

                    if n % PRINT_EVERY == 0:
                        R = build_R(best.x_rotation(),
                                    best.y_rotation(),
                                    best.z_rotation())
                        uup = (R[0][1], R[1][1], R[2][1])

                        print("#%d tx=%+.4f ty=%+.4f tz=%+.4f uup=(%+.2f,%+.2f,%+.2f)"
                              % (n, tx, ty, tz, uup[0], uup[1], uup[2]))
                        print("     D=%.4f h=%+.4f hp=%+.4f | d1=%+.4f d1f=%+.4f"
                              " | th=%+.2f P0=%+.2f imu=%s fps=%.1f"
                              % (D, h, h_platform, d1_raw, d1_f,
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