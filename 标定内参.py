# ==================================================================
#  脚本 1/2  ——  θ_mount 标定（B 法）
# ==================================================================
#  【做的事】
#    ① 全程平均 IMU 的 pitch            → P0
#    ② 你前后推标签，自动收点做直线拟合  → θ_cam
#    ③ θ_mount = θ_cam − IMU_SIGN·P0
#
#  【怎么做】
#    1. 车和云台摆好，之后全程钉死不动（轮子、云台都别碰）
#    2. 标签贴硬板上推，先推到最远 0.40 m，停住
#    3. 每往里 4 cm 停一下，等屏幕出 ">> 收点 #n"
#       0.40 → 0.36 → 0.32 → 0.28 → 0.24
#    4. 收满 4 点且跨度 > 15 cm，打 ★ 结果 ★
#    5. 把 THETA_MOUNT / IMU_SIGN 抄进脚本 2
#    想重来：把标签挡 3 秒，已收的点自动清空
#
#  【原理】 ty = −tanθ·tz + h/cosθ   ← 直线，斜率 a = −tanθ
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

# ---------------- 尺寸 ----------------
SIZE = 0.024          # 半码长(米)，卡尺量黑框边长÷2

# ---------------- 采集门限 ----------------
TZ_MIN, TZ_MAX = 0.08, 0.90
MIN_TAG_PX    = 110   # 标签宽度小于这个不收（进翻转区）
WIN           = 12    # 稳定判定窗口
STABLE_TZ     = 0.004
STABLE_TY     = 0.006
NEW_PT_DZ     = 0.025
LOST_RESET_MS = 3000
MIN_POINTS    = 4
MIN_SPAN      = 0.15
GOOD_RMS      = 0.003

IMU_SIGN = 1.0        # ★ 验收不过就改 -1.0（脚本 2 同步改）

# ---------------- IMU 解析：[AA][55]+<f pitch>+[XOR] = 7B ----------------
IMU_LEN = 7
_imu_buf = bytearray()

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


# ---------------- 最小二乘 ----------------
def fit(pts):
    n = len(pts)
    sx = sy = sxx = sxy = 0.0
    for p in pts:
        sx += p[0]; sy += p[1]
        sxx += p[0]*p[0]; sxy += p[0]*p[1]
    den = n*sxx - sx*sx
    if abs(den) < 1e-12:
        return 0.0, 0.0, 0.0
    a = (n*sxy - sx*sy)/den
    b = (sy - a*sx)/n
    e = 0.0
    for p in pts:
        d = p[1] - (a*p[0] + b)
        e += d*d
    return a, b, math.sqrt(e/n)


def add_point(pts, tz, ty):
    for p in pts:
        if abs(p[0] - tz) < NEW_PT_DZ:
            k = p[2]
            p[0] = (p[0]*k + tz)/(k+1)
            p[1] = (p[1]*k + ty)/(k+1)
            p[2] = k + 1
            return False
    pts.append([tz, ty, 1])
    return True


def summarize(pts, imu_n, imu_sum, imu_lo, imu_hi, final):
    a, b, rms = fit(pts)
    th_cam = math.atan(-a)
    span = max(p[0] for p in pts) - min(p[0] for p in pts)

    if imu_n > 0:
        P0 = imu_sum/imu_n
        jit = imu_hi - imu_lo
        th_mount = th_cam - IMU_SIGN*P0
    else:
        P0 = None
        jit = 0.0
        th_mount = None

    ok = (len(pts) >= MIN_POINTS and span >= MIN_SPAN and rms <= GOOD_RMS
          and imu_n > 0 and jit <= 0.01)

    if not final and not ok:
        print("  [%d点 跨度%.3f 残差%.1fmm] θ_cam=%+.2f°  P0=%s  θ_mount=%s"
              % (len(pts), span, rms*1000, math.degrees(th_cam),
                 ("%+.2f°" % math.degrees(P0)) if P0 is not None else "--",
                 ("%+.2f°" % math.degrees(th_mount)) if th_mount is not None else "--"))
        return

    print("")
    print("  ================ 标定结果 ================")
    print("   点数 %d   跨度 %.3f m   残差 %.2f mm"
          % (len(pts), span, rms*1000))
    print("   a = %+.5f   b = %+.5f" % (a, b))
    print("   θ_cam = %+.3f deg" % math.degrees(th_cam))
    if P0 is not None:
        print("   P0    = %+.3f deg   (抖动 %.3f deg, 共 %d 帧)"
              % (math.degrees(P0), math.degrees(jit), imu_n))
        print("   θ_mount = %+.3f deg = %+.5f rad"
              % (math.degrees(th_mount), th_mount))
        print("")
        print("   ---- 抄进脚本 2 ----")
        print("   IMU_SIGN    = %.1f" % IMU_SIGN)
        print("   THETA_MOUNT = %+.5f" % th_mount)
        print("   SIN_TH      = %+.5f" % math.sin(th_cam))
        print("   --------------------")
    else:
        print("   ⚠ 没收到 IMU，只能给 θ_cam = %+.3f deg"
              % math.degrees(th_cam))

    if jit > 0.01:
        print("   ⚠ IMU 抖动 %.2f° > 0.5°，云台动过 → P0 不可信，重来"
              % math.degrees(jit))
    if rms > GOOD_RMS:
        print("   ⚠ 残差大：推标签时高度变了 / 板歪了")
    print("  ==========================================")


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
    win = []
    pts = []
    lost_ms = 0
    n = 0
    imu_n = 0
    imu_sum = 0.0
    imu_lo = 9.0
    imu_hi = -9.0
    done = False

    print("标定开始：车/云台别动；推标签 0.40→0.24，每 4cm 停一下")

    while True:
        fps.tick()
        os.exitpoint()
        img = sensor.snapshot()
        n += 1
        now = time.ticks_ms()

        # ---- IMU 累计 ----
        p = imu_poll()
        if p is not None:
            imu_sum += p
            imu_n += 1
            if p < imu_lo: imu_lo = p
            if p > imu_hi: imu_hi = p

        # ---- 找最大标签 ----
        best = None
        best_a = 0
        for t in img.find_apriltags(fx=f_x, fy=f_y, cx=c_x, cy=c_y):
            r = t.rect()
            a = r[2]*r[3]
            if a > best_a:
                best_a, best = a, t

        if best is None:
            win = []
            if lost_ms and time.ticks_diff(now, lost_ms) > LOST_RESET_MS:
                if pts:
                    print(">> 标签丢失，清空 %d 点重新开始" % len(pts))
                pts = []
                lost_ms = 0
                done = False
        else:
            lost_ms = now
            r = best.rect()
            tx = best.x_translation()*SIZE
            ty = best.y_translation()*SIZE
            tz = best.z_translation()*SIZE
            dist = math.sqrt(tx*tx + ty*ty + tz*tz)

            ok_frame = (TZ_MIN <= dist <= TZ_MAX
                        and r[2] >= MIN_TAG_PX
                        and abs(ty) < 0.5)

            if ok_frame:
                win.append((tz, ty))
                if len(win) > WIN:
                    win.pop(0)

                img.draw_rectangle([r[0], r[1], r[2], r[3]], color=255)
                img.draw_cross(best.cx(), best.cy(), color=255)

                if len(win) == WIN:
                    tzs = sorted([q[0] for q in win])
                    tys = sorted([q[1] for q in win])
                    if (tzs[-1]-tzs[0] < STABLE_TZ and
                        tys[-1]-tys[0] < STABLE_TY):
                        m_tz = tzs[len(tzs)//2]
                        m_ty = tys[len(tys)//2]
                        if add_point(pts, m_tz, m_ty):
                            print(">> 收点 #%d  D=%.3f  tz=%+.4f  ty=%+.4f"
                                  % (len(pts), abs(m_tz), m_tz, m_ty))
                        if len(pts) >= 3:
                            span = max(q[0] for q in pts) - min(q[0] for q in pts)
                            if span >= MIN_SPAN:
                                summarize(pts, imu_n, imu_sum, imu_lo, imu_hi, False)
                                if not done and len(pts) >= MIN_POINTS:
                                    summarize(pts, imu_n, imu_sum, imu_lo, imu_hi, True)
                                    done = True
            else:
                win = []

            try:
                img.draw_string(8, 8, "N=%d  D=%.3f  P0=%.1f"
                                % (len(pts), dist,
                                   math.degrees(imu_sum/imu_n) if imu_n else 0),
                                color=255)
            except Exception:
                pass

        Display.show_image(img)
        if n % 100 == 0:
            gc.collect()

except KeyboardInterrupt:
    print("user stop")
    if len(pts) >= 3:
        summarize(pts, imu_n, imu_sum, imu_lo, imu_hi, True)
except BaseException as e:
    print("Exception '%s'" % e)
finally:
    if isinstance(sensor, Sensor):
        sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)