# ==================================================================
#  脚本 1/2  v5.2 —— θ_mount 标定（批采集 + 稳定确认期 + 电控 H7 协议）
# ==================================================================
#  【流程】
#     手停住 → 稳定判定通过 → 稳定确认期(SETTLE_MS) → 采 8 行
#            → 停 →（你移动）→ 检测到位置变了 → 等下一次稳定 …
#     每一批 8 行 = 一个点，批结束自动并入直线拟合
#
#  【输出】
#     # 开头的行  → 提示信息
#     数字行      → CSV，可直接粘进 Excel
#     point, tz, ty, tx, w, p0
#
#  【关键约束（踩过的坑）】
#     • K230 串口【没有接收中断】，只能轮询
#     • uart.read(n) 一次只返回 1 字节 → 必须一帧连读 80 次
#     • uart.read() 不带参数会【阻塞】，禁用
#     • bytearray 不支持 del 切片 → 用切片赋值
#     • UART 必须在相机/显示初始化之后创建
# ==================================================================
#
import time, math, os, gc
import struct
from machine import UART, FPIOA
from media.sensor import *
from media.display import *
from media.media import *


# ==================================================================
#  参数区
# ==================================================================

# ---------- A. 相机硬件（320x240 专用）----------
DETECT_WIDTH  = 320
DETECT_HEIGHT = 240
f_x = 395.3              # 320x240 内参（不能和 640 的混用）
f_y = 395.2
c_x = 160.2
c_y = 123.6

# ---------- B. 标签尺寸（卡尺量）----------
SIZE = 0.0235             # 半码长(米) = 黑框外边长 ÷ 2
                         #   64mm 码填 0.032；70mm 码填 0.035

# ---------- C. 批采集节奏 ----------
N_PER_POINT = 8          # 每个点采几行
MOVE_DZ     = 0.020      # 判定"你移动了"的距离阈值（米）
                         #   每次只移 1.5cm → 改成 0.012
                         #   手抖误触发 → 加大到 0.03

# ---------- D. 停稳判定（初判）----------
NDET        = 8          # 看最近几次检出的波动（30fps 下 8 次 ≈ 0.27 秒）
STALE_MS    = 2000       # 这 NDET 次检出必须落在多少毫秒内
TH_TX       = 0.004      # tx 峰峰值 < 4mm
TH_TY       = 0.006      # ty 峰峰值 < 6mm（一直不出稳定 → 放宽到 0.010）
TH_TZ       = 0.004      # tz 峰峰值 < 4mm（同上 → 0.008）

# ---------- D2. 稳定确认期（复核）----------
SETTLE_MS   = 1500       # 初判通过后再等多少毫秒才开打
                         #   0    = 老行为（立刻打）
                         #   1500 = 推荐
                         #   3000 = 更保守
                         #   期间又动了 → 回退重新等

# ---------- E. 有效数据门限 ----------
TZ_MIN      = 0.08
TZ_MAX      = 0.90
MIN_TAG_PX  = 45         # 320x240 专用（640 时是 110）
                         #   320 下 48mm 码：0.30m→63px，0.18m→105px
                         #   可标定范围约 0.34 ~ 0.17 m

# ---------- F. 拟合条件 ----------
MIN_POINTS  = 4          # 至少几个点（3 点残差必然为 0）
MIN_SPAN    = 0.15       # 首尾跨度至少多少米
GOOD_RMS    = 0.003      # 残差上限（米）

# ---------- G. 其它 ----------
LOST_RESET_MS = 3000     # 标签丢失多久中断当前批
IMU_SIGN      = 1.0      # IMU pitch 符号（验收不过改 -1.0，然后重新标定）

RX_DRAIN_N    = 80       # 一帧连读几次串口（一次只给 1 字节）

# ---------- H. 串口帧格式（与电控 uart_api 严格对齐）----------
#  ['D']['X'][LEN=4][float32 pitch(度)][CRC8]   共 8 字节
#  CRC8: poly 0x07, init 0x00, 不反转, 不末尾异或，覆盖前 7 字节
HDR0           = 0x44
HDR1           = 0x58
PAYLOAD_LEN    = 4
FRAME_MAX      = 20
FRAME_LEN      = 3 + PAYLOAD_LEN + 1      # 8

PITCH_UNIT_DEG = True


# ==================================================================
#  CRC8
# ==================================================================
def _crc8(buf, n):
    """CRC-8/ATM：poly 0x07, init 0x00，必须和电控 vis_crc8() 一致"""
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
#  串口接收
# ==================================================================
_rx_buf     = bytearray()
_rx_bytes   = 0           # 累计原始字节（保留备用）
_err_cnt    = 0           # uart 异常计数


def recv_value():
    """
    电控 → K230：从字节流里拼出一帧，返回 pitch【弧度】。
    一帧完整的都没有 → 返回 None。

    ⚠ 三个坑：
      1. MicroPython 的 bytearray 不支持 del 切片 → 用切片赋值
      2. uart.read(n) 一次只返回 1 字节 → 调用方要循环多次
      3. uart.read() 不带参数会阻塞 → 禁用
    """
    global _rx_buf, _rx_bytes, _err_cnt

    # ---- 1. 收字节 ----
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
            if len(_rx_buf) > 4096:
                _rx_buf = _rx_buf[-4096:]

    val = None

    # ---- 2. 反复找帧、解帧 ----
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
                if PITCH_UNIT_DEG:
                    raw = raw * 0.017453292519943295
                if -1.6 < raw < 1.6:
                    val = raw
            _rx_buf = _rx_buf[i + total:]
            continue
        else:
            _rx_buf = _rx_buf[i + 1:]

    return val


# ==================================================================
#  最小二乘拟合
# ==================================================================
def fit(pts):
    """
    对 (tz, ty) 拟合直线  ty = a·tz + b
    物理含义：
        a = −tanθ      →  θ = atan(−a)
        b = h/cosθ     →  h = b·cosθ
    """
    n = len(pts)
    sx = sy = sxx = sxy = 0.0
    for p in pts:
        sx += p[0]
        sy += p[1]
        sxx += p[0] * p[0]
        sxy += p[0] * p[1]

    den = n * sxx - sx * sx
    if abs(den) < 1e-12:
        return 0.0, 0.0, 0.0

    a = (n * sxy - sx * sy) / den
    b = (sy - a * sx) / n

    e = 0.0
    for p in pts:
        d = p[1] - (a * p[0] + b)
        e += d * d
    return a, b, math.sqrt(e / n)


def span_of(pts):
    """首尾点的距离跨度（米）"""
    return max(p[0] for p in pts) - min(p[0] for p in pts)


def progress(pts):
    """每收一个点打一行进度"""
    if len(pts) < 2:
        return
    a, b, rms = fit(pts)
    print("# 进度 %d 点  跨度 %.3f m  残差 %.1f mm  θ_cam=%+.2f°"
          % (len(pts), span_of(pts), rms * 1000,
             math.degrees(math.atan(-a))))


def final_block(pts, imu_n, imu_sum, imu_lo, imu_hi):
    """打最终结果，包括直接抄进实战脚本的两个常数"""
    a, b, rms = fit(pts)
    th_cam = math.atan(-a)
    sp = span_of(pts)

    P0 = (imu_sum / imu_n) if imu_n else None
    jit = (imu_hi - imu_lo) if imu_n else 0.0

    th_mount = (th_cam - IMU_SIGN * P0) if P0 is not None else None

    print("")
    print("  ================ 标定结果 ================")
    print("   点数 %d   跨度 %.3f m   残差 %.2f mm"
          % (len(pts), sp, rms * 1000))
    print("   a = %+.5f   b = %+.5f" % (a, b))
    print("   θ_cam = %+.3f deg" % math.degrees(th_cam))
    print("   sinθ_cam = %+.6f" % math.sin(th_cam))
    if P0 is not None:
        print("   P0    = %+.3f deg  (抖动 %.3f deg, IMU %d 帧)"
              % (math.degrees(P0), math.degrees(jit), imu_n))
        print("   θ_mount = %+.3f deg = %+.5f rad"
              % (math.degrees(th_mount), th_mount))
        print("   ---- 抄进实战脚本 ----")
        print("   IMU_SIGN    = %.1f" % IMU_SIGN)
        print("   THETA_MOUNT = %+.5f" % th_mount)
    else:
        print("   ⚠ 没收到 IMU，只能给 θ_cam（不能当 THETA_MOUNT 用）")

    if jit > 0.01:
        print("   ⚠ IMU 抖动 %.2f° > 0.5°：云台动过，P0 不可信，重来"
              % math.degrees(jit))
    if rms > GOOD_RMS:
        print("   ⚠ 残差偏大：推标签时高度变了 / 板歪了 / 云台动了")
    if sp < MIN_SPAN:
        print("   ⚠ 跨度 %.3f m 小于 %.3f，斜率精度不够"
              % (sp, MIN_SPAN))
    print("  ==========================================")


# ==================================================================
#  全局状态（放 try 外面，异常时也能打印现有结果）
# ==================================================================
pts      = []

imu_n    = 0
imu_sum  = 0.0
imu_lo   = 9.0
imu_hi   = -9.0

# ---- 批采集状态机：idle → settle → collect → wait_move → … ----
state     = 'idle'       # idle=等稳定 / settle=稳定确认中
                         # collect=正在采 / wait_move=等移动
cnt       = 0
acc_tz    = 0.0
acc_ty    = 0.0
batch_tz0 = 0.0
last_tz   = None
settle_ms = 0            # 进入"稳定确认期"的时刻
point_id  = 0
done      = False


# ==================================================================
#  主程序
# ==================================================================
sensor = None
try:
    # ---------------- 相机 ----------------
    sensor = Sensor(width=DETECT_WIDTH, height=DETECT_HEIGHT)
    sensor.reset()
    sensor.set_framesize(width=DETECT_WIDTH, height=DETECT_HEIGHT)
    sensor.set_pixformat(Sensor.GRAYSCALE)
    Display.init(Display.VIRT, width=DETECT_WIDTH, height=DETECT_HEIGHT, fps=60, to_ide=True)#只ide
    sensor.run()

    # ---------------- ★ UART 在相机之后创建 ----------------
    fpioa = FPIOA()
    fpioa.set_function(11, FPIOA.UART2_TXD)
    fpioa.set_function(12, FPIOA.UART2_RXD)
    uart = UART(UART.UART2, 115200)

    print("# ================ 标定脚本 v5.2 ================")
    print("# 相机 %dx%d   f=(%.2f, %.2f)   c=(%.2f, %.2f)"
          % (DETECT_WIDTH, DETECT_HEIGHT, f_x, f_y, c_x, c_y))
    print("# 尺寸 SIZE=%.4f m   MIN_TAG_PX=%d" % (SIZE, MIN_TAG_PX))
    print("# 初判 NDET=%d 次 / TH=(%.3f, %.3f, %.3f) m"
          % (NDET, TH_TX, TH_TY, TH_TZ))
    print("# 稳定确认期 SETTLE_MS=%d ms" % SETTLE_MS)
    print("# 拟合 MIN_POINTS=%d  MIN_SPAN=%.2f m  GOOD_RMS=%.1f mm"
          % (MIN_POINTS, MIN_SPAN, GOOD_RMS * 1000))
    print("# 串口 每帧连读 %d 次" % RX_DRAIN_N)

    # ---------------- 启动自检 ----------------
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

    n        = 0
    p0       = 0.0       # 最近一次收到的 pitch（弧度）
    win      = []        # 最近 NDET 次检出：(tx, ty, tz, 时间戳)
    loss_ms  = 0
    small_n  = 0

    print("point,tz,ty,tx,w,p0")
    print("# 就绪：推到位置停住，等稳定确认后会采 %d 行" % N_PER_POINT)
    print("")

    while True:
        fps.tick()
        os.exitpoint()
        img = sensor.snapshot()
        n += 1
        now = time.ticks_ms()

        # ----------------------------------------------------
        # 1. ★ 收 IMU：连读 80 次，每解出一帧都计入统计
        # ----------------------------------------------------
        for _k in range(RX_DRAIN_N):
            _r = recv_value()
            if _r is not None:
                p0 = _r
                imu_n += 1
                imu_sum += _r
                if _r < imu_lo: imu_lo = _r
                if _r > imu_hi: imu_hi = _r
            if (_k & 7) == 0:
                os.exitpoint()

        # ----------------------------------------------------
        # 2. 找画面里面积最大的标签
        # ----------------------------------------------------
        best = None
        best_a = 0
        for t in img.find_apriltags(fx=f_x, fy=f_y, cx=c_x, cy=c_y):
            r = t.rect()
            a = r[2] * r[3]
            if a > best_a:
                best_a, best = a, t

        if best is None:
            if loss_ms and time.ticks_diff(now, loss_ms) > LOST_RESET_MS:
                if state == 'collect':
                    print("# 点 #%d 中断（标签丢失）" % point_id)
                elif state == 'settle':
                    print("# 稳定确认中断（标签丢失）")
                state = 'idle'
                win = []
                loss_ms = 0
        else:
            loss_ms = now
            r = best.rect()

            tx = best.x_translation() * SIZE
            ty = best.y_translation() * SIZE
            tz = best.z_translation() * SIZE
            w  = r[2]

            dist = math.sqrt(tx * tx + ty * ty + tz * tz)

            img.draw_rectangle([r[0], r[1], r[2], r[3]], color=255)

            if w < MIN_TAG_PX:
                small_n += 1
                if small_n % 50 == 0:
                    print("# 太小 w=%d < %d，不采（靠近些）"
                          % (w, MIN_TAG_PX))
            else:
                # --------------------------------------------
                # 3. 停稳判定（初判）
                # --------------------------------------------
                win.append((tx, ty, tz, now))
                if len(win) > NDET:
                    win.pop(0)

                ok = False
                if len(win) == NDET:
                    dt = time.ticks_diff(win[-1][3], win[0][3])
                    if dt <= STALE_MS:
                        xs = [q[0] for q in win]
                        ys = [q[1] for q in win]
                        zs = [q[2] for q in win]
                        if (max(xs) - min(xs) < TH_TX and
                                max(ys) - min(ys) < TH_TY and
                                max(zs) - min(zs) < TH_TZ):
                            ok = True

                if ok:
                    # ==================================
                    # 4. 状态机
                    # ==================================

                    # 4.1 等移动状态：判断有没有挪位置
                    if state == 'wait_move':
                        if last_tz is not None and abs(tz - last_tz) > MOVE_DZ:
                            state = 'idle'
                            print("# 检测到移动，等你停稳")

                    # 4.2 空闲 → 进入"稳定确认期"
                    if state == 'idle':
                        state = 'settle'
                        settle_ms = now
                        print("# 检测到稳定，等 %.1f 秒确认..."
                              % (SETTLE_MS / 1000.0))

                    # 4.3 稳定确认期 → 熬够时间才开始采
                    if state == 'settle':
                        if time.ticks_diff(now, settle_ms) >= SETTLE_MS:
                            state = 'collect'
                            cnt = 0
                            acc_tz = 0.0
                            acc_ty = 0.0
                            batch_tz0 = tz
                            point_id += 1
                            print("# ======== 点 #%d 开始采集 ========"
                                  % point_id)

                    # 4.4 采集中：每帧打一行，采满就收
                    if state == 'collect':
                        cnt += 1
                        acc_tz += tz
                        acc_ty += ty
                        print("%d,%.5f,%.5f,%.5f,%d,%.5f"
                              % (point_id, tz, ty, tx, w, p0))

                        if cnt >= N_PER_POINT:
                            m_tz = acc_tz / cnt
                            m_ty = acc_ty / cnt
                            last_tz = m_tz
                            state = 'wait_move'
                            print("# ======== 点 #%d 完成: tz=%.5f ty=%.5f ========"
                                  % (point_id, m_tz, m_ty))

                            pts.append([m_tz, m_ty, 1])
                            progress(pts)

                            if (not done and len(pts) >= MIN_POINTS
                                    and span_of(pts) >= MIN_SPAN):
                                a, b, rms = fit(pts)
                                if rms <= GOOD_RMS:
                                    final_block(pts, imu_n, imu_sum,
                                                imu_lo, imu_hi)
                                    done = True
                else:
                    # ==================================
                    # 4.5 不稳定
                    # ==================================
                    if state == 'settle':
                        # 确认期被打断 → 回退，重新等
                        state = 'idle'
                        print("# 稳定被打断，重新等")
                    elif (state == 'collect' and
                          abs(tz - batch_tz0) > MOVE_DZ):
                        # 采集中真移动了 → 中断当前批
                        print("# 点 #%d 中断（移动了）" % point_id)
                        state = 'idle'

        Display.show_image(img)
        if n % 100 == 0:
            gc.collect()

# ---------------- 退出时也打印 ----------------
except KeyboardInterrupt:
    print("user stop")
    if len(pts) >= 2:
        final_block(pts, imu_n, imu_sum, imu_lo, imu_hi)

except BaseException as e:
    print("Exception '%s'" % e)
    if len(pts) >= 2:
        final_block(pts, imu_n, imu_sum, imu_lo, imu_hi)

finally:
    if isinstance(sensor, Sensor):
        sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)