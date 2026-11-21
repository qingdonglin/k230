# ==================================================================
#  脚本 1/2  v4.1 —— θ_mount 标定（批采集模式 + 电控 H7 协议）
# ==================================================================
#  【本版改动】
#     串口协议改成与电控 H7 的 uart_api 完全一致：
#         ['D']['X'][LEN=4][float32 小端 4B][CRC8]   共 8 字节
#         CRC8 = poly 0x07，init 0x00，覆盖前 7 字节
#         pitch 由电控以【度】发送，本代码自动转【弧度】
#     其余逻辑（批采集、状态机、拟合）一行未动。
#
#  【流程】
#     停稳 → 打印 8 行 → 自动停止打印 →（你移动标签）
#          → 检测到位置变了 → 等下一次停稳 → 再打印 8 行 …
#
#     每一批 8 行 = 一个点，批结束自动并入直线拟合
#
#  【输出】
#     # 开头的行  → 提示信息（进度、状态、报警）
#     数字行      → CSV，可直接粘进 Excel
#
#  【CSV 格式】
#     point, tz, ty, tx, w, p0
#     point = 第几个点（同一批 8 行编号相同）
#     tz    = PnP 的 z，单位米，恒为负
#     ty    = PnP 的 y，单位米
#     tx    = PnP 的 x，单位米
#     w     = 标签在画面里的像素宽
#     p0    = IMU 的 pitch，单位【弧度】
#             （电控发的是"度"，代码里已自动转弧度；
#               没接 IMU 就一直 0.00000）
# ==================================================================

import time, math, os, gc
import struct                        # struct：float ↔ 4 字节互转
from machine import UART, FPIOA
from media.sensor import *
from media.display import *
from media.media import *


# ==================================================================
#  参数区 —— 需要调整的都在这里
# ==================================================================

# ---------- A. 相机硬件（换了分辨率就必须整套换，不能混用）----------
DETECT_WIDTH  = 640      # 采集分辨率宽。改 320 时，下面四个内参全要换
DETECT_HEIGHT = 480      # 采集分辨率高
f_x = 790.62             # x 方向焦距（像素），640x480 专用
f_y = 790.41             # y 方向焦距（像素）
c_x = 320.36             # 光心 x（像素）
c_y = 247.18             # 光心 y（像素），不是 240，偏下 7px 属正常

# ---------- B. 标签尺寸（必须卡尺量，不能用标称值）----------
SIZE = 0.024             # 半码长(米) = 黑框外边长 ÷ 2。
                         #   64mm 码填 0.032；70mm 码填 0.035
                         #   填错 1%，距离就错 1%，θ 也跟着错

# ---------- C. 批采集节奏 ----------
N_PER_POINT = 8          # 每个点采几行。
                         #   4~6 = 快，但平均效果差
                         #   8   = 推荐
                         #   12  = 更稳，但一次要停更久
MOVE_DZ     = 0.020      # 判定"你移动了"的距离阈值（米）。
                         #   采完一批后，tz 偏离上一批 >2cm 才算移动
                         #   你每次只移动 1.5cm → 改成 0.012
                         #   手抖误触发新点 → 加大到 0.03

# ---------- D. 停稳判定（判断"手停住了没"）----------
                        # 原理：看最近 NDET 次「成功检出」的数据波动
NDET        = 8          # 看最近几次检出。
                         #   5 = 判定快，但容易被噪声骗
                         #   8 = 推荐
                         #   12 = 更严，但要求停更久
STALE_MS    = 2000       # 这 NDET 次检出必须落在多少毫秒内。
                         #   防止"检出很稀、跨了两个位置"被误判成停稳
                         #   检出率低 → 加大到 3000
TH_TX       = 0.004      # 这几次检出里 tx 的峰峰值 < 4mm 才算没动
TH_TY       = 0.006      # ty 峰峰值 < 6mm。一直不出"停稳" → 放宽到 0.010
TH_TZ       = 0.004      # tz 峰峰值 < 4mm。同上，可放宽到 0.008

# ---------- E. 有效数据门限 ----------
TZ_MIN      = 0.08       # 距离下限（米）。太近看不清/出画面，直接不收
TZ_MAX      = 0.90       # 距离上限（米）
MIN_TAG_PX  = 110        # 标签像素宽下限。
                         #   小于这个值 PnP 会进双解翻转区，位姿不可信
                         #   640x480 下 48mm 码约等于 0.345m
                         #   换 320 分辨率要跟着减半成 55

# ---------- F. 拟合与出结果的条件 ----------
MIN_POINTS  = 4          # 至少收几个点才允许出最终结果。
                         #   3 个点拟合直线残差必然为 0，看不出问题
                         #   4 个点起残差才有意义
MIN_SPAN    = 0.15       # 首尾点距离跨度至少多少米（影响斜率精度）
                         #   0.10 = 勉强；0.15 = 推荐；0.20 = 很好
GOOD_RMS    = 0.003      # 残差上限（米）。超了就不出最终结果
                         #   0.001 = 数据极干净
                         #   0.003 = 可用
                         #   0.010 = 推的时候板歪了/高度变了

# ---------- G. 其它 ----------
LOST_RESET_MS = 3000     # 标签连续丢失多久（毫秒）就中断当前批
IMU_SIGN      = 1.0      # IMU pitch 符号。
                         #   验收（车倾斜 3° 看 d1）不过就改 -1.0
                         #   ★ 改这个必须回脚本 1 重新标定

# ---------- H. 串口帧格式（与电控 H7 的 uart_api 严格对齐）----------
#  一帧 8 字节：
#     [0]  'D'  = 0x44
#     [1]  'X'  = 0x58
#     [2]  LEN  = payload 长度 = 4
#     [3..6]    float32 小端（pitch，单位：度）
#     [7]  CRC8 = 覆盖前 7 字节（含帧头 D X LEN）
#
#  CRC8 参数：poly = 0x07，init = 0x00，无反转、无末尾异或
#             —— 和电控 vis_crc8() 逐位一致，这个不能改
HDR0           = 0x44     # 'D'
HDR1           = 0x58     # 'X'
PAYLOAD_LEN    = 4        # 只装一个 float
FRAME_MAX      = 20       # 和电控 VIS_FRAME_MAX 一致，用于防越界
FRAME_LEN      = 3 + PAYLOAD_LEN + 1      # = 8 字节

PITCH_UNIT_DEG = True     # ★ 电控发的是"度"（imu->Angles.pitch），
                          #   这里转成弧度再交给拟合。
                          #   如果以后电控改成直接发弧度，把它设成 False


# ==================================================================
#  串口接收
# ==================================================================
_rx_buf = bytearray()     # 攒半截帧用的缓冲区


def _crc8(buf, n):
    """
    CRC-8/ATM：poly = 0x07，init = 0x00
    必须和电控的 vis_crc8() 完全一致，否则一帧都校验不过。
    """
    crc = 0
    for i in range(n):
        crc ^= buf[i]                    # 先异或进当前字节
        for _ in range(8):               # 再逐位处理
            if crc & 0x80:               # 最高位是 1
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:                        # 最高位是 0
                crc = (crc << 1) & 0xFF
    return crc


def recv_value():
    """
    电控 → K230：从字节流里拼出一帧，返回 pitch【弧度】。
    一帧完整的都没有 → 返回 None。

    帧格式：['D']['X'][LEN=4][float 4B][CRC8]  共 8 字节

    为什么需要它：串口只给字节顺序，不告诉你哪几个字节是一帧。
    所以要靠帧头定位、靠 LEN 定长、靠 CRC8 确认。
    """
    global _rx_buf

    # ---- 1. 把硬件里积压的字节搬进缓冲区（不阻塞）----
    try:
        n = uart.any()               # 现在有几个字节可读
    except Exception:
        n = 0
    if n:
        try:
            d = uart.read(n)         # 只读这些，不会卡住
        except Exception:
            d = None
        if d:
            _rx_buf.extend(d)
            if len(_rx_buf) > 256:   # 防垃圾堆积爆内存
                del _rx_buf[0:len(_rx_buf) - 256]

    val = None

    # ---- 2. 反复找帧、解帧 ----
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

        # 2.3 至少要 3 字节，才能读到 LEN 那个字节
        if len(_rx_buf) - i < 3:
            if i:
                del _rx_buf[0:i]     # 帧头之前的垃圾先删掉
            break

        plen  = _rx_buf[i + 2]       # payload 长度
        total = 3 + plen + 1         # 帧头2 + LEN1 + payload + CRC1

        # 2.4 长度非法 → 这个 'DX' 是数据里巧合出现的，丢 1 字节重找
        if total > FRAME_MAX:
            del _rx_buf[0:i + 1]
            continue

        # 2.5 整帧还没收齐 → 等下次调用接着拼
        if len(_rx_buf) - i < total:
            if i:
                del _rx_buf[0:i]
            break

        # 2.6 校验：CRC 覆盖前 total-1 字节（含帧头）
        crc_calc = _crc8(_rx_buf[i:i + total - 1], total - 1)
        crc_recv = _rx_buf[i + total - 1]

        if crc_calc == crc_recv:
            # ✅ 校验通过 = 真帧
            if plen == PAYLOAD_LEN:
                # 取 payload 的 4 字节，解成 float
                raw = struct.unpack('<f', bytes(_rx_buf[i + 3:i + 7]))[0]

                # ★ 度 → 弧度（电控发的是度）
                if PITCH_UNIT_DEG:
                    raw = raw * 0.017453292519943295

                # 弧度范围检查：pitch 不会超过 ±1.6 rad（≈±91°）
                if -1.6 < raw < 1.6:
                    val = raw

            del _rx_buf[0:i + total]
            continue                 # 继续清缓冲，要最新的那个
        else:
            # ❌ 假帧头：只丢 1 字节，避免把藏在后面的真帧头一起删了
            del _rx_buf[0:i + 1]

    return val


# ==================================================================
#  最小二乘拟合
# ==================================================================
def fit(pts):
    """
    对 (tz, ty) 拟合直线  ty = a·tz + b
    pts: [[tz, ty], ...]
    返回 (a, b, 残差rms)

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
    if abs(den) < 1e-12:             # 所有点挤在一起，斜率无意义
        return 0.0, 0.0, 0.0

    a = (n * sxy - sx * sy) / den
    b = (sy - a * sx) / n

    e = 0.0
    for p in pts:
        d = p[1] - (a * p[0] + b)
        e += d * d
    return a, b, math.sqrt(e / n)


def span_of(pts):
    """首尾点的距离跨度（米），用来判断数据铺得够不够开"""
    return max(p[0] for p in pts) - min(p[0] for p in pts)


def progress(pts):
    """每收一个点打一行进度，让你知道现在拟合得怎么样"""
    if len(pts) < 2:
        return
    a, b, rms = fit(pts)
    print("# 进度 %d 点  跨度 %.3f m  残差 %.1f mm  θ_cam=%+.2f°"
          % (len(pts), span_of(pts), rms * 1000,
             math.degrees(math.atan(-a))))


def final_block(pts, imu_n, imu_sum, imu_lo, imu_hi):
    """打最终结果，包括可以直接抄进脚本 2 的两个常数"""
    a, b, rms = fit(pts)
    th_cam = math.atan(-a)
    sp = span_of(pts)

    # P0 = 本次标定期间 IMU 的均值（已经是弧度）
    P0 = (imu_sum / imu_n) if imu_n else None
    jit = (imu_hi - imu_lo) if imu_n else 0.0      # 抖动 = 最大值 − 最小值

    th_mount = (th_cam - IMU_SIGN * P0) if P0 is not None else None

    print("")
    print("  ================ 标定结果 ================")
    print("   点数 %d   跨度 %.3f m   残差 %.2f mm"
          % (len(pts), sp, rms * 1000))
    print("   a = %+.5f   b = %+.5f" % (a, b))
    print("   θ_cam = %+.3f deg" % math.degrees(th_cam))

    if P0 is not None:
        print("   P0    = %+.3f deg  (抖动 %.3f deg, IMU %d 帧)"
              % (math.degrees(P0), math.degrees(jit), imu_n))
        print("   θ_mount = %+.3f deg = %+.5f rad"
              % (math.degrees(th_mount), th_mount))
        print("   ---- 抄进脚本 2 ----")
        print("   IMU_SIGN    = %.1f" % IMU_SIGN)
        print("   THETA_MOUNT = %+.5f" % th_mount)
    else:
        print("   ⚠ 没收到 IMU，只能给 θ_cam（不能当 THETA_MOUNT 用）")

    if jit > 0.01:
        print("   ⚠ IMU 抖动 %.2f° > 0.5°：云台动过，P0 不可信，重来"
              % math.degrees(jit))
    if rms > GOOD_RMS:
        print("   ⚠ 残差偏大：推标签时高度变了 / 板歪了 / 云台动了")
    print("  ==========================================")


# ==================================================================
#  全局状态（放在 try 外面，这样任何异常都能打印现有结果）
# ==================================================================
pts      = []            # 已完成的点 [[tz, ty], ...]

imu_n    = 0             # 收到过多少帧 IMU
imu_sum  = 0.0           # IMU 累加（用于算 P0 平均值）
imu_lo   = 9.0           # IMU 最小值（用于算抖动）
imu_hi   = -9.0          # IMU 最大值

# ---- 批采集状态机：idle → collect → wait_move → … ----
state    = 'idle'        # idle=空闲等停稳 / collect=正在采 / wait_move=等移动
cnt      = 0             # 当前批已经采了几行
acc_tz   = 0.0           # 当前批 tz 累加（用于算均值）
acc_ty   = 0.0           # 当前批 ty 累加
batch_tz0 = 0.0          # 当前批开始时的 tz（用来判断有没有中途移动）
last_tz  = None          # 上一批完成时的 tz 均值（用来判断移动）
point_id = 0             # 点编号
done     = False         # 最终结果是否已经打印过


# ==================================================================
#  主程序
# ==================================================================
sensor = None
try:
    # ---------------- 相机初始化 ----------------
    sensor = Sensor(width=DETECT_WIDTH, height=DETECT_HEIGHT)
    sensor.reset()
    sensor.set_framesize(width=DETECT_WIDTH, height=DETECT_HEIGHT)
    sensor.set_pixformat(Sensor.GRAYSCALE)    # AprilTag 只需要灰度
    Display.init(Display.VIRT, width=DETECT_WIDTH, height=DETECT_HEIGHT,
                 fps=60, to_ide=True)
    sensor.run()

    fps = time.clock()

    n        = 0         # 帧计数
    p0       = 0.0       # 最近一次收到的 IMU pitch（弧度）
    win      = []        # 最近 NDET 次检出：(tx, ty, tz, 时间戳)
    loss_ms  = 0         # 最近一次看到标签的时刻
    small_n  = 0         # 标签太小的计数（用于限流报警）

    print("point,tz,ty,tx,w,p0")
    print("# 就绪：推到位置停住，会自动采集 %d 行然后停" % N_PER_POINT)

    while True:
        fps.tick()
        os.exitpoint()
        img = sensor.snapshot()
        n += 1
        now = time.ticks_ms()

        # ----------------------------------------------------
        # 1. 收 IMU，顺便统计均值/抖动
        # ----------------------------------------------------
        v = recv_value()
        if v is not None:
            p0 = v
            imu_n += 1
            imu_sum += v
            if v < imu_lo: imu_lo = v
            if v > imu_hi: imu_hi = v

        # ---- 诊断（不需要可整段删掉）----
        # 每 200 帧报一次 IMU 收帧情况，用来确认新协议通没通
        if n % 200 == 0:
            print("# IMU 帧=%d  p0=%.5f rad (%.2f°)"
                  % (imu_n, p0, math.degrees(p0)))

        # ----------------------------------------------------
        # 2. 找画面里面积最大的标签
        # ----------------------------------------------------
        best = None
        best_a = 0
        for t in img.find_apriltags(fx=f_x, fy=f_y, cx=c_x, cy=c_y):
            r = t.rect()
            a = r[2] * r[3]                    # 外接矩形面积
            if a > best_a:
                best_a, best = a, t

        if best is None:
            # ---- 没检出：不清窗口，只处理"长时间丢失" ----
            if loss_ms and time.ticks_diff(now, loss_ms) > LOST_RESET_MS:
                if state == 'collect':
                    print("# 点 #%d 中断（标签丢失）" % point_id)
                state = 'idle'
                win = []
                loss_ms = 0
        else:
            loss_ms = now
            r = best.rect()

            # PnP 输出，乘 SIZE 转成米
            tx = best.x_translation() * SIZE   # 左右
            ty = best.y_translation() * SIZE   # 上下（相机系）
            tz = best.z_translation() * SIZE   # 沿光轴（这套固件恒为负）
            w  = r[2]                          # 标签像素宽

            # 三维距离，用于门限（恒正，和姿态无关）
            dist = math.sqrt(tx * tx + ty * ty + tz * tz)

            img.draw_rectangle([r[0], r[1], r[2], r[3]], color=255)

            if w < MIN_TAG_PX:
                # ---- 太小：不采，定期报警 ----
                small_n += 1
                if small_n % 50 == 0:
                    print("# 太小 w=%d < %d，不采（靠近些或换大码）"
                          % (w, MIN_TAG_PX))
            else:
                # --------------------------------------------
                # 3. 停稳判定：看最近 NDET 次「检出」的波动
                # --------------------------------------------
                win.append((tx, ty, tz, now))
                if len(win) > NDET:
                    win.pop(0)

                ok = False
                if len(win) == NDET:
                    dt = time.ticks_diff(win[-1][3], win[0][3])
                    if dt <= STALE_MS:                 # 不能隔太久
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

                    # 4.1 在"等移动"状态：判断你有没有挪位置
                    if state == 'wait_move':
                        if last_tz is not None and abs(tz - last_tz) > MOVE_DZ:
                            state = 'idle'
                            print("# 检测到移动，等你停稳")

                    # 4.2 空闲 → 开始新的一批
                    if state == 'idle':
                        state = 'collect'
                        cnt = 0
                        acc_tz = 0.0
                        acc_ty = 0.0
                        batch_tz0 = tz
                        point_id += 1
                        print("# ======== 点 #%d 开始 ========" % point_id)

                    # 4.3 采集中：每帧打一行，采满就收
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

                            # ---- 这一批的均值并入拟合 ----
                            pts.append([m_tz, m_ty, 1])
                            progress(pts)

                            # ---- 条件够了就出最终结果 ----
                            if (not done and len(pts) >= MIN_POINTS
                                    and span_of(pts) >= MIN_SPAN):
                                a, b, rms = fit(pts)
                                if rms <= GOOD_RMS:
                                    final_block(pts, imu_n, imu_sum,
                                                imu_lo, imu_hi)
                                    done = True
                else:
                    # 4.4 没停稳：只是暂停；真移动了就中断当前批
                    if state == 'collect' and abs(tz - batch_tz0) > MOVE_DZ:
                        print("# 点 #%d 中断（移动了）" % point_id)
                        state = 'idle'

        Display.show_image(img)
        if n % 100 == 0:              # 每 100 帧回收一次内存
            gc.collect()

# ---------------- 退出时也要打印 ----------------
except KeyboardInterrupt:
    print("user stop")
    if len(pts) >= 2:                 # 至少 2 个点才能拟合
        final_block(pts, imu_n, imu_sum, imu_lo, imu_hi)

except BaseException as e:
    # IDE 点“停止”抛的是 'IDE interrupt'，会走到这里
    print("Exception '%s'" % e)
    if len(pts) >= 2:
        final_block(pts, imu_n, imu_sum, imu_lo, imu_hi)

finally:
    if isinstance(sensor, Sensor):
        sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)