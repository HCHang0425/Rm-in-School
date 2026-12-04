# ============================================================
# 【比赛版】main_match.py    <<< 比赛前改名为 main.py >>>
# ------------------------------------------------------------
# 已按比赛要求固化：
#   BENCH_TEST = False   不会 20 秒后退出
#   SHOW_LCD   = False   省 10~15% 帧率
#   TAG_SIZE   = 100.0   比赛标签规格
# ------------------------------------------------------------
# ⚠ 唯一还需要填的是 TARGET_MM（装车实测，不是 725/750）
# ⚠ 改完必须跑满 30 秒，确认串口数据一直在
# ============================================================

import sensor, image, time, math, lcd, gc
import ustruct as struct
from machine import UART
from fpioa_manager import fm

lcd.init()
lcd.clear(lcd.GREEN)

SHOW_LCD   = False      # 比赛版：关屏省帧率
TEST_MODE  = False      # 假数据模式（给主控空跑）
BENCH_TEST = False      # 比赛版：False = 死循环跑到断电

# ---------------- 相机与标签 ----------------
TAG_SIZE_MM = 100.0     # 比赛标签黑框外边长 100mm（规则 3.2.3）
IMG_W, IMG_H = 160, 120
FX = 147.0
FY = 147.0
CX = IMG_W * 0.5
CY = IMG_H * 0.5
K_MM = TAG_SIZE_MM * 0.5
TAG_ID  = 0
EXPO_US = 20000

# ---------------- 停车目标 ----------------
TARGET_MM = 750.0       # ★装车实测后改这里：车停在 P0 上读屏幕 d:

# ---------------- 规划参数（履带底盘）----------------
# 履带靠摩擦滑移转向：阻力大、实际角速度比指令低 15~30%，
# 且原地转向滑移最严重。所以速度/角速度/增益整体比轮式保守，
# 并且不再"原地转"，改为给最小前进速度画弧线。
ARRIVE_MM = 20.0        # 到位半径
ARRIVE_HY = 25.0        # 到位滞回（超过 ARRIVE+HY 才重新出发）
V_MAX,  V_BACK = 180.0, 80.0    # 前进 / 后退限速 mm/s（履带别开快，过接缝会跳）
K_V,    K_D    = 0.6,   0.35    # 位置增益 / 速度阻尼
W_MAX,  K_W    = 40.0,  1.2     # 角速度上限 °/s / 角度增益（响应滞后，增益要低）
K_DW           = 0.6            # 角速度阻尼（压住履带"咯噔"式抖动）
A_STOP         = 70.0           # 目标偏到这个角度以外 → 用弧线大转弯
V_CREEP        = 60.0           # 弧线转弯时的最小前进速度
BACK_LIMIT     = -120.0         # 越过这么多才倒车（小幅过冲就原地忍了，别反复进退）
GUARD_MM       = 450.0          # 硬保护：小于此值强制后退
V_STILL, W_STILL = 15.0, 3.0    # 静止判定阈值（履带停下就停死，可以更严）

# ---------------- 滤波器 ----------------
MED_N  = 5              # 距离中值窗口
A_DIST = 0.5            # 距离平滑
A_YAW  = 0.4            # 角度平滑
VH_N   = 8              # 速度估计窗口

# ---------------- 状态 ----------------
dbuf = []
vh = []
dist_f = 0.0
yaw_f = 0.0
pitch_f = 0.0
v_meas = 0.0
yaw_rate = 0.0
yaw_prev = 0.0
t_prev = 0
ready = False
seen = False
arrived = False
miss = 0
total = 0
success = 0
still_t0 = None
still_ms = 0
dmin, dmax, dsum, dcount = 99999.0, 0.0, 0.0, 0

sensor.reset(dual_buff=True, freq=32000000)
sensor.set_pixformat(sensor.GRAYSCALE)
sensor.set_framesize(sensor.QQVGA)
sensor.skip_frames(time = 2000)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)
sensor.set_auto_exposure(False, exposure_us = EXPO_US)
start = time.ticks_ms()
clock = time.clock()

fm.register(6, fm.fpioa.UART1_TX, force=True)
fm.register(7, fm.fpioa.UART1_RX, force=True)
uart = UART(UART.UART1, 115200)

# ================================================================
# 串口帧（发往主控）：固定 14 字节，大端，115200 8N1
# ----------------------------------------------------------------
# 偏移 字节 字段     类型    单位     说明
#  0    1   0xAA     -       -        帧头 1
#  1    1   0x55     -       -        帧头 2
#  2    1   status   uint8   -        0=无目标 1=规划中 2=到位 3=丢失
#  3    2   v        int16   mm/s     + 前进 / - 倒退      ← 主控用
#  5    2   w        int16   0.1°/s   + 右转 / - 左转      ← 主控用
#  7    2   vm       int16   mm/s     径向速度，- 表示在靠近（诊断用）
#  9    2   yaw      int16   0.01°    目标相对车头夹角（调试/日志用）
# 11    2   dist     int16   mm       相机到墙距离（调试/日志用）
# 13    1   sum      uint8   -        前 13 字节之和 & 0xFF
# ----------------------------------------------------------------
# 主控真正执行只需要 status + v + w；
# yaw / dist / vm 供显示、日志和故障排查，可以不解析但不能改长度。
# ================================================================
def clamp16(val):
    iv = int(val)
    if iv > 32767:
        return 32767
    if iv < -32768:
        return -32768
    return iv


def send(status, v, w, vm, yaw, dist):
    head = struct.pack(">BB", 0xAA, 0x55)                   # 2 字节帧头
    # body 共 7 字节：status(1) + v(2) + w(2) + vm(2)
    # clamp16 转为整数并防异常帧跳变导致 int16 溢出崩溃
    # w 乘 10 是为了保留 1 位小数（0.1°/s 分辨率）
    body = struct.pack(">Bhhh", status, clamp16(v), clamp16(w * 10), clamp16(vm))
    # yaw 乘 100 保留 2 位小数；dist 本身就是整数 mm
    tail = struct.pack(">hh", clamp16(yaw * 100), clamp16(dist))
    buf = head + body + tail                                # 2 + 7 + 4 = 13 字节
    uart.write(buf + bytes([sum(buf) & 0xFF]))              # 追加校验 = 14 字节


def est_speed(t, d):
    """用最近 VH_N 帧做最小二乘拟合，返回 d(dist)/dt（mm/s），负值=在靠近。

    为什么不直接 (d2-d1)/dt：
        距离噪声约 ±15mm，8fps 下相邻两帧差分 ≈ 21mm / 0.125s = ±168mm/s，
        真实的接近速度（几十~几百 mm/s）会被噪声完全淹没。
        改用 8 点线性拟合，噪声可压到 ±20mm/s 左右。
    代价：滞后约半窗（0.5 秒），所以只用于阻尼和静止判定，不用于快速反应。
    """
    vh.append((t, d))
    if len(vh) > VH_N:
        vh.pop(0)                                   # 保持窗口长度，丢掉最旧的
    n = len(vh)
    if n < 4:
        return 0.0                                  # 点太少，不给结果
    if time.ticks_diff(vh[-1][0], vh[0][0]) < 200:
        return 0.0                                  # 时间跨度不足 200ms，斜率不可信
    t0 = vh[0][0]                                   # 以首点时间为原点，避免大数相减丢精度
    sx = sy = sxx = sxy = 0.0
    for (ti, di) in vh:
        x = time.ticks_diff(ti, t0)                 # 相对时间（ms）
        sx += x
        sy += di
        sxx += x * x
        sxy += x * di
    den = n * sxx - sx * sx
    if den == 0:
        return 0.0
    # 最小二乘斜率：k = (n·Σxy − Σx·Σy) / (n·Σx² − (Σx)²)，单位 mm/ms
    # 乘 1000 换算成 mm/s
    return (n * sxy - sx * sy) / den * 1000.0


while (not BENCH_TEST) or time.ticks_diff(time.ticks_ms(), start) < 20000:
    t = time.ticks_ms()
    clock.tick()
    img = sensor.snapshot()
    total += 1

    try:
        tags = img.find_apriltags(fx=FX, fy=FY, cx=CX, cy=CY)
    except Exception:
        tags = []

    best = None
    for tg in tags:
        if tg.id() != TAG_ID:
            continue
        if best is None or tg.rect()[2] > best.rect()[2]:
            best = tg

    if best:
        miss = 0
        seen = True
        success += 1

        img.draw_rectangle(best.rect(), color = 255)
        img.draw_cross(best.cx(), best.cy(), color = 255)

        err_x = best.cx() - CX
        err_y = -(best.cy() - CY)
        tz    = best.z_translation()

        s_px = best.rect()[2]
        if s_px < 4:
            s_px = 4

        d_px = FX * TAG_SIZE_MM / s_px
        d_tz = abs(tz) * K_MM

        yaw   = math.degrees(math.atan2(err_x, FX))
        pitch = math.degrees(math.atan2(err_y, FY))

        if not ready:
            yaw_f, pitch_f, dist_f = yaw, pitch, d_tz
            yaw_prev = yaw_f
            t_prev = t
            ready = True

        # ---- 距离：中值 + 平滑 ----
        dbuf.append(d_tz)
        if len(dbuf) > MED_N:
            dbuf.pop(0)
        d_med  = sorted(dbuf)[len(dbuf) // 2]
        dist_f = A_DIST * d_med + (1.0 - A_DIST) * dist_f

        # ---- 角度：低通 ----
        yaw_f   = A_YAW * yaw + (1.0 - A_YAW) * yaw_f
        pitch_f = A_YAW * pitch + (1.0 - A_YAW) * pitch_f

        # ---- 速度估计 ----
        # v_meas：相机到墙的距离变化率，单位 mm/s。
        #   变化为负 = 距离在变小 = 车在靠近。三个用途：
        #   ① 控制律里的阻尼项 K_D（防过冲）
        #   ② 接近目标时判断"该提前减速"
        #   ③ 静止判定（规则要求连续 2 秒不动）
        v_meas = est_speed(t, dist_f)
        # yaw_rate：标签方位角的变化率，单位 °/s。
        #   用于抑制"接近目标时反复摆头"——只靠角度比例控制会来回振荡。
        dt = time.ticks_diff(t, t_prev)
        if dt > 0:
            raw_w = (yaw_f - yaw_prev) / dt * 1000.0   # °/ms → °/s
            yaw_rate = 0.3 * raw_w + 0.7 * yaw_rate    # 两帧差分噪声大，再做一阶低通
        yaw_prev = yaw_f
        t_prev = t

        # ---- 统计 ----
        dmin = min(dmin, dist_f)
        dmax = max(dmax, dist_f)
        dsum += dist_f
        dcount += 1

        # ---- 位姿 -> 目标点（车体坐标系）----
        # 目标点 = 标签中心正前方 TARGET_MM 处，即停车时相机应该在的位置。
        # 这里只做"极坐标描述"：rho 是到目标点的距离，alpha 是方位角。
        #
        # 注意用 tan 而不是 sin：
        #   相机给的 dist 是"沿光轴的 z 分量"，而横向偏移与 z 的关系是
        #   X = Z · tan(偏角) —— 这是小孔成像的精确关系；用 sin 会有约 2% 误差。
        X = dist_f * math.tan(math.radians(yaw_f))   # 标签横向偏移，右正
        err_fwd = dist_f - TARGET_MM                 # >0 还要前进，<0 已经越过
        err_lat = X                                  # >0 标签/目标在右侧
        rho   = math.sqrt(err_fwd * err_fwd + err_lat * err_lat)   # 平面距离
        alpha = math.degrees(math.atan2(err_lat, err_fwd))         # 方位角，右正
        v_app = -v_meas                              # 接近速度，正数=在靠近

        # ---- 到位滞回（防止临界点抖动）----
        if rho <= ARRIVE_MM:
            arrived = True
        elif rho > ARRIVE_MM + ARRIVE_HY:
            arrived = False

        # ---- 规划：rho / alpha -> v / w ----
        if arrived:
            # 已在到位半径内：完全停车，等主控确认
            v_cmd, w_cmd, status = 0.0, 0.0, 2
        elif err_fwd < BACK_LIMIT:
            # 冲过头太多：直线后退。
            # 倒车时刻意 w=0 —— 倒车转向的方向语义和前进相反，容易写反；
            # 履带倒车滑移也更大，不如直退再重新对准。
            v_cmd = -min(V_BACK, K_V * rho)
            w_cmd = 0.0
            status = 1
        else:
            # 正常接近
            alc = max(-80.0, min(80.0, alpha))   # 限幅：靠近目标时 alpha 容易爆到 ±170°
            # 线速度 = 位置增益 × 平面距离 × cos(方位角) − 阻尼 × 接近速度
            #   cos(alpha)：目标越偏侧面速度越低，避免"斜着冲过去"
            #   −K_D·v_app：当前逼近越快，指令越保守，这就是防过冲的 D 项
            v_cmd = K_V * rho * math.cos(math.radians(alc)) - K_D * v_app
            # 角速度 = 角度增益 × 方位角 + 角速度阻尼
            #   +K_DW·yaw_rate：目标在右侧(alc>0)向右转接近时 yaw 减小(yaw_rate<0)，
            #   加号才能起到阻尼作用，抑制"近目标时来回摆头"
            w_cmd = K_W * alc + K_DW * yaw_rate
            if abs(alpha) > A_STOP:
                # 履带不要原地转：两边反向滑移，阻力最大、定位最不准。
                # 改成给最小前进速度 + 大角速度，走一段弧线绕过去。
                v_cmd = V_CREEP
            status = 1

        # ---- 限幅：保护电机和机械结构 ----
        v_cmd = max(-V_BACK, min(V_MAX, v_cmd))
        w_cmd = max(-W_MAX,  min(W_MAX, w_cmd))

        # ---- 硬保护：离墙太近，优先级高于上面的规划 ----
        # 停在这么近的位置也会掉出外区（0 分），不如主动退回来
        if dist_f < GUARD_MM:
            arrived = False
            status = 1
            v_cmd = -80.0
            w_cmd = 0.0

        # ---- 静止判定：规则要求"连续 2 秒无可见平移或转动"才能确认停车 ----
        # 屏幕显示 still:x.xs，队长看到 2.0 就可以向裁判喊"停车完毕"。
        # 用实测速度判，而不是用"指令为 0"——车可能还在惯性滑行。
        if abs(v_app) < V_STILL and abs(yaw_rate) < W_STILL:
            if still_t0 is None:
                still_t0 = t
            still_ms = time.ticks_diff(t, still_t0)
        else:
            still_t0 = None
            still_ms = 0

        if BENCH_TEST and total % 5 == 0:
            print("d:%.0f y:%.1f rho:%.0f v:%.0f w:%.1f vm:%.0f st:%d"
                  % (dist_f, yaw_f, rho, v_cmd, w_cmd, v_meas, status))

    else:
        # ---- 本帧没有检测到标签 ----
        miss += 1
        v_cmd, w_cmd = 0.0, 0.0        # 没有数据时绝不发动作指令，让主控自己停
        if arrived:
            status = 2                 # 已到位后短暂丢帧仍报 2，防止主控重新启动破坏停车位置
        else:
            status = 3 if seen else 0  # 3=曾看到后丢失（朝最后方向找） 0=从没见过
        still_t0 = None
        still_ms = 0
        if miss >= 5:                  # 连续 5 帧丢失才算真丢，避免偶发单帧失败就重置
            ready = False              # 重新捕获时首帧直接对齐，不从旧值慢慢爬
            dbuf = []                  # 清中值窗口，否则混着旧距离
            vh = []                    # 清速度窗口，跨丢帧算出的斜率是假的
            v_meas = 0.0
            yaw_rate = 0.0
            arrived = False            # 丢了就不再认为"已到位"

    # ---- 假数据模式：给主控空跑用，不接相机也能调串口解析和电机 ----
    if TEST_MODE:
        tt = (time.ticks_ms() // 50) % 100      # 5 秒一个循环
        yaw_f   = 15.0 - tt * 0.3               # +15° → −15° 来回摆
        dist_f  = 1000.0 - tt * 5.0             # 1000 → 505mm 逐渐靠近
        v_cmd   = 120.0 if dist_f > 800.0 else 0.0
        w_cmd   = 8.0 if abs(yaw_f) > 10.0 else 0.0
        v_meas  = -120.0
        status  = 2 if dist_f < 800.0 else 1

    send(status, v_cmd, w_cmd, v_meas, yaw_f, dist_f)

    if total % 300 == 0:
        gc.collect()

    if SHOW_LCD:
        lcd.display(img)
        lcd.draw_string(4, 4,  "fps:%.1f" % clock.fps(), lcd.RED, lcd.BLACK)
        lcd.draw_string(4, 18, "d:%.0f" % dist_f, lcd.WHITE, lcd.BLACK)
        lcd.draw_string(4, 32, "v:%.0f w:%.0f" % (v_cmd, w_cmd), lcd.WHITE, lcd.BLACK)
        lcd.draw_string(4, 46, "vm:%.0f" % v_meas, lcd.WHITE, lcd.BLACK)
        lcd.draw_string(4, 60, "still:%.1fs" % (still_ms / 1000.0), lcd.WHITE, lcd.BLACK)
        if status == 0:
            lcd.draw_string(4, 76, "SEARCH", lcd.YELLOW, lcd.BLACK)
        elif status == 1:
            lcd.draw_string(4, 76, "PLAN", lcd.BLUE, lcd.BLACK)
        elif status == 2:
            lcd.draw_string(4, 76, "ARRIVE", lcd.GREEN, lcd.BLACK)
        else:
            lcd.draw_string(4, 76, "LOST", lcd.RED, lcd.BLACK)
        if BENCH_TEST:
            lcd.draw_string(4, 92, "BENCH", lcd.RED, lcd.BLACK)

if BENCH_TEST:
    print("总帧数:", total)
    print("成功帧数:", success)
    print("识别率:%.1f%%" % (success / total * 100.0))
    if dcount:
        print("距离 均值:%.0f  极差:%.0f" % (dsum / dcount, dmax - dmin))
