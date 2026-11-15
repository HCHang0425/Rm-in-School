import sensor, image, time, math,lcd,gc
import ustruct as struct
from machine import UART
from fpioa_manager import fm

lcd.init()              # 显示屏初始化
lcd.clear(lcd.GREEN)    # 绿色清屏

# ==================参数================
TAG_SIZE_MM = 80.0          #TAG边长mm
IMG_W,IMG_H = 160,120       #分辨率
FX = 147                 #镜头规格（定）
FY = 147
CX = IMG_W * 0.5            #中心点
CY = IMG_H * 0.5
K_MM = TAG_SIZE_MM * 0.5    # tz标定系数

TAG_ID    = 0           # 比赛标签ID
TARGET_MM = 150.0       # 到位阈值(装车后标定)
EXPO_US   = 20000       # 曝光微秒
# =====================================

dbuf = []               # 低通滤波
dist_f = 0.0
yaw_f = 0.0
pitch_f = 0.0
ready = False           # 首帧接收
seen = False            # 曾经是否识别
arrived = False         # 到位锁车
miss = 0
total = 0
#success = 0
#start = time.ticks_ms()    # 记录开始时间


sensor.reset()             # 初始化摄像头
sensor.set_pixformat(sensor.GRAYSCALE)      # 像素格式
sensor.set_framesize(sensor.QQVGA) # 分辨率QQVGA 160*120
sensor.skip_frames(time = 2000)    #跳过前2s画面
sensor.set_auto_gain(False)  # 关自动增益
sensor.set_auto_whitebal(False)  # 自动白平衡
sensor.set_auto_exposure(False,exposure_us = EXPO_US)
clock = time.clock()


# ==========串口初始化 + 发帧函数================
fm.register(6,fm.fpioa.UART1_TX,force=True)
fm.register(7,fm.fpioa.UART1_RX,force=True)
uart = UART(UART.UART1,115200)
# ============================================


def send(status,yaw100,pitch100,dist):
    buf = struct.pack(">BBBBhhh",0xAA,0x55,status,TAG_ID,yaw100,pitch100,dist)
    uart.write(buf + bytes([sum(buf) & 0xFF]))


while (True):
#while time.ticks_diff(time.ticks_ms(),start) < 10000: # 从start开始进行10s的循环
    clock.tick()
    img = sensor.snapshot()     # 调用摄像头
    total += 1

    try:
        tags = img.find_apriltags(fx=FX,fy=FY,cx=CX,cy=CY)     # TAG识别
    except Exception:
        tags = []

    best = None
    for t in tags:
        if t.id()!=TAG_ID:              # 精准寻找到最近最大的ID:0 TAG
            continue
        if best is None or t.rect()[2] > best.rect()[2]:
            best = t

    if best:
        miss = 0
        seen = True
        #success += 1

        img.draw_rectangle(best.rect(),color = 255)         # 画框
        img.draw_cross(best.cx(),best.cy(),color = 255)     # 画十字

        err_x = best.cx() -CX       # 像素横差
        err_y = -(best.cy() - CY)   # 像素纵差
        tz    = best.z_translation()    # tz位姿

        s_px = best.rect()[2]
        if s_px < 4:        # 防除零，d_px错误
            s_px = 4

        d_px = FX * TAG_SIZE_MM / s_px      # px测距
        d_tz = abs(tz) * K_MM               # 位姿测距

        yaw   = math.degrees(math.atan2(err_x,FX))
        pitch = math.degrees(math.atan2(err_y,FY))


        if not ready:
            yaw_f,pitch_f,dist_f = yaw,pitch,d_tz      # 首帧对齐
            ready = True

        dbuf.append(d_tz)
        if len(dbuf) > 5:       # 低通滤波近5帧
           dbuf.pop(0)
        d_med = sorted(dbuf)[len(dbuf) // 2]
        dist_f = 0.5 * d_med + 0.5 * dist_f     # 修正位姿测距

        yaw_f = 0.4 * yaw + 0.6 * yaw_f         # 修正yaw
        pitch_f = 0.4 * pitch + 0.6 * pitch_f   # 修正pitch


        if dist_f <= TARGET_MM:
            arrived = True
        status = 2 if arrived else 1

        if total % 5 == 0:          # 每5帧输出一次
           print("px:%.0f tz:%.0f y:%.1f p:%.1f st:%d" % (d_px,dist_f,yaw_f,pitch_f,status))

    else:
        miss += 1
        status = 3 if seen else 0
        if miss >= 5:           # 丢失清值
            ready = False
            dbuf = []

    send(status,int(yaw_f * 100),int(pitch_f * 100),int(dist_f))

    if total % 300 == 0:
        gc.collect()

    lcd.display(img)       # lcd显示图像
    lcd.draw_string(4,4,"fps:%.1f" % clock.fps(), lcd.RED, lcd.BLACK)     # lcd帧率显示
    lcd.draw_string(4,18,"d:%.0f" % dist_f,lcd.WHITE,lcd.BLACK)     # lcd距离显示
    # ============status状态显示=========================
    if status == 0:
        lcd.draw_string(4,32,"SEARCH",lcd.YELLOW,lcd.BLACK)
    elif status == 1:
        lcd.draw_string(4,32,"TRACK",lcd.BLUE,lcd.BLACK)
    elif status == 2:
        lcd.draw_string(4,32,"ARRIVE",lcd.GREEN,lcd.BLACK)
    else:
        lcd.draw_string(4,32,"LOST",lcd.RED,lcd.BLACK)
    # ==================================================


#print("总帧数:",total)
#print("成功帧数:",success)
#print("识别率:",success / total *100,"%")
