import sensor, image, time, math,lcd

lcd.init()              # 显示屏初始化
lcd.clear(lcd.GREEN)    # 绿色清屏


sensor.reset()             # 初始化摄像头
sensor.set_pixformat(sensor.GRAYSCALE)      # 像素格式
sensor.set_framesize(sensor.QQVGA) # 分辨率QQVGA 160*120
sensor.skip_frames(time = 2000)    #跳过前2s画面
sensor.set_auto_gain(False)  # 自动曝光
sensor.set_auto_whitebal(False)  # 自动白平衡
clock = time.clock()

total = 0
success = 0
start = time.ticks_ms()    # 记录开始时间

while time.ticks_diff(time.ticks_ms(),start) < 15000: # 从start开始进行10s的循环
    clock.tick()
    img = sensor.snapshot()     # 调用摄像头
    total += 1
    tags = img.find_apriltags(families=image.TAG36H11)     # TAG识别

    for tag in tags:
        img.draw_rectangle(tag.rect(), color = 255)         # TAG画框
        img.draw_cross(tag.cx(), tag.cy(), color = 255)     # TAG白十字
        if tag.id() == 0:
            success += 1    # 成功识别
            break
    lcd.display(img)       # lcd显示图像
    lcd.draw_string(4, 4, "fps:%.1f" % clock.fps(), lcd.RED, lcd.BLACK)     # lcd帧率显示
print("总帧数:",total)
print("成功帧数:",success)
print("识别率:",success / total *100,"%")
