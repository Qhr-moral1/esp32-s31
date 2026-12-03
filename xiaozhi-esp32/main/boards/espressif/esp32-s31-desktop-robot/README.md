# ESP32-S31 桌面机器人

这个板型基于 ESP32-S31-Function-CoreBoard-1，使用小智原有的 Wi-Fi 配网、语音和双眼表情。控制台使用同一 Wi-Fi 的局域网地址。

| 外设 | 接线 |
| --- | --- |
| DS3218 舵机 | PWM GPIO2，5 V 供电，与主板共地 |
| 双眼共用信号 | SPI SCLK GPIO43，MOSI GPIO44，DC GPIO47 |
| 左眼 | BL GPIO42，CS GPIO45，RST GPIO48 |
| 右眼 | BL GPIO38，CS GPIO46，RST GPIO49 |
| 双眼供电 | 3.3 V |
| UVC 摄像头 | 主板 USB-A Host |
| 音频 | 板载麦克风及 SPK 接口 |

[乐鑫开发板接口与供电说明](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s31/esp32-s31-function-coreboard-1/user_guide.html)

## 构建与烧录

在 ESP-IDF 6.1.1 环境中进入小智工程根目录。首次构建先运行板型构建命令，后续可用 `idf.py build`。
融合固件包含视觉模型，16 MB Flash 使用两个 6 MiB OTA 分区。首次从原固件升级时执行完整的 `flash`，让分区表和资源文件一起更新。

```powershell
python scripts/build.py espressif/esp32-s31-desktop-robot --name esp32-s31-desktop-robot --language zh-CN --wake-word nihaoxiaozhi
idf.py -p COMx flash monitor
```

将 `COMx` 换成开发板 USB Type-C to UART 对应的串口。

## 先调试语音、双眼与舵机

1. 小智连入 Wi-Fi 后，电脑或手机连接同一网络。打开串口中 `robot_control: Open http://…:8080/` 所示的地址。
2. 说「你好小智」或按一次板载 BOOT，观察待机、聆听、思考、说话时的双眼显示，并确认扬声器有播报。
3. 保持视觉模式关闭，在「舵机点动」点「回中」，再连续点三次「左转」。网页目标角度应依次显示 −15°、−30°、−45°。此时再点「左转」会停在限位，点一次「右转」会退到 −30°。每次指令后约 0.7 秒释放 PWM，点「停止」也可释放。下一次点动会从上一次的目标继续。摄像头可以拔掉，舵机实际转向取决于安装朝向。
4. 若点动时主板复位，先检查 DS3218 和板上 USB 设备共用的 5 V 电源是否有压降。舵机使用独立 5 V 电源时，电源地与主板地相连。

## 摄像头

插入支持 MJPEG 的 UVC 摄像头后，在网页打开「视觉模式」，查看预览上的人脸框。舵机基于最大人体框的水平中心跟随，逻辑角度限制在中位 ±45°。关闭视觉模式或 Wi-Fi 断开后，固件关闭摄像头流并释放 PWM。

## 底盘源码

`chassis/` 内存放原工程的底盘驱动、底盘任务和 PID 源码。原样保存，其中任务仍引用旧工程的 Wi-Fi 头文件。当前板型的构建仅收集板型目录顶层源码，底盘目录不会进入固件。
