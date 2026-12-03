# ESP32-S31 Wi-Fi 网页测试

适用板卡为 ESP32-S31-Function-CoreBoard-1，构建目标为 `esp32s31`，使用 ESP-IDF 6.1.1 和 C++。固件启动后创建一个 2.4 GHz Wi-Fi 热点，并从 Flash 提供 `main/wifi/index.html`。

## 在 VS Code 中烧录

1. 用 USB 数据线连接开发板的 USB Type-C to UART 口。
2. 在 VS Code 打开桌面的 `ESP32-S31-WiFi-Test` 文件夹。
3. 按 `⌘⇧P`，执行 `ESP-IDF: Select Port to Use (COM, tty, usbserial)`，选择插入板卡后出现的串口。
4. 执行 `ESP-IDF: Build, Flash and Start a Monitor on Your Device`。如果提示选择烧录方式，选 UART。

## 验证 Wi-Fi 和网页

1. 串口应显示 `Wi-Fi AP ready: ESP32-S31-Test`。
2. 手机或电脑连接 `ESP32-S31-Test`，密码为 `s31test2026`。若手机提示热点无互联网，选择保持连接。
3. 浏览器打开 [http://192.168.4.1/](http://192.168.4.1/)。示例配置下，底盘开关显示「仅测试通信」。点击前进、后退、左移或右移，页面会显示回执，串口会打印相应的 `MOVE received` 消息。

## 启用三轮底盘

1. 在 `main/main.cpp` 替换 `MOTORS` 和 `WHEEL_RADIUS_M`。每路需要 IN1、IN2、PWM、编码器 A/B、轮轴一圈的 AB 四倍频计数和 PID 参数。使用 `reverseMotor` 和 `reverseEncoder` 分别校正电机和反馈的方向。
2. 确认 TB6612 模块的 STBY 由硬件保持高电平。将 `ENABLE_CHASSIS` 改为 `true` 后构建、烧录。底盘任务通过 `ChassisControl::init(MOTORS, WHEEL_RADIUS_M)` 初始化。
3. 开机默认失能。至少一台设备连接热点后，可以在网页打开「底盘使能」。底盘每 20 ms 更新输出，摇杆或方向键松开时立即发送零指令，PWM 上限为 50%。
4. 关闭网页开关或热点检测到设备断连时，底盘进入待失能，在电机输出清零成功后确认失能。重连后需要重新使能并发送新方向指令。连续 300 ms 收不到方向帧时，底盘自行清零。

网页通过 `/move` WebSocket 发送方向和力度，固件只保留最新一帧。`ChassisControlTask` 每个周期根据 Wi-Fi 连接更新模式，核对指令有效期，再调用 `move()` 解算并输出 PWM。`GET /chassis` 查询状态，`POST /chassis` 接收 `enable` 或 `disable`。

如自动烧录卡在连接阶段，按住开发板的 BOOT 键，按一下 RESET，再松开 BOOT，然后重试。

[乐鑫板卡用户指南](https://docs.espressif.com/projects/esp-dev-kits/zh_CN/latest/esp32s31/esp32-s31-function-coreboard-1/user_guide.html)
