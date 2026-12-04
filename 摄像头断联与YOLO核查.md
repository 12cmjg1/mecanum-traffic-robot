# 摄像头断联与 YOLO 核查

V5.12 添加运行诊断。屏幕显示每帧耗时 ms、空闲内存 F（KB），每 3 秒向 IDE 控制台输出一次 CAM HEALTH。脚本异常输出 CAM ERROR、完整异常堆栈，并尝试在 LCD 显示错误阶段。E1 为命令接收，E2 摄像头取图，E3 底部黑线，E4 标识识别，E5 物体框选，E6 全屏候选，E7 边界拟合，E8 画框，E9 LCD 输出。连续三次异常停止重试并保留报错。此版用于取得实机证据，未确认原有断联故障已经解决。若底层固件卡死或板子掉电，Python 异常处理也无法捕获。

2026-11-30 已检查当前 final_vision.py。初始化有 sensor.reset，运行循环没有定时 reset、串口 deinit、sensor.run(0)、退出或关机。800 ms 的计时只将调试界面切为正式界面，不关闭 CanMV 连接。每次串口最多读取 24 字节，收发帧尺寸固定。V5.4 添加每 16 帧内存回收和每帧 1 ms 让出运行时间。

此检查不能确认实机断联原因。若电脑 COM 端口消失，先查 USB 数据线、连接器和供电。COM 还在且控制台有异常，记录异常及所在行。只有电脑预览停止而板上 LCD 仍刷新时，检查 IDE 预览串口负载。板上 LCD 同时停止时，检查脚本异常、耗时或内存。官方说明 IDE 图像预览通过串口传输，会降低帧率，可关闭预览对照观察。

当前黄色疑似物体框仅靠颜色和几何筛选。标识仍用五类样本网格，黑线用扫描拟合。本次未训练模型。

老师本地 6-AI模型/KPU/yolo_hand_detect/yolo_hand_detect.py 通过 maix.KPU.load_kmodel、init_yolo2、regionlayer_yolo2 部署 YOLOv2。它说明 K210 可以部署兼容的检测模型。自定义五类标识需要采集标注、使用 K210 支持的轻量网络训练、转换量化为当前固件兼容的 kmodel，再验证输入尺寸、anchors、输出层和类别顺序。普通 YOLO 工程的权重需要经过兼容转换才能使用。老师提供的是现成模型部署示例，未找到完整自定义训练转换工程。

官方资料

- https://wiki.sipeed.com/soft/maixpy/en/dnn/index.html
- https://wiki.sipeed.com/soft/maixpy/en/course/ai/basic/maixpy_hardware_ai_basic.html
- https://wiki.sipeed.com/soft/maixpy/en/others/maixpy_faq.html
