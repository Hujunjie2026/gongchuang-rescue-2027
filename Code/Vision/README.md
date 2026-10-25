# Vision — MaixCAM2（MaixPy）

职责：只做感知，不做决策（ADR-0001）。两路相机：主相机（MaixCAM2 自带，装在高处，看全局）、补盲相机（UVC，经 MIXHUB 接入，看车头和爪内）。

## 计划结构

```
Code/Vision/
├─ main.py            # 入口：相机初始化、主循环、串口收发
├─ detect/            # YOLO 目标检测、颜色分割
├─ geometry/          # 相机标定参数、地面投影 IPM（像素 → 车体 mm）
├─ track/             # 对手跟踪（位置、速度、朝向）
├─ claw_check.py      # UVC：爪内各类目标计数，前方减速带和斜坡
├─ link/              # 与 STM32 的协议（已实现，v0.2），见 link/README.md 与 Docs/protocols/maixcam-stm32.md
├─ calib/             # 标定脚本与结果（小文件）
└─ models/            # 模型文件；超过 20 MB 的不入库，在 README 里写下载位置
```

## 注意

- MaixCAM2 的 USB-C 接 MIXHUB 上行口，作为 USB 主机使用；调试时用 MaixVision 通过 WiFi 连接。
- 串口接 MIXHUB 串口 A，VO 跳线设为 3.3 V。
- 训练数据集不入库（`.gitignore` 已经排除 `datasets/`）。
