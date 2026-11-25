# 四款传感器的离线标定证据（2026-11-25）

现有记录支持核验六轴单位、相对航向、三路 DTS 方向和点阵包格式。四款传感器均缺少覆盖实际工况的外部真值，本次没有写入零偏、比例因子或距离补偿。下列“实测”均来自已有记录，本轮只在电脑上重算和回归。

## 装车几何暂定值与下次上车前复核

以下数值由用户提供，尚待装车精测。底盘为前驱，左右履带中心线间距暂取 **250 mm**，同侧前驱动轮轴心至后从动轮轴心的距离暂取 **100 mm**。履带中心距描述机械尺寸，转向时受滑移影响的有效轮距仍待实测。

三只 DTS 的原始位置均相对用户所称的“轴中点”。暂按原始图 **x 向右、y 向前** 解读，保持同一原点，换到项目车体系 **x 向前、y 向左**，即 `(x车, y车) = (y原, −x原)`。下表只换轴；“轴中点”具体对应哪根实物轴，以及它与里程计原点的平移量，仍待确认。[项目车体系约定](../plan/system-design.md)

| DTS | 用户给定 (x右, y前)，mm | 换算后 (x前, y左)，mm |
|---|---:|---:|
| 左 | (−80, −50) | (−50, +80) |
| 右 | (+80, −50) | (−50, −80) |
| 后 | (0, −100) | (−100, 0) |

前置 SEN0628 点阵安装高度暂取 **50 mm**，俯仰角暂取 **−10°**，按水平朝前为 0°、光轴向下 10° 解读。

**下次上车前提醒**：在实车上标明轴中点和车头方向，复量两项底盘尺寸、三路 DTS 测距窗口相对该点的位置及各自朝向，再以水平地面为基准复量前点阵窗口高度和光轴俯角。当前缺少实测外参及场地墙面的坐标、朝向和对应关系，测距只能作为相对观测，不能充作场地绝对定位。

## BMI323（Gravity SEN0692）

主控读取 DFRobot 板上 MCU 的寄存器表。T13 读回 VID/PID/FW 为 `3343/0006/1000`（十六进制），读地址写入后立即读取会返回上一请求的数据。驱动保留两 tick 等待。普通模式配置为 ±8 g、±1000 °/s，六个有符号小端字依次为加速度和角速度 XYZ。每 LSB 相当于 0.24414 mg、30.5176 mdps，转成整数 mg、mdps 后才发布。主控每 10 ms 轮询一次。[DFRobot 整板规格](https://wiki.dfrobot.com/sen0692/) · [官方驱动 d100ad40](https://github.com/DFRobot/DFRobot_Multi_DOF_IMU/blob/d100ad40/src/DFRobot_Multi_DOF_IMU.cpp) · [T13 总线与噪声](measurement-guide.md)

厂家给出的加速度灵敏度误差为 ±0.5%，陀螺灵敏度误差分别为自动校准前 ±3%、校准后 ±0.7%。Bosch 所列寿命期典型零偏为加速度 ±50 mg、角速度 ±1 °/s。当前实物的自动校准状态、六面静置零偏、各轴标度、温度系数和完整车体系安装变换均待核实。[DFRobot 参数表](https://wiki.dfrobot.com/sen0692/) · [Bosch BMI323 产品资料](https://www.bosch-sensortec.com/media/boschsensortec/downloads/product_flyer/bst-bmi323-fl000.pdf)

2026-11-18 车身静置 5 s，无线记录有 241 个独立 IMU 时间戳。按原文件逐样本等权重计算，下表标准差的分母为 240。单姿态加速度均值包含重力投影，不能直接当作三轴零偏。T13 另一次 1000 样本静置的陀螺标准差为 102 / 85 / 88 mdps。[T7 静置原始数据](data/T7/inertial-static-20261118.txt) · [T13 记录](measurement-guide.md)

| 传感器坐标系 | X 均值 ± 样本标准差 | Y | Z |
|---|---:|---:|---:|
| 加速度（mg） | −4.71 ± 0.70 | +10.44 ± 0.67 | −1007.43 ± 0.73 |
| 角速度（mdps） | −25.52 ± 99.18 | −120.71 ± 87.90 | +65.58 ± 87.02 |

## HWT101（无后缀）

物理量程为 ±400 °/s，协议对有符号角速度字使用 2000/32768 °/s 每 LSB；若直接把换算系数改成 400，读数将缩小五倍。0x52 的第二个数据字为原始角速度、第三个为校正后角速度；0x53 第三个字为上电归零的相对航向，每 LSB 为 180/32768°。厂家航向精度典型值为 0.1°，水平分辨率约 0.0055°。产品页与本地规格副本的陀螺温漂分列 ±5 和 ±0.2 (°/s)/℃，本车没有温扫证据。[维特同型号产品页](https://wit-motion.cn/proztmz/54.html) · [维特规格书](https://wit-motion.yuque.com/wumwnr/docs/sgc4nf) · [串口协议](https://wit-motion.yuque.com/wumwnr/ltst03/seuiba)

T5 的真件在 115200 bit/s、10 Hz、USB 供电且水平固定时，600.016 s 内首末各一秒的平均航向相差 **−1.173°**。版本字为 0xFFFF，具体固件版本未知。RRATE 写入 0x0B 后，3 s 内两类各收 750 帧，断电重启后约 248 帧/s/类。协议表把该档列为 200 Hz；重放或积分应使用记录时标。T7 两个相反方向的原地转向中，驱动窗口内 HWT 增量为 −15.77°、+19.33°，BMI323 Z 积分为 −14.85°、+20.46°，两者符号一致。窗口未精确同步，真实角度、动态精度及十圈回零误差仍待测。[T5、T7 实测条件](measurement-guide.md) · [T7 动态原始数据](data/T7/wheels-inertial-ground-20261118.txt)

## DTS6012M（右、左 UART，后 I²C）

北极芯微中文产品页列 0.2–20 m，0.2–6 m 标称 ±60 mm，更远为 ±1%，典型 100 fps、最高 250 fps。另一个厂家 PDF 列出 4 m 的精度分界和最高 1000 fps。三只模组的具体修订未知。项目所用用户手册列出 50/100/250 fps 三档，因此不能按 1000 fps 推算车上的采样时间。[厂家产品页](https://www.polarisic.com/product/parameter/index125.html) · [厂家数据手册](https://www.polarisic.com/uploads/soft/20240614/1718357516.pdf) · [用户手册 §9–11](https://www.siman.asia/uploadfile/202412/593cccfce77c384.pdf)

UART 示例帧的主目标字节 `4B 03` 对应 843 mm，CRC 线路字节为 `BB D8`。后侧寄存器 0x00 起连读两字节，高位先到。两条路径均按 200–20000 mm（含两端）判量程；任务显示的年龄从主控处理时刻计起。T3 将挡板依次置于约 0.5 m 处，得到下表。挡板位置为估测，表中的极差只反映短窗口内读数波动；三个方向均没有卷尺基准、多距离或不同入射角的误差曲线。[用户手册示例](https://www.siman.asia/uploadfile/202412/593cccfce77c384.pdf) · [T3 挡板原始读数](measurement-guide.md#t3-dts6012m-测围栏误差曲线--决定侧后测距的有效范围)

| 挡板方向 | 查询次数 | 本路范围（mm） | 极差（mm） |
|---|---:|---:|---:|
| 右 | 5 | 497–506 | 9 |
| 左 | 5 | 506–509 | 3 |
| 后 | 6 | 488–494 | 6 |

## SEN0628（RP2040 + VL53L7CX 点阵）

DFRobot 中文页给出 20–3500 mm，20–200 mm 段对白色目标 ±11 mm，对浅灰或灰色 ±12 mm；远段分别为 ±5% 和 ±6%。英文页把上限写为 4000 mm。中文 V1.3 发布说明将无效点统一编码为 4000，本车也观察到该值。审核距离时将 4000 排除并单计无效比例，保留原始 64 点位置；3500 mm 以上的有效性及本车 UF2 版本待核实。光学视场标称水平和垂直各 60°。ST 对 8×8 给出的上限为 15 Hz，60 Hz 对应 4×4。[DFRobot 中文规格与固件说明](https://wiki.dfrobot.com.cn/SKU_SEN0628_矩阵激光测距传感器) · [英文规格](https://wiki.dfrobot.com/sen0628/) · [ST UM3038 §4.4 表 2](https://www.st.com/resource/en/user_manual/um3038-a-guide-to-using-the-vl53l7cx-timeofflight-multizone-ranging-sensor-with-90-fov-stmicroelectronics.pdf)

历史 100 kHz 窗口共成功读取 9113 次 / 601.540620 s，约 15.15 次/s，最长成功读取耗时 29.967 ms。读事务可重复取得同一光学帧。空房间观测中无效点占 67%–69%。逐区距离偏差、重复性、目标反射率、光照及安装朝向缺少带真值的数据，无法据此填写 64 区校正表。[历史计数与时间戳复核](../plan/project-status.md) · [T7 完整点阵接收记录](measurement-guide.md)

### field5 前方宽障碍离线候选（2026-11-26）

暂取窗口高 50 mm、光轴向下 10°。水平地面的中心光线交距约为 `50 / sin(10°) ≈ 288 mm`，向下的边缘光线会更早遇地。因此取整张点阵的最近一点可能把地面当成障碍。下表只统计原文保存了全部 64 个数值的落地背景，未用无线汇总帧数补齐。首四行指日志线序，其实际上下方向与本次暂定安装姿态是否和旧车一致，仍需实物核对。

| 原始记录 | 完整矩阵 | 每帧 20–200 mm 点数 / 64 | 首四行近点最多 / 32 | 宽障碍候选 |
|---|---:|---:|---:|---:|
| [11-17 落地](data/T7/wheels-ground-20261117.txt) | 3 | 16–16 | 0 | 0 |
| [11-17 落地 30%](data/T7/wheels-ground-30pct-20261117.txt) | 6 | 13–14 | 0 | 0 |
| [11-18 落地惯性记录](data/T7/wheels-inertial-ground-20261118.txt) | 16 | 9–28 | 10 | 0 |

离线候选接收 field5 当前正向驱动段的观测。20–200 mm（含端点）为候选近点，0、4000 和其他区间均不计入。分母固定 64，要求至少 40 个近点，且首四行中至少三行各有六个近点。宽度与点数为初选工程门限。点阵主控读完年龄最多 100 ms，BMI 年龄最多 20 ms，二者时差最多 20 ms；姿态门限取 |ax|、|ay| ≤150 mg，az 在 −1150 至 −850 mg。加速度窗只在近似准静态时反映水平姿态。

在同一正向段内，须两次相邻主控读取、间隔 40–100 ms、点阵内容有变化且均命中，才锁存本轮模拟停车。换段、姿态失效或观测缺失切断确认。当前 SEN0628 成功读取序号并非曝光计数，无传感器侧帧号；完全相同的两张真图也会被保守排除。旧文本缺少重放全部门禁所需的同步主控时标，25 张原帧只用于空间负例。合成宽板用于验证多帧逻辑。复验可在仓库根目录运行 `python -m pytest -q Code/Tools/tests/test_front_guard_replay.py`。[离线判定与逐日志统计入口](../../Code/Tools/front_guard_replay.py)

实车当前仅双编码器、HWT 航向/角速与通过质量门限的 BMI 角速参与 field5 运动闭环；SEN0628 与左、右、后 DTS 用于记录、监看。缺少当前安装下带净距真值的正面宽板样本，也未量出从进入视场、两帧确认、撤 PWM 到完全滑停的总距离，因此候选仅在电脑运行。200 mm 是各点相对窗口的斜距上界，无法给出车头制动净距；窄杆、低矮、偏置目标、镜面或缺回波可能漏检。后续需用当前装车方向录制平地及不同距离的宽板正例，记录姿态和逐帧时标，并在相应速度和地面量出滑停距离。

三束 DTS 的有效下限为 200 mm，单束方向已用约 0.5 m 挡板验证。转动时车角扫过的区域可能在三束之间，车边紧贴的物体也可能落入盲区。250 mm 履带中心距与 100 mm 轴距不足以确定整车外廓、附件、瞬时转心及停止扫角。当前保留转向时三路相对距离监看，待测整车扫掠包络、波束覆盖及旋转停车角后再定联锁。虚拟边界不产生回波，三束读数均不用于绝对坐标修正。

官方库对成功（0x53）和失败（0x63）均读取完整载荷；其他状态只消耗一个字节并继续轮询。旧驱动遗漏失败载荷，也会把未知状态后的三个字节误作应答头。主机回归分别复现了错误码残留和下一完整帧丢失。修正后，失败不会发布距离，持续未知状态会超时，随后正常 8×8 帧按行优先解包。历史在线错误的具体成因仍待核实。[DFRobot 驱动 058db6ca](https://github.com/DFRobot/DFRobot_MatrixLidar/blob/058db6ca/DFRobot_MatrixLidar.cpp) · [驱动回归](../../Code/Firmware/tests/test_sen0628_read.c)

## 复算与离线验证

本次传感器六个主机测试程序共 39 项通过，含新增的三项 SEN0628 事务回归。BMI323 重复计数改为从本次上线的首笔成功样本建立基准；全零首样本及重连首样本均不参与重复比较。固件 Debug 链接通过。传感器专项运行时无线接口正在迁移，最终全量结果见[整车离线审计](autonomy-offline-review.md)。本轮无上板验证。

商家随货资料按本机 `D:\项目\工创赛\元器件资料` 核对。SEN0692、SEN0628 各自目录的 DFRobot 驱动压缩包与上述固定版本的关键收包及换算实现一致。HWT101 串口协议采用目录内 2026-10-28 的语雀副本，本轮另核维特产品页。DTS 协议采用上列在线用户手册。T7 静置原文件 SHA-256 为 `c823f1b25624e4cc3de353fcd8a1dfbb47851f8450404959fab6ac8ae63c39dd`。

在仓库根目录用 Python 3 运行以下代码即可复算 BMI323 表。保留全部静置样本，不滤波、不重采样。

```python
from pathlib import Path
import re
from statistics import mean, stdev

log = Path("Docs/tests/data/T7/inertial-static-20261118.txt")
rows = [list(map(int, re.findall(r"-?\d+", line)))
        for line in log.read_text(encoding="utf-8").splitlines() if line.startswith("imu ")]
assert len(rows) == len({row[1] for row in rows}) == 241
for axis in list(zip(*rows))[2:]:  # 前两列为接收毫秒和主控微秒
    print(f"{mean(axis):.2f} ± {stdev(axis):.2f}")
```

主机使用 GCC 13.2、CMake 和 Ninja。固件只用 Arm GNU 14.3.1 交叉编译 Debug。主机回归入口如下，构建目录可换成独立临时目录。

```powershell
cmake -S Code/Firmware/tests -B Code/Firmware/build/tests -G Ninja -DCMAKE_C_COMPILER=gcc
cmake --build Code/Firmware/build/tests --target test_bmi323_calc test_hwt101_parse test_dts_uart test_dts_rear test_sen0628_calc test_sen0628_read
ctest --test-dir Code/Firmware/build/tests -R 'bmi323|hwt101|dts|sen0628' --output-on-failure
```
