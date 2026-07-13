# QGimbal + BMI088 自动标定工具

工具路径：`tools/qgimbal_bmi088_auto_calibration.py`

该工具通过 QGimbal Micro-USB CDC 文本控制口的普通 `speed` 模式控制 yaw 轴匀速旋转，解析 `status` 返回的电机编码器角度作为参考，计算 BMI088 yaw 陀螺仪灵敏度。编码器角度只用于测量、减速和停止判据，不向云台发送 `angle` 或 `step_angle` 位置目标，避免角度 PID 放大安装结构的抖动。

## 接线

需要两个互相独立的串口：

1. MSPM0/BMI088 调试串口，用于接收 `imucal` 数据。
2. QGimbal Micro-USB CDC 控制口，当前设备枚举为 `/dev/ttyACM1`。

注意：

- QGimbal 仍需通过 XT30 接入 8-24 V 电源。
- 当前 MSPM0 的 `imucal` 位于外接 UART1/CH340，通常为 `/dev/ttyUSB0`；J-Link 的 `/dev/ttyACM0` 没有该数据流。
- BMI088、MSPM0、云台载荷必须刚性固定，共享同一 yaw 旋转轴。
- 旋转前确认线缆有足够余量；没有滑环时先只运行一圈。

## 启动

先确认串口：

```bash
find /dev -maxdepth 1 \( -name 'ttyUSB*' -o -name 'ttyACM*' \) -printf '%p\n'
```

示例：

```bash
python3 tools/qgimbal_bmi088_auto_calibration.py \
  --imu-port /dev/ttyUSB0 \
  --gimbal-port /dev/ttyACM1 \
  --speeds 5,10,20 \
  --approach-speed-rpm 4 \
  --turns 4 \
  --current-sens 66.31487
```

当前安装中 QGimbal 编码器与 BMI088 yaw 正方向相反，工具默认使用：

```bash
--reference-sign -1
```

## 首次联调

1. 先运行无运动探测：`python3 tools/qgimbal_bmi088_auto_calibration.py --probe`。
2. 保持云台失能，检查机械固定、旋转空间、急停可达和线缆余量。
3. 启动工具，确认 BMI088 和 QGimbal 两侧均持续收到数据。
4. 点击“使能并检查”，确认云台使能后保持静止。
5. 首次使用 `--speed-rpm 10 --approach-speed-rpm 4 --turns 1 --runs 1`。
6. 开始后手放在紧急停止按钮附近，确认参考角度和 BMI088 yaw 同向增长。
7. 验证紧急停止会发送 `ctrl speed 0` 和 `disable`。
8. 单轮测试通过后，再使用 5/10/20 rpm、每档正反各一轮进行正式标定。程序会在剩余约 90° 时降到 4 rpm，并根据编码器实际角度停止。

## 结果和判定

每次会话保存在 `logs/qgimbal_bmi088_cal/<时间>/`：

- `imu_raw.log`：BMI088 原始串口文本。
- `gimbal_raw.log`：QGimbal USB shell 原始文本。
- `gimbal_feedback.csv`：完整 QGimbal 反馈。
- `run_XX_imu.csv`：单轮 BMI088 样本。
- `run_XX_gimbal.csv`：单轮云台反馈。
- `session.json`：参数、每轮结果和推荐灵敏度。

单轮推荐值按下式从 nominal yaw 计算：

```text
recommended_sens = 65.536 * bmi088_nominal_delta / qgimbal_encoder_delta
```

最终参数使用所有有效轮次的鲁棒联合拟合，而不是直接采用单轮结果：

```text
reference_deg = scale_z * nominal_integral_deg
              + bias_correction_dps * duration_s
effective_sens = 65.536 / scale_z
```

联合模型会同时估计动态比例误差和残余零偏，并降低异常轮次的权重。

正式采用前应满足：

- 正向和反向结果没有明显系统性差异。
- 联合拟合残差较小，正反方向 mismatch 低于 0.2%。
- `l/to/e/o` 计数没有增长。
- `gn` 峰值低于 475 dps，未接近 BMI088 当前量程饱和。
- 云台实际转角接近目标且串口无超时。

工具检测到数据超时、采样错误、方向相反或陀螺仪接近饱和时，会停止并失能云台。软件急停不能替代断开云台主电源的硬件急停措施。

## 低干扰校准模式

`imucal,<ms>` 会进入系统级校准状态：强制电机停止，暂停题目、控制和提示输出；BMI088/Fusion 采集保持 400 Hz。OLED 清屏后仅以 200 ms 周期显示连续 yaw。校准帧以 100 ms 周期通过 UART0 非阻塞发送，不再镜像到 UART1。GUI 退出时发送 `imucal,off`，OLED 随后恢复普通页面。

`uartstat` 会同时报告 UART0 异步 TX 和 OLED I2C 状态：

```text
tx_drop/txp 应为 0
oled timeout/recovery/write_error 应为 0
```
