# MSPM0G3507 / MSPM0G3519 双 CAN 电机连接方案

本文整理第二块 MSPM0 板用于连接 CAN 无刷电机时的接线方案。这里的“两个 CAN 电机”和“两路 CAN 总线”必须区分：

- 两个 CAN 电机可以挂在同一条 CAN 总线上，通过不同 CAN ID 区分。
- 两路独立 CAN 总线需要 MCU 有两个 CAN 控制器，或者额外增加外部 CAN 控制器。

## 结论

| MCU | 片上 CAN 外设 | 能否两路独立 CAN | 推荐用途 |
| --- | --- | --- | --- |
| MSPM0G3507 | 1 路：`CANFD0` | 不能直接做到 | 一条 CAN 总线控制两台电机 |
| MSPM0G3519 / G351x | 2 路：`CANFD0` + `CANFD1` | 可以 | 两条独立 CAN 总线，或一条总线多电机 |

无论 3507 还是 3519，MCU 的 `CANTX/CANRX` 都不能直接接电机的 `CANH/CANL`，中间必须接 CAN 收发器。

## 必需硬件

每一条 CAN 总线至少需要：

- 1 个 CAN 收发器，例如 `SN65HVD230`、`TCAN332`、`TCAN3403`、`TJA1051T/3`
- 1 对 CANH/CANL 双绞线或相邻走线
- 合理的 120Ω 终端电阻
- MCU、CAN 收发器、电机控制器共地

推荐使用 3.3V 逻辑兼容 CAN 收发器，避免 MCU IO 电平不匹配。

## MSPM0G3507 方案

### 能力边界

MSPM0G3507 只有 `CANFD0` 一路 CAN 外设，因此：

- 可以控制两台或多台 CAN 电机，只要它们挂在同一条 CAN 总线上。
- 不能用片上外设直接做两条互相独立的 CAN 总线。
- 如果必须做两路独立 CAN，需要换 MSPM0G3519/G351x，或给 3507 外接 SPI CAN 控制器。

### 推荐接线：一条 CAN 总线控制两台电机

优先使用 `PA12/PA13`：

| MSPM0G3507 | 功能 | CAN 收发器侧 |
| --- | --- | --- |
| PA12 | `CANFD0_CANTX` | TXD |
| PA13 | `CANFD0_CANRX` | RXD |
| 3V3 | 电源 | VCC |
| GND | 地 | GND |

CAN 收发器总线侧：

| CAN 收发器 | 连接 |
| --- | --- |
| CANH | 电机 1 CANH + 电机 2 CANH |
| CANL | 电机 1 CANL + 电机 2 CANL |

拓扑：

```text
MSPM0G3507
  PA12/CANTX ---- TXD
  PA13/CANRX ---- RXD
                 CAN 收发器
                   CANH ---- 电机1 CANH ---- 电机2 CANH
                   CANL ---- 电机1 CANL ---- 电机2 CANL
```

两台电机必须设置不同 CAN ID，软件按 ID 分别发送控制帧。

### 3507 备用引脚

`CANFD0` 还有一组可选 pin：

| MSPM0G3507 | 功能 |
| --- | --- |
| PA26 | `CANFD0_CANTX` |
| PA27 | `CANFD0_CANRX` |

如果 `PA12/PA13` 在实际板子上不方便接，或者被其他功能占用，可以改用 `PA26/PA27`。但注意当前项目里 BMI088 曾经规划过 `PA27` 作为可选中断脚，改用 CAN 后不要再复用。

### 3507 如果必须两路独立 CAN

有两种可行路线：

1. 换成 MSPM0G3519/G351x，用片上 `CANFD0 + CANFD1`。
2. 3507 保留片上 `CANFD0`，再外接一个 SPI CAN 控制器，例如 MCP2515 / MCP2518FD，再接第二个 CAN 收发器。

不推荐用软件模拟 CAN。时序风险高，电机控制场景不稳。

## MSPM0G3519 / G351x 方案

### 能力边界

MSPM0G3519/G351x 有两路 CAN 外设：

- `CANFD0`
- `CANFD1`

因此可以直接做两条独立 CAN 总线。每一路 CAN 外设仍然需要一个独立 CAN 收发器。

### 推荐接线：两路独立 CAN

推荐使用：

| CAN 总线 | MSPM0G3519 引脚 | 功能 | CAN 收发器侧 |
| --- | --- | --- | --- |
| CAN0 | PA12 | `CANFD0_CANTX` | CAN0 收发器 TXD |
| CAN0 | PA13 | `CANFD0_CANRX` | CAN0 收发器 RXD |
| CAN1 | PB21 | `CANFD1_CANTX` | CAN1 收发器 TXD |
| CAN1 | PB22 | `CANFD1_CANRX` | CAN1 收发器 RXD |

拓扑：

```text
MSPM0G3519
  CANFD0:
    PA12/CANTX ---- TXD
    PA13/CANRX ---- RXD
                   CAN 收发器 1
                     CANH ---- CAN 总线 0 H ---- 电机/节点 A
                     CANL ---- CAN 总线 0 L ---- 电机/节点 A

  CANFD1:
    PB21/CANTX ---- TXD
    PB22/CANRX ---- RXD
                   CAN 收发器 2
                     CANH ---- CAN 总线 1 H ---- 电机/节点 B
                     CANL ---- CAN 总线 1 L ---- 电机/节点 B
```

这套接法最适合“两个电机分别在两条独立 CAN 总线”。

### 3519 备用引脚

`CANFD0` 可选：

| MSPM0G3519 引脚 | 功能 |
| --- | --- |
| PA12 | `CANFD0_CANTX` |
| PA13 | `CANFD0_CANRX` |
| PA26 | `CANFD0_CANTX` |
| PA27 | `CANFD0_CANRX` |

`CANFD1` 可选：

| MSPM0G3519 引脚 | 功能 |
| --- | --- |
| PB21 | `CANFD1_CANTX` |
| PB22 | `CANFD1_CANRX` |
| PC21 | `CANFD1_CANTX` |
| PC22 | `CANFD1_CANRX` |
| PC26 | `CANFD1_CANTX` |
| PC27 | `CANFD1_CANRX` |

优先建议 `CANFD0 = PA12/PA13`，`CANFD1 = PB21/PB22`。GPIOC 相关 pin 需要确认目标封装和天猛星板子是否实际引出，不能只看芯片 pinmux。

### 3519 如果两台电机可以共总线

如果两台电机协议相同、波特率相同、ID 不冲突，也可以只用一路 CAN：

```text
PA12/PA13 -> CAN 收发器 -> CANH/CANL -> 电机1 + 电机2
```

这种方案布线更少，软件也简单。只有在以下情况才需要两路独立 CAN：

- 两台电机波特率不同
- 协议或 ID 冲突无法改
- 总线负载太高
- 希望电机互相隔离，任一总线故障不影响另一条
- 后续还要接更多 CAN 设备

## 终端电阻和总线注意事项

### 终端电阻

CAN 总线理论上只在总线两端各放一个 120Ω：

```text
120Ω -- CANH/CANL 总线 -- 120Ω
```

注意：

- 如果电机内部已经带终端电阻，不要再额外并太多。
- 多个 120Ω 并联会让总线等效阻值过低，导致通信不稳定。
- 短线台架测试可以临时放宽，但上车建议按规范处理。

### 共地

必须连接：

```text
MSPM0 GND -- CAN 收发器 GND -- 电机控制器 GND
```

CANH/CANL 是差分信号，但收发器仍需要共模参考。没有共地时很容易出现偶发丢帧、错误帧或收发器异常。

### 收发器电源

优先选 3.3V 逻辑兼容收发器：

| 收发器类型 | 建议 |
| --- | --- |
| 3.3V 供电/3.3V IO | 推荐 |
| 5V 供电但 3.3V 逻辑兼容 | 可用，需查数据手册 |
| 5V IO 不兼容 | 不建议直接接 MSPM0 |

## SysConfig 配置建议

### 3507

启用：

```text
CANFD0
```

推荐 pin：

```text
CANFD0_CANTX = PA12
CANFD0_CANRX = PA13
```

备用：

```text
CANFD0_CANTX = PA26
CANFD0_CANRX = PA27
```

### 3519

启用：

```text
CANFD0
CANFD1
```

推荐 pin：

```text
CANFD0_CANTX = PA12
CANFD0_CANRX = PA13

CANFD1_CANTX = PB21
CANFD1_CANRX = PB22
```

备用：

```text
CANFD0_CANTX = PA26
CANFD0_CANRX = PA27

CANFD1_CANTX = PC21 或 PC26
CANFD1_CANRX = PC22 或 PC27
```

## 最终推荐

### 如果仍使用 MSPM0G3507

推荐：

```text
PA12 / CANFD0_CANTX
PA13 / CANFD0_CANRX
1 个 CAN 收发器
两台电机挂同一条 CANH/CANL 总线
```

适合两台 CAN 电机 ID 可配置、波特率一致的场景。

### 如果换成 MSPM0G3519

推荐：

```text
CAN0:
  PA12 / CANFD0_CANTX
  PA13 / CANFD0_CANRX
  CAN 收发器 1

CAN1:
  PB21 / CANFD1_CANTX
  PB22 / CANFD1_CANRX
  CAN 收发器 2
```

这是两路独立 CAN 总线的最清晰方案。

