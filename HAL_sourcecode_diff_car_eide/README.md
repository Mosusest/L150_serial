# miniBlance 差速小车固件

本工程是基于 STM32F103xE、STM32 HAL 与 EIDE/ARMCC5 的差速小车控制固件。当前配置支持：

- 编码器闭环速度控制；
- ROS 串口速度指令与里程计反馈；
- OLED 状态显示；
- UART4 DataScope 上位机示波器；
- 电池电压采样；
- 可选 MPU6050（当前默认关闭）。

## 工程目录

本仓库目录是 EIDE 工程，实际源码位于其同级目录：

```text
HAL_sourcecode_diff_car_eide/       # 当前目录：EIDE 配置、构建产物
├── .eide/eide.yml                  # 源文件列表、编译器和目标配置
├── build/miniBlance/                # 构建产物
└── README.md

HAL_sourcecode_diff_car/            # 实际 STM32 源码
├── Src/                             # CubeMX/HAL 初始化代码
├── Inc/                             # 公共头文件
├── CONTROL/                         # 控制、PID、ROS 协议、显示逻辑
├── HAREWARE/                        # 电机、编码器、OLED、按键、DataScope
├── Drivers/                         # STM32 HAL/CMSIS
├── MPU6050/                         # 可选 IMU 驱动
└── miniBlance.ioc                   # CubeMX 配置
```

> 修改业务代码时，应修改 `../HAL_sourcecode_diff_car/` 中的文件；EIDE 会按 `.eide/eide.yml` 中的文件列表编译。

## 快速开始

1. 用 VS Code + EIDE 打开本目录。
2. 确认 ARM Compiler 5（AC5）与 STM32F1 DFP 已安装。
3. 执行 EIDE 的 **Build/Rebuild**。
4. 烧录生成文件：`build/miniBlance/miniBlance.hex`。
5. 上电后默认显示 OLED；长按用户按键约 2 秒可切换至示波器模式。

当前目标：`STM32F103RC` / `STM32F103xE`，编译优化等级为 `-O3`，输出目录为 `build/miniBlance/`。

## 上电与运行流程

```text
上电
 └─ 外设初始化：GPIO / ADC2 / PWM / 编码器TIM4、TIM8 / USART1 / UART4
     └─ OLED、蜂鸣器、车轮参数初始化
         └─ 启动TIM5中断（200 Hz，5 ms）
             ├─ 读取编码器并更新轮速
             ├─ 处理按键
             ├─ 每50 ms发送ROS反馈
             ├─ 判断500 ms通信超时
             ├─ 将 Move_X、Move_Z 解算为左右目标轮速
             ├─ 速度PI计算PWM
             └─ 输出左右电机PWM

主循环（基于 HAL_GetTick）
 ├─ 每50 ms更新电压平均值
 ├─ Flag_Show = 1：刷新OLED
 └─ Flag_Show = 0：通过UART4发送DataScope数据
```

## 控制与测速

### TIM5 控制周期

TIM5 是控制基准：

```c
#define CONTROL_FREQUENCY_HZ  200U
#define CONTROL_PERIOD_MS     (1000U / CONTROL_FREQUENCY_HZ)
```

在 `tim.c` 中使用 `Prescaler = 49`、`Period = 7199`，对应 200 Hz（5 ms）。不要只在 CubeMX 或只在宏定义中修改一个位置；两处必须保持一致。

### 编码器测速窗口

控制循环仍为 5 ms，但速度反馈采用最近 4 次编码器增量的滑动求和：

```c
#define ENCODER_WINDOW_TICKS  4U
#define ENCODER_WINDOW_FREQ   50.0f
```

因此有效测速窗口为 20 ms，速度反馈仍每 5 ms更新。该配置将单个编码器计数对应的速度台阶从约 27 mm/s 降至约 6.75 mm/s。

在目标 300 mm/s 附近，反馈在约 296.8 与 303.6 mm/s 间切换是正常的整数脉冲量化现象，长期平均值接近目标即可。

### 速度闭环

控制顺序如下：

```text
编码器增量 → 20 ms滑动测速 → Current_Encoder
Move_X / Move_Z → 差速运动学 → Target_Encoder
Current_Encoder 与 Target_Encoder → 增量式PI → PWM限幅/滑动滤波 → 电机驱动
```

主要位置：

- 测速：`CONTROL/control.c` 的 `Get_Velocity_From_Encoder()`
- 运动学解算：`Get_Target_Encoder()`
- PI：`CONTROL/pid.c`
- 电机输出：`HAREWARE/bsp_motor.c`

低速下若电机出现明显顿挫，应优先检查静摩擦、编码器分辨率和PI参数；不要盲目继续拉长测速窗口，以免增大闭环延迟。

## ROS 串口接口（USART1）

| 项目 | 配置 |
|---|---|
| 外设 | USART1 |
| 引脚 | PA9 = TX，PA10 = RX |
| 波特率 | 115200，8N1，无流控 |
| 指令超时 | 500 ms |
| 反馈周期 | 50 ms（20 Hz） |

USART1 接收采用单字节中断。每个有效控制帧会更新 `Move_X`、`Move_Z` 并刷新通信看门狗时间；连续 500 ms 未收到有效帧时，二者都会自动置零并关闭电机控制输出。

### ROS 控制帧

接收帧固定为 11 字节，所有 16 位数据均为大端有符号整数，缩放系数为 1000：

| 字节 | 内容 |
|---:|---|
| 0 | 帧头 `0x7B` |
| 1–2 | 保留，当前未解析 |
| 3–4 | `linear.x × 1000`，单位 mm/s |
| 5–6 | 保留的 Y 轴字段，当前未使用 |
| 7–8 | `angular.z × 1000`，单位 mrad/s |
| 9 | 字节 0–8 的异或校验 |
| 10 | 帧尾 `0x7D` |

例如 `linear.x = 0.3 m/s`、`angular.z = 0.5 rad/s` 时：

```text
X = 300 = 0x01 0x2C
Z = 500 = 0x01 0xF4
```

ROS必须持续发布命令（建议 10 Hz）；只发送一次命令会在 500 ms 后被通信看门狗清零。

### OLED中的ROS指令

差速车 OLED 的 `SPEED` 行显示：

- 左侧：`Move_X × 1000`，单位 mm/s；
- 右侧：`Move_Z × 1000`，单位 mrad/s。

转向显示保留 4 位，因此 `angular.z = ±1.0 rad/s` 显示为 `±1000`。若只使用3位显示，`1000` 会被截断为 `000`。

## DataScope 上位机（UART4）

| 项目 | 配置 |
|---|---|
| 外设 | UART4 |
| 引脚 | PC10 = TX，PC11 = RX |
| 波特率 | 115200，8N1，无流控 |
| 发送方向 | 当前为单向发送到上位机 |
| 刷新周期 | 50 ms（20 Hz） |

接线：`PC10 → USB-TTL RX`，并连接两端 `GND`。PC11 保留为接收脚，但当前没有实现 UART4 接收中断或上位机命令解析。

### OLED与示波器模式

```c
u8 Flag_Show = 1;
```

| `Flag_Show` | 行为 | LED2 |
|---:|---|---|
| 1 | OLED状态显示 | 熄灭 |
| 0 | UART4发送DataScope数据 | 点亮 |

用户按键长按约 2 秒会切换该变量。两种模式互斥：仅打开上位机不会自动开始发送示波器数据。

### 当前DataScope通道

`CONTROL/show.h` 中 `CHANNEL_NUMBER` 当前为 `4`：

| 通道 | 数据 | 单位 |
|---:|---|---|
| 1 | 左轮实际速度 `MotorA.Current_Encoder` | mm/s |
| 2 | 右轮实际速度 `MotorB.Current_Encoder` | mm/s |
| 3 | 左轮目标速度 `MotorA.Target_Encoder` | mm/s |
| 4 | 右轮目标速度 `MotorB.Target_Encoder` | mm/s |

通道编号必须连续，且 `CHANNEL_NUMBER` 必须不小于最高使用通道。只写入通道5、6而保持 `CHANNEL_NUMBER = 3` 时，这些数据不会被打包进UART帧。

## 电压与IMU

### 电压

ADC采样值在主循环中每50 ms累加，5次平均后更新 `Voltage`。OLED和DataScope显示的是该平均值。

### MPU6050

通过 `Inc/Header.h` 控制：

```c
#define USE_MPU6050  0
```

当前默认关闭：不会调用 `MPU6050_Init()` 或角度解算，ROS反馈中的IMU量会填零。若恢复IMU，需同时确认MPU6050源文件未被EIDE排除、I2C接线正确，并把宏设为 `1` 后完整编译。

## CubeMX 注意事项

`miniBlance.ioc` 管理大部分基础外设，但 UART4 是在 `Src/usart.c` 的 `USER CODE` 区手工添加的。CubeMX重新生成代码后，应检查以下内容仍然存在：

- `huart4` 声明；
- `MX_UART4_Init()`；
- PC10/PC11配置；
- `main.c` 中 `MX_UART4_Init()` 调用；
- `usart.h` 中的 UART4 声明和函数原型。

重新生成后务必执行一次 Rebuild，并重新烧录生成的 HEX。

## 修改前检查清单

1. 改变TIM5频率时，同时更新 `CONTROL_FREQUENCY_HZ`、`CONTROL_PERIOD_MS` 与 `.ioc` 中的TIM5参数。
2. 改变编码器窗口时，同时更新 `ENCODER_WINDOW_TICKS` 和 `ENCODER_WINDOW_FREQ`。
3. 改变DataScope通道时，同步调整 `CHANNEL_NUMBER`。
4. 改变ROS帧格式时，同时修改发送端、`bluetooth.c` 的解析位置及校验逻辑。
5. 改完后执行完整 Rebuild，确认生成最新 `build/miniBlance/miniBlance.hex` 后再烧录。
