# miniBlance 差速小车固件

本工程是基于 STM32F103RCT6、STM32 HAL 与 EIDE/ARMCC5 的差速小车控制固件。当前配置支持：

- 编码器闭环速度控制；
- ROS 串口速度指令与里程计反馈；
- OLED 状态显示；
- DataScope 上位机示波器；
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


## 快速开始

1. 用 VS Code + EIDE 打开本目录。
2. 选择正确的芯片包和配置
3. 执行 EIDE 的 **Build/Rebuild**。
4. 烧录生成文件：`build/miniBlance/miniBlance.hex`。
5. 上电后默认显示 OLED；长按用户按键约 2 秒可切换至示波器模式。

当前目标：`STM32F103RC` / `STM32F103xE`，编译优化等级为 `-O3`，输出目录为 `build/miniBlance/`。

## 运行流程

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



## ROS 串口接口（USART1）

| 项目 | 配置 |
|---|---|
| 外设 | USART1 |
| 引脚 | PA9 = TX，PA10 = RX |
| 波特率 | 115200，8N1，无流控 |
| 指令超时 | 500 ms |
| 反馈周期 | 50 ms（20 Hz） |

USART1 接收采用单字节中断。每个有效控制帧会更新 `Move_X`、`Move_Z` 并刷新通信看门狗时间；连续 500 ms 未收到有效帧时，二者都会自动置零并关闭电机控制输出。

### ROS 发送控制帧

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




### ROS 接收反馈帧

单片机每 50 ms 向 ROS 返回一个固定 24 字节反馈帧。16 位字段由 STM32 结构体直接发送，因此采用小端字节序（低字节在前）：

| 字节 | 内容 |
|---:|---|
| 0 | 帧头 `0x7B` |
| 1 | `Flag_Stop`：`0` 表示电机控制使能，非 `0` 表示停止 |
| 2–3 | X 轴线速度，`int16` 小端，缩放系数 1000 |
| 4–5 | Y 轴线速度，`int16` 小端，缩放系数 1000；差速车固定为 0 |
| 6–7 | Z 轴角速度，`int16` 小端，缩放系数 1000 |
| 8–9 | X 轴加速度，`int16` 小端 |
| 10–11 | Y 轴加速度，`int16` 小端 |
| 12–13 | Z 轴加速度，`int16` 小端 |
| 14–15 | X 轴角速度，`int16` 小端 |
| 16–17 | Y 轴角速度，`int16` 小端 |
| 18–19 | Z 轴角速度，`int16` 小端 |
| 20–21 | 电池电压，`uint16` 小端，单位 mV |
| 22 | XOR 校验：字节 0–21 逐字节异或 |
| 23 | 帧尾 `0x7D` |


## DataScope 上位机（UART4）

| 项目 | 配置 |
|---|---|
| 外设 | UART4 |
| 引脚 | PC10 = TX，PC11 = RX |
| 波特率 | 115200，8N1，无流控 |
| 发送方向 | 当前为单向发送到上位机 |
| 刷新周期 | 50 ms（20 Hz） |

接线：`PC10 → USB-TTL RX`，并连接两端 `GND`。PC11 保留为接收脚，但当前没有实现 UART4 接收中断或上位机命令解析。


### OLED与示波器模式切换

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


### MPU6050

通过 `Inc/Header.h` 控制：

```c
#define USE_MPU6050  0
```

当前默认关闭：不会调用 `MPU6050_Init()` 或角度解算，ROS反馈中的IMU量会填零。若恢复IMU，需同时确认MPU6050源文件未被EIDE排除、I2C接线正确，并把宏设为 `1` 后完整编译。


