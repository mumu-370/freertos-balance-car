# FreeRTOS Balance Car

基于 STM32F103 的两轮自平衡车，把裸机版三环串级 PID 移植到 FreeRTOS。
硬件驱动沿用江协科技平衡车教程的标准库实现，本项目的主要内容是 RTOS 侧的任务划分、调度策略、同步机制与实时性验证。

## 演示

[▶ 点击观看实车演示视频](demo/balance-car-demo.mp4)

## 功能

- 六任务架构：LED / Control / Speed / Key / Display / Comm
- 三环串级 PID：角度环（内环）、速度环（外环，输出作为角度环目标）、转向环（左右差速）
- OLED 实时显示三环参数与运行状态（分页刷新，单页约 1.2ms）
- K1 按键启停，±50° 倒地自动保护
- 蓝牙遥控与在线调参：`[slider,AngleKp,3.5]` / `[joystick,LH,LV,RH,RV]` 方括号帧，走 **中断 → 队列 → 任务** 的事件驱动链路
- 栈水位与 CPU 占用率统计：`uxTaskGetSystemState` + TIM1 10kHz 运行时间时基，每 5 秒串口输出
- DWT 周期计数器实测控制周期抖动：**avg 10.00ms / min 9.99ms / max 10.01ms**

## 任务划分

| 任务 | 周期 | 优先级 | 栈（word） | 职责 |
|---|---|---|---|---|
| KeyTask | 1ms | 4 | 128 | 按键扫描（20 分频消抖）、K1 启停 |
| ControlTask | 10ms | 3 | 320 | 读 MPU6050、互补滤波、角度环 PID、电机输出 |
| SpeedTask | 50ms | 2 | 160 | 读编码器、速度环、转向环（串级 + 差速） |
| DispTask | 50ms | 1 | 256 | OLED 分页显示（8 页轮转）+ 串口数据输出 + 每 5 秒打印栈水位/CPU |
| CommTask | 事件驱动 | 1 | 256 | 队列阻塞接收，蓝牙协议解析（调参 / 遥控） |
| LEDTask | 500ms | 1 | 128 | 运行指示灯 |

## 信号链

```
编码器 ──► 速度环(SpeedPID) ──► 角度环目标 AnglePID.Target
MPU6050 ──► 互补滤波 ──► 角度环(AnglePID) ──► 平均 PWM
                        + 转向环(TurnPID) ──► 差速 PWM ──► 左右轮
```

## 实时性设计

- 控制/速度/按键任务使用 `vTaskDelayUntil`（绝对延时），周期与算法参数严格绑定
  （陀螺仪积分系数 0.01、编码器换算窗口 0.05、按键消抖 1ms）
- MPU6050 与 OLED 共用 PB10/PB11 软件 IIC，用互斥量保护，**锁只覆盖真正的 IIC 访问**
- 蓝牙命令走 `USART2 中断 → xQueueSendFromISR → 3 帧 × 100B 队列 → CommTask xQueueReceive 阻塞`：
  中断里只做收帧入队、不做解析，两帧紧挨着也不会互相覆盖，响应延迟从轮询版的最多 20ms 降到微秒级
- 中断优先级：USART2 抢占 6、USART1 抢占 7（`NVIC_PriorityGroup_4`），
  必须 ≥ `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`（=5）才允许在 ISR 里调用 `FromISR` API
- 抖动测量用 `DWT->CYCCNT`（72MHz，13.9ns 分辨率），比较相邻两轮的实际进入间隔

| 版本 | max 抖动 | 原因 |
|---|---|---|
| 整屏刷新 `OLED_Update`（10ms）+ 锁覆盖全部 OLED 操作 | ≈20ms | 刷屏阻塞控制任务 |
| 锁收窄到 `OLED_Update` 一行 | ≈20ms | 瓶颈是整屏刷新本身 |
| 分页刷新 `OLED_UpdatePage`（1.2ms/页，8 页轮转） | **10.01ms** | 只剩 tick 对齐误差 |

## 资源占用（实测）

栈水位 = 历史最低剩余栈（word，越小越吃紧），CPU 占用由 TIM1 10kHz 时基统计：

| 任务 | 栈剩余（word） | CPU |
|---|---|---|
| DispTask | 45 | 91% |
| Idle | 118 | 4% |
| ControlTask | 252 | 4% |
| CommTask | 224 | 0% |
| SpeedTask | 130 | 0% |
| LEDTask | 106 | 0% |
| KeyTask | 100 | 0% |
| Tmr Svc | 102 | 0% |

DispTask 独占 91% 的根因是 24 次 `OLED_Printf` 的 `%f` 浮点格式化（每次 1~2ms），
不是 OLED 硬件刷新（1.2ms/页）；控制链（Control + Speed + Key）合计仅 4%，实时性没有压力。

## 编译

- Keil MDK 5（ARMCC）
- STM32F10x 标准外设库
- FreeRTOS 内核（`configTOTAL_HEAP_SIZE = 8KB`，`configUSE_MUTEXES = 1`）

## 目录结构

```
06_balance_freertos/
├── User/          # main.c：任务函数、调度、全部 RTOS 逻辑
├── Hardware/      # 江协驱动：MPU6050 / OLED / Motor / Encoder / Key / BlueSerial / PWM
├── System/        # Delay / Timer
├── FreeRTOS/      # 内核源码 + FreeRTOSConfig.h
├── Start/         # 启动文件与 CMSIS
├── Library/       # STM32F10x 标准外设库
└── Project.uvprojx
```

## 参考

- 江协科技《STM32 入门教程》平衡车部分（硬件驱动、裸机三环 PID）
- FreeRTOS 官方文档
