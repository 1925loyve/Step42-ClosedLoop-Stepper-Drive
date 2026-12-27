# ST42 V1.2 驱动板 SDK 使用教程

用外部控制器通过 **UART 或 Classic CAN** 操作一块或多块 ST42。本文对应本仓库 [G431 固件](../STM32G431CBT6_test/Src/Step42Comms.c) 的 **二进制协议 v20**。V1.2 是硬件版本，协议版本用 Ping 读取。文件和 C 函数沿用 `step42_`、`Step42_` 前缀，直接使用即可。

**第一次接一块板，先走 UART。** 只接通信线和驱动板电源即可做 Ping 和状态查询，不必先让电机转动。多轴共线、已有 CAN 控制器或需要差分传输时选 CAN。两条路径最终共用同一套运动命令，不需要电脑上位机或 API Key 常驻。

[准备与接线](#prepare) · [UART 接入](#uart) · [CAN 接入](#can) · [首次运动](#motion) · [视觉追踪 PID](#pid) · [外部连续位置](#external) · [回包与遥测](#rx) · [参数保存](#flash) · [函数速查](#api) · [抓包与排错](#debug)

<a id="prepare"></a>

## 1. 准备与接线

### 1.1 选文件

下载同一个版本的 [firmware/SDK](./)，不要混用其他工程里同名的头文件。把下表需要的 `.c` 加入**外部主控**工程编译，把它们所在的 SDK 目录加入头文件搜索路径。不要把整个驱动板固件或 `tests/host` 加进单片机工程。

| 使用方式 | 加入工程的文件 | 参考或配套示例 |
|---|---|---|
| 任意主控的 UART | [step42_protocol.c](step42_protocol.c) 和 [.h](step42_protocol.h) | [example_minimal.c](example_minimal.c) 的发送函数是空桩，需要自行接入串口 |
| STM32 HAL UART | 上一行 + [step42_stm32_hal.c](step42_stm32_hal.c) 和 [.h](step42_stm32_hal.h) | 使用本文的查询和收发函数时再加入 [example_stm32_hal.c](example_stm32_hal.c) |
| 任意主控的 Classic CAN | `step42_protocol.c/.h` + [step42_can_transport.c](step42_can_transport.c) 和 [.h](step42_can_transport.h) | 对接主控的 CAN 收发 API，不需要 UART HAL 封装 |
| STM32 HAL CAN | 上一行 + [example_stm32_fdcan_hal.c](example_stm32_fdcan_hal.c) | 示例按 HAL 宏选择 F407 bxCAN 或 G431 FDCAN；文件名保留原名 |

CubeMX 生成代码后，Keil 在工程组内使用 **Add Existing Files to Group** 加入源文件，在 **Options for Target → C/C++ → Include Paths** 加入 SDK 目录。使用 C99 或更新版本。CubeIDE 可直接把所需文件放进 `Core/Src` 和 `Core/Inc`。应用代码写在用户代码区，避免下次生成时覆盖。

- **通用协议层**：`Step42_Build...` 只生成字节，不会自己发送。返回值为帧长，`0` 表示参数或空间不合适，不应发送。
- **STM32 UART 封装**：`Step42_STM32HAL_...` 绑定 `UART_HandleTypeDef`，封装发送和逐字节解析，不在后台自动接收，也不能传入 CAN 句柄。
- **示例收发层**：本文提供的 `...ExampleExchange` 在主循环中阻塞等待一条匹配回包。适合首次联调；高频控制、RTOS、多节点并发请按[接收章节](#rx)使用独立收发任务。
- **非 STM32**：ESP32-S3、其他 MCU 或 Linux 只需编译通用 C 层，UART 按实际长度写字节，CAN 额外使用分包层。不要把 `main.h` 或 STM32 HAL 移植进去。

### 1.2 找到接口

![ST42 外部 8PIN 插座及丝印](../../assets/st42-interface2.png)

按**驱动板丝印**接线，不要凭插头正反面猜顺序。更多图片见[接口与拨码](../../README.md#接口与拨码模式)。

| ST42 丝印 | 连接到外部控制器 |
|---|---|
| `V+`、电源 `GND` | 驱动板独立直流电源正负极，按产品规格使用 12～24 V；不要接主控 IO 或 USB 转串口的 5 V |
| `GND`（信号地） | 普通非隔离连接与控制器共地 |
| `RX`、`TX` | Error UART：主控 TX → ST42 RX，主控 RX ← ST42 TX，3.3 V TTL |
| `CH`、`CL` | 主控侧 CAN 收发器 CANH → CH，CANL → CL |
| `PWM` | 舵机式脉宽输入，使用 UART / CAN 时不接 |

**准备转动前**：断电接线，确认两相绕组对应 A+/A−、B+/B−，轴端磁铁与编码器对中，机构有足够行程。先空载或解除易碰撞的负载，使用适合电机的低电流和小位移。不要带电插拔电机。上电后若设备可能已有离线程序，先确认运行状态。

### 1.3 拨码决定谁能控制电机

| MS1 | MS2 | `board_mode` | 主控制通道 | Debug UART |
|---|---|---|---|---|
| OFF (1) | OFF (1) | 3 | UART，外部 RX/TX（USART2，Error） | USART3 受限调试 |
| ON (0) | OFF (1) | 1 | PWM 输入 | 不启用 SDK 通道 |
| OFF (1) | ON (0) | 2 | Classic CAN | USART3 受限调试 |
| ON (0) | ON (0) | 0 | Factory Debug，仅 USART3 | 作为主控制口 |

**Error 是接口名称，不是故障提示。** 外部串口可以同时承载普通指令和追踪误差。Debug 是板内 DTX/DRX 焊盘，适合接电脑调参和看波形。正常 UART/CAN 模式下不要从 Debug 发送速度、角度、步数或回零命令。不要把电脑和 MCU 的两个 TX 并接在一个 RX 上。

建议停机断电后拨好再上电。v20 也会在运行时检测变更，稳定约 100 ms 后切换接口、失能并重置接收状态；切换后重新查询。**通信方式、运动模式、指令模式是三件事**：拨成 UART 只说明串口可用，还需要选择相应运动模式；若已在指令模式，应先用上位机停止并退出。

<a id="uart"></a>

## 2. UART：先把状态读回来

### 2.1 CubeMX 配置

1. 驱动板拨 **OFF / OFF**。外部 STM32 可选任意空闲 UART/USART，不需要与板端 USART2 同号。
2. 在 **Connectivity → USARTx → Asynchronous** 选 TX、RX。设置 **115200 bit/s、8 数据位、无校验、1 停止位、无硬件流控、收发双向**。
3. 先用轮询示例，无需 DMA 和串口中断。若该串口已有中断或 DMA 接收，不要再用下面的轮询接收函数。调试打印走另一个串口。
4. 生成工程，按 1.1 加入 UART 文件和示例。示例默认 `huart2`；若用 USART1，把示例里的 `huart2` 都改为 `huart1`。封装默认包含 `main.h`，可通过 `STEP42_STM32_HAL_INCLUDE` 指定其他 HAL 入口头。

### 2.2 不转电机的通信测试

在主控应用文件中放入以下代码。**在 `MX_USART2_UART_Init()` 之后调用一次 `uart_probe()`**。在调试器观察返回值和 `uart_state`，不要在死循环里反复初始化。

```c
#include "step42_stm32_hal.h"

void Step42_STM32HAL_DemoInit(void);
int Step42_UART_ExampleQuery(Step42_Status *status);

static Step42_Status uart_state;

int uart_probe(void)
{
    Step42_STM32HAL_DemoInit();
    return Step42_UART_ExampleQuery(&uart_state);
}
```

返回 `0` 且 `uart_state.board_mode == STEP42_BOARD_UART`、`response_interface == 0`，说明 Error UART 已完成一次双向通信。继续看 `program_mode`、`enabled`、`mode` 和 `microsteps`。返回值为正时查[设备状态码](#debug)，`-1` 表示本地收发或解析失败，`-2` 是示例等待回包超时。先不要运行带运动的 Demo。

### 2.3 只用 HAL 封装或自行移植

自己的程序不依赖示例时，绑定句柄后可直接调发送函数。下面是**替代方案**，不要在同一个串口上同时维护两套接收器。

```c
#include "step42_stm32_hal.h"
extern UART_HandleTypeDef huart2;
static Step42_STM32HAL_Handle motor;

void init_motor_uart(void)
{
    Step42_STM32HAL_Init(&motor, &huart2, 100U);  /* 串口初始化完成后调用一次 */
}

int send_query(void)
{
    return Step42_STM32HAL_Query(&motor);
}
```

`STEP42_HAL_OK` 仅表示 `HAL_UART_Transmit` 成功。接收时把每个字节交给 `Step42_STM32HAL_ParseByte(&motor, byte, &reply)`，匹配 `reply.cmd` 和发送时的 `motor.seq`，再解码。`100U` 是本地主控发送超时毫秒数，不是电机运动时间。

ESP32-S3、Linux 等平台的最小 UART 发送和接收入口如下。实现 `write_all` 时把指定字节数**全部写完**，处理短写，成功返回 0。若异步发送，先拷贝到发送队列，不要持有局部数组指针。

```c
#include "step42_protocol.h"
extern int write_all(const uint8_t *data, uint16_t len);
static Step42_Parser parser;
static uint8_t query_seq;

void protocol_init(void) { Step42_ParserInit(&parser); }

int request_status(void)
{
    uint8_t tx[STEP42_MAX_FRAME_SIZE];
    uint16_t n = Step42_BuildQuery(tx, sizeof(tx), ++query_seq);
    return n ? write_all(tx, n) : -1;
}

/* 仅允许一条查询在途。每收到一个字节调用一次，返回 1 表示收到状态。 */
int on_uart_byte(uint8_t b, Step42_Status *out)
{
    Step42_Response r;
    if (Step42_ParseByte(&parser, b, &r) != STEP42_PARSE_FRAME) return 0;
    if (r.cmd != STEP42_CMD_QUERY || r.seq != query_seq) return 0;
    if (!r.len || r.payload[0] != STEP42_STATUS_OK) return -1;
    return Step42_DecodeQueryStatus(&r, out) == 0 ? 1 : -1;
}
```

二进制中经常有 `00`。不要用 `strlen`、`printf("%s")`、`println` 或在帧尾另加换行。

<a id="can"></a>

## 3. CAN：一条总线控制多块板

### 3.1 接线与地址

驱动板拨 **OFF / ON**。使用 **Classic CAN、500 kbit/s、11 位标准 ID、数据帧、每帧最多 8 字节**。即便外部主控使用 FDCAN 外设，也要选择经典帧，关闭 BRS。不能直接向 CH/CL 接 MCU 的 CANTX/CANRX 引脚。

```text
主控 CAN_TX / CAN_RX → 主控侧 CAN 收发器
                        CANH ───────── CH (板 1) ───────── CH (板 2)
                        CANL ───────── CL (板 1) ───────── CL (板 2)
                        GND  ───────── GND       ───────── GND
```

主干两端各跨接一个 120 Ω 终端电阻，中间节点不重复加。检查模块是否已带终端，不要只凭板上有焊盘就认为已装。参见 [TI 的 CAN 物理层说明](https://www.ti.com/lit/an/slla270/slla270.pdf)。

| Node ID | 发给驱动板的 ID | 主控接收的 ID |
|---:|---:|---:|
| 1（出厂默认） | `0x301` | `0x341` |
| 2 | `0x302` | `0x342` |
| 31 | `0x31F` | `0x35F` |

节点号为 **1～31**，和拨码无关。命令 ID 是 `STEP42_CAN_COMMAND_ID(node)`，即 `0x300 + node`；响应 ID 为 `STEP42_CAN_RESPONSE_ID(node)`，即 `0x340 + node`。没有用 0 号群发的约定。

多板第一次配置时，**先单独接一块**，用 UART 或上位机设置不同的 Node ID，确认后再并入 CAN。SDK 的 `Step42_BuildSetCanNodeId` 会请求写 Flash。若走 CAN 改号，成功回包用**新** ID，失败仍可能是旧 ID；先放行新旧两个响应 ID，随后用新 ID 查询。下面的单节点示例只接收固定 ID，不适合直接在线改号。

### 3.2 CubeMX：F407 与 G431 两个例子

先看 **Clock Configuration** 中 CAN 外设实际输入时钟，不要直接套用 CPU 主频。名义速率计算：`bit/s = CAN时钟 / [预分频 × (1 + BS1 + BS2)]`。这里只给出时钟符合时可用的示例。

| 主控 | CAN 时钟 | Prescaler | BS1 / TSEG1 | BS2 / TSEG2 | SJW | 计算结果 |
|---|---:|---:|---:|---:|---:|---:|
| STM32F407，bxCAN CAN1 | PCLK1 42 MHz | 6 | 11 TQ | 2 TQ | 1 TQ | 500 kbit/s |
| STM32G431，FDCAN1 | 内核 170 MHz、DIV1 | 10 | 28 TQ | 5 TQ | 1 TQ | 500 kbit/s |

- **F407**：Connectivity → CAN1，选择 Normal，启用自动重传和 `Transmit FIFO Priority`（按请求次序发送），使用新版 HAL 的 `HAL_CAN_AddTxMessage` / `HAL_CAN_GetRxMessage`。示例用 CAN1、滤波器组 0、FIFO0，双 CAN 分界为 14。已有滤波器时改用空闲组。可参考 [ST 的 F4 CAN 工程](https://github.com/STMicroelectronics/STM32CubeF4/blob/master/Projects/STM324xG_EVAL/Examples/CAN/CAN_Networking/Src/main.c)。
- **G431**：Connectivity → FDCAN1，选择 Classic、Normal、自动重传、`StdFiltersNbr = 1`、`ExtFiltersNbr = 0`、Tx FIFO。使用 **Nominal** 位时序。驱动板本身的配置可对照 [main.c](../STM32G431CBT6_test/Core/Src/main.c)。
- 两者都要给 TX/RX 选对引脚和复用，确保主控侧收发器不是待机模式。示例轮询 FIFO0，不依赖中断。已有 CAN 业务时，请合并滤波器和接收分发逻辑，不要让两个模块同时读取同一 FIFO 或重复 Start。

### 3.3 查询状态

把示例 [example_stm32_fdcan_hal.c](example_stm32_fdcan_hal.c) 中的 `NODE` 改成目标板 ID，默认句柄是 `hcan1` 或 `hfdcan1`。在主控调用 `MX_CAN1_Init()` 或 `MX_FDCAN1_Init()` 后调用一次 `can_probe()`。示例初始化已配置滤波器并启动总线。

```c
#include "step42_can_transport.h"

int Step42_CAN_ExampleInit(void);
int Step42_CAN_ExampleQuery(Step42_Status *status);

static Step42_Status can_state;

int can_probe(void)
{
    int rc = Step42_CAN_ExampleInit();
    if (rc != 0) return rc;
    return Step42_CAN_ExampleQuery(&can_state);
}
```

成功时 `can_state.board_mode == STEP42_BOARD_CAN`，`response_interface == 2`，`can_node_id` 和 `NODE` 一致。示例收发返回值与 UART 示例相同。**一次 Query 请求只占 1 个 CAN 包，但成功回包占 12 个包**，要及时清空 RX FIFO，不能每隔几十毫秒只取 1 包。

### 3.4 换其他主控或接入已有 CAN 总线

ST42 使用自定义分包，不是 CANopen 或 ISO-TP。应用层仍用 `Step42_Build...` 生成**完整二进制帧**，即使是短命令也必须加分包头。

1. 调用 `Step42_CAN_Encode(raw, n, packets, STEP42_CAN_MAX_SEGMENTS)`。返回 0 表示失败，否则按顺序发送每包的 `data` 和真实 `len`。请检查发送队列空位及错误，不要把末包补到 8 字节。
2. 第 1 包为 `A0 总字节数 前6字节`，后续为 `B1`、`B2`……加最多 7 字节。总长度包括帧头和 CRC。相邻分包间隔不要超过 30 ms；同一节点上一条指令没发完，不要插入新指令。
3. 只处理对应响应 ID 的标准数据帧。每个节点持有一个 `Step42_CAN_Reassembler`，首次调用 `Step42_CAN_ReassemblerInit`。每包传入 `Step42_CAN_ReassemblerPush(&rx, data, dlc, raw, sizeof(raw), &n)`：`0` 等下一包、`1` 得到完整帧、`-1` 重组失败。传入的是有效字节数，不是寄存器位域。
4. 组好后仍须调用 `Step42_ParseByte` 逐字节校验 CRC，再匹配命令和序号。主控重组器本身不计时，应用超时后应重置对应节点的重组器。多板监听时可放行 `0x341～0x35F` 并按 ID 分发；示例中固定一个 `NODE`，不要直接用一份重组状态混接多轴。
5. CAN 硬件 ACK、HAL 入队成功都不代表电机执行了命令。需要应用层回包；丢了回包不要自动重发相对移动或步数命令。

<a id="motion"></a>

## 4. 从第一次移动到连续旋转

### 4.1 让两种接口共用同一套运动代码

下面是一份可放入 `motor_app.c` 的示例，先完成第 2 或第 3 节的初始化和查询。`USE_ST42_CAN` 取 0 走 UART，取 1 走 CAN。`exchange` 是前面**示例文件**提供的函数，非通用协议层的内置宏。

```c
#include "step42_protocol.h"
#define USE_ST42_CAN 0
#if USE_ST42_CAN
#define exchange Step42_CAN_ExampleExchange
#else
#define exchange Step42_UART_ExampleExchange
#endif
int exchange(const uint8_t *raw, uint16_t len, Step42_Response *reply);

static uint8_t tx[STEP42_MAX_FRAME_SIZE];
static uint8_t seq;
#define TX tx, sizeof(tx), ++seq

static int command(uint16_t n)
{
    return n ? exchange(tx, n, 0) : -3;   /* -3：本地构帧失败 */
}

int read_status(Step42_Status *s)
{
    Step42_Response r;
    uint16_t n = Step42_BuildQuery(TX);
    int rc = exchange(tx, n, &r);
    return rc ? rc : Step42_DecodeQueryStatus(&r, s);
}

/* 仅在确认机械安全且准备操作时调用。不要在每帧或每次移动前重复调用。 */
int prepare_motion(uint8_t mode, uint16_t microsteps)
{
    Step42_Status s;
    int rc = read_status(&s);
    if (rc) return rc;
    if (s.program_mode || s.program_running || (s.sensor_flags & 0x06U)) return -4;
    rc = command(Step42_BuildStop(TX));
    if (rc) return rc;
    rc = command(Step42_BuildSetMode(TX, mode));
    if (rc) return rc;
    if (mode != STEP42_MODE_TRACK_PID && mode != STEP42_MODE_EXTERNAL_POSITION) {
        rc = command(Step42_BuildSetMicrosteps(TX, microsteps));
        if (rc) return rc;
    }
    rc = command(Step42_BuildEnable(TX, 1));
    if (rc) return rc;
    rc = read_status(&s);
    if (rc) return rc;
    return s.enabled && s.mode == mode && s.microsteps == microsteps ? 0 : -5;
}

int test_move(void)
{
    int rc = prepare_motion(STEP42_MODE_CLOSED_POSITION, 32);
    if (rc) return rc;
    return command(Step42_BuildMoveRelativeAngle(TX, 5.0f));
}

int stop_motion(void) { return command(Step42_BuildStop(TX)); }
int disable_motor(void) { return command(Step42_BuildEnable(TX, 0)); }
```

只在按键触发时执行一次 `test_move()`，例如空载相对移动 +5°。`0` 表示命令被接受，**不代表已经到位**。检查 `read_status` 的目标、位置、误差和转速。`-4` 是示例检测到指令模式、运行中的程序或温度警告/关断，`-5` 是使能、模式或细分回读不符。示例共享 `tx` 和 `seq`，只能由一个任务顺序调用。

**后面代码都接在这一段之后，按需选用，不要把所有示例依次运行。** `TX` 只是前三个参数的简写。控制器已经持续发误差或目标时，先停掉发送任务，再调用 `stop_motion()`。部分运动/追踪输入会触发自动使能，不能把失能当作禁止一切新指令的硬件锁。`Stop` 会终止运动或正在运行的指令，不等于退出指令模式或失能。保持承重时先支撑好负载，再决定是否失能。

### 4.2 选对运动模式

| 需求 | `STEP42_MODE_` 后缀 | 发送什么 | 谁负责闭环 |
|---|---|---|---|
| 走指定脉冲数 | `OPEN_POSITION` (0) | `BuildMoveSteps` | 开环，丢步不自动补 |
| 转到角度、相对移动、回零 | `CLOSED_POSITION` (1) | `BuildSetAngle`、`BuildMoveRelativeAngle`、`BuildHome` | 驱动板依据编码器修正位置 |
| 连续正反转 | `OPEN_SPEED` (2) | `BuildSetSpeed` | 开环速度，转速反馈仅供观察 |
| 外部给误差 | `TRACK_PID` (3) | `BuildSignalInput` | 驱动板计算追踪速度，固定 32 细分 |
| 外部给连续目标角 | `EXTERNAL_POSITION` (4) | `BuildExternalPositionTarget` | 驱动板按独立位置参数追踪 |

**切换模式会停止当前运动。** 当前固件每次显式选择普通闭环位置，还会以当前单圈角重建多圈坐标。不要在循环中不断发 `SetMode`，尤其不要在多圈回零前重复选择已处于的闭环模式。修改普通细分会停机并重新载入该细分的默认位置 PID 和加速度，因此应先选模式与细分，最后才调参数。

### 4.3 转速与脉冲如何换算

固件按 **1.8° 电机，每圈 200 整步** 计算。速度单位是 pulse/s，加速度是 pulse/s²。输入 RPM 时先换算，确认没超限再转成整数。

```text
每圈脉冲数 = 200 × 细分
转速 RPM = 脉冲速度 × 60 / 每圈脉冲数
脉冲速度 = RPM × 每圈脉冲数 / 60
普通速度上限 = min(5000 × 细分, 30000) pulse/s
```

| 细分 | 每圈脉冲数 | 普通速度上限 (pulse/s) | 对应理论 RPM |
|---:|---:|---:|---:|
| 1 | 200 | 5000 | 1500 |
| 2 | 400 | 10000 | 1500 |
| 4 | 800 | 20000 | 1500 |
| 8 | 1600 | 30000 | 1125 |
| 16 | 3200 | 30000 | 562.5 |
| 32 | 6400 | 30000 | 281.25 |
| 64 | 12800 | 30000 | 140.625 |
| 128 | 25600 | 30000 | 70.3125 |
| 256 | 51200 | 30000 | 35.15625 |

上表是指令上限，不保证带载能达到。用 `Step42_GetPulseSpeedLimit(microsteps)` 在应用层检查，非法细分会回退到 5000，不能据此判定细分合法。`BuildSetSpeed` 和 `BuildMoveSteps` 不知道板上细分，只校验 30000 硬上限；板端还会按实际细分判断。

### 4.4 速度、脉冲、闭环位置示例

```c
/* 16 细分、1600 pulse/s = 30 RPM。单独触发 stop_motion() 停止。 */
int rotate_30rpm(void)
{
    int rc = prepare_motion(STEP42_MODE_OPEN_SPEED, 16);
    if (rc) return rc;
    return command(Step42_BuildSetSpeed(TX, 1600, 3200));
}

/* 已处于速度模式时只改速度，不用重发模式或使能。 */
int change_speed(int16_t pps)
{
    return command(Step42_BuildSetSpeed(TX, pps, 3200));
}

/* 16 细分，反向 800 个脉冲 = 理论 -90°。 */
int open_quarter_turn(void)
{
    int rc = prepare_motion(STEP42_MODE_OPEN_POSITION, 16);
    if (rc) return rc;
    return command(Step42_BuildMoveSteps(TX, -800, 1200, 2400));
}

/* 已在普通闭环位置、32 细分，且已核对零点与行程。 */
int go_to_30deg(void)
{
    int rc = command(Step42_BuildSetPID(TX, 180.0f, 0.2f, 0.0f, 2000, 0.08f));
    if (rc) return rc;
    rc = command(Step42_BuildSetClosedAccel(TX, 3000));
    if (rc) return rc;
    return command(Step42_BuildSetAngle(TX, 30.0f));
}
```

- 速度值带正负，`0` 为零速；脉冲位置由 **steps 符号** 决定方向，速度填正数。普通速度模式不会因为断开串口就自动停止，系统要有独立停机手段。
- `SetAngle(30)` 是到绝对 30°，不是再转 30°。`MoveRelativeAngle(-5)` 是从**当前实测位置**减 5°。单次绝对值、相对增量和相对移动的最终目标都必须在 −7200°～+7200° 内。不要用频繁的相对命令代替连续位置输入。
- 动作串联时，轮询 `position_error_deg`、`speed_rpm`，并核对 `enabled`、目标是否与请求一致。按机构容差连续数次满足再继续，同时设置超时。`position_pid_active` 表示位置控制正在工作，并非到位标志。

### 4.5 全局零点与回零

把机构放到确定的参考位置，停稳后只执行一次 `command(Step42_BuildSetZero(TX))`，会保存到 Flash。查询 `zero_valid` 和 `angle_deg`，确认实际零位。不要每次开机都设一次，否则上次的参考位置会被覆盖。

在普通闭环位置模式调用 `command(Step42_BuildHome(TX, STEP42_HOME_NEAREST))`。可选：

| 常量 | 意义 |
|---|---|
| `STEP42_HOME_NEAREST` | 就近到等效单圈零点 |
| `STEP42_HOME_POSITIVE` / `STEP42_HOME_NEGATIVE` | 按指定方向到单圈零点 |
| `STEP42_HOME_MULTI_TURN` | 回到当前多圈坐标的 0° |

例如位于 +710°，就近回零可到 +720°，多圈回零才会向 0° 返回。断电不保留累积圈数。`BuildSetHomeMode` 修改默认回零方式并尝试保存；`BuildHome` 的参数只指定本次回零。这里的回零不是撞机械挡块寻找原点。

<a id="pid"></a>

## 5. 视觉追踪：发送误差，驱动板运行 PID

适合相机知道“目标偏离中心多少”，但不想在外部计算电机角度的场合。例：目标在 x=170，期望 x=160，可以先约定 `主误差 = 期望 − 实测 = -10`。先低限幅验证正负方向。**旧的数字加换行、旧命令 `0x13` 都不能用于 v20。**

### 5.1 启动一次，每个新样本发一次

以下代码沿用第 4 节的 `TX`、`command` 和 `prepare_motion`。如果已在上位机调好并保存整套参数，不要每次上电都覆盖它们，只需 `prepare_motion(STEP42_MODE_TRACK_PID, 32)`，再发送样本。下方是主动配置 RAM 的例子。

```c
int start_tracking(void)
{
    int rc = prepare_motion(STEP42_MODE_TRACK_PID, 32);
    if (rc) return rc;
    /* 单环、速度 10%、加速度 10%、控制频率 1 kHz */
    rc = command(Step42_BuildTrackConfig(TX, 1, 10, 10, 1));
    if (rc) return rc;
    rc = command(Step42_BuildTrackPid(TX, 0, 10.0f, 0.0f, 0.0f));
    if (rc) return rc;
    /* α、最小/最大增益、满量程、预测、超时、三组死区、功能使能位 */
    return command(Step42_BuildTrackAdvanced(TX, 0.25f, 1.0f, 1.0f, 10.0f,
                                             0, 250, 0.08f, 0.08f, 0.08f, 0));
}

int send_sample(uint8_t found, int16_t error, int16_t feedback)
{
    if (!found) { error = 0; feedback = 0; }
    return command(Step42_BuildSignalInput(TX, found, 0, 0, error, feedback));
}
```

- `start_tracking()` 只调用一次。以 60 帧/秒为例，每约 16.7 ms 有新结果时调用 `send_sample(1, -10, 0)`。不要把上一次识别结果在主循环中无限重发。
- 单环只使用第一个数。串级双环用 `BuildTrackConfig(TX, 2, 10, 10, 1)`，再分别调用 `BuildTrackPid` 设置环号 1、2。外环输出是内环的目标，内环误差 = 外环输出 − 第二个反馈值；要统一两者单位和正方向。第二个数不是第二台电机的 Y 轴指令。
- 正反馈会让误差变大。停机核对符号后，可用 `BuildSetTrackingDirection(TX, 1)` 反向主误差，`0` 恢复；不反转第二路反馈。
- 识别不到时，可继续按样本发送 `send_sample(0, 0, 0)`。**标志位为 0 本身不会屏蔽非零误差**，每个合法样本也会刷新超时。发零不等于立即失能或清除积分；必须停止时，停止发送样本，再发 `Stop`，需要时失能。若没有新帧，超过设定时间后追踪输出归零，不能把它当成所有模式的断线保护。
- `0x27` 在其他模式也可能应答成功，但只更新指令用的信号位；只有实际处于追踪模式时才把两个数送入 PID。先查 `mode`，不要只看 ACK。

### 5.2 信号帧和限幅

| `BuildSignalInput` 参数 | 含义 |
|---|---|
| `target_detected` | 0 未识别 / 1 已识别，FLAGS bit0 |
| `custom1`、`custom2` | 自定义 0/1 开关，分别是 bit1、bit2，可供离线指令判断 |
| `primary_error` | 有符号整数 −32768～32767，直接发送，不乘 100 |
| `secondary_feedback` | 有符号整数 −32768～32767，单环通常填 0 |

追踪固定 **32 细分**。速度和加速度百分比为 1～100，100% 分别对应 **15000 pulse/s** 和 **30000 pulse/s²**，示例 10% 分别为 1500 和 3000。控制频率 1～10 kHz，1 kHz 即每 1 ms 运算一次，不代表相机需要每毫秒发一帧。

### 5.3 高级参数

`Step42_BuildTrackAdvanced` 最后一个参数是开关掩码。`0` 关闭下列三项，按位或 `|` 可同时启用多项。**超时和死区不由这三个开关控制**。即使关闭也要为其他字段传入合法值。

| 掩码 / 字段 | 作用与范围 |
|---|---|
| `STEP42_TRACK_ADV_FILTER` | 一阶滤波，`filter_alpha` 建议按 0.001～1 设置；越小越平滑，但跟随更慢 |
| `STEP42_TRACK_ADV_PREDICTION` | `prediction_ms` 0～200 ms；按误差变化估计，噪声大时先关闭 |
| `STEP42_TRACK_ADV_GAIN` | `0.1 ≤ gain_min ≤ gain_max ≤ 10`，`full_error` 0.01～655.35。误差绝对值从 0 增至满量程时，增益从最小线性增至最大，再大也不继续增加；两者都为 1 时不变 |
| `timeout_ms` | 20～5000 ms。应大于传感器正常帧间隔并留抖动余量 |
| `single_deadband, outer_deadband, inner_deadband` | 单环、外环、内环各 0～65.535，单位取决于对应误差的定义 |

建议先只用小 Kp、Ki/Kd 为 0，小幅检查方向与限速，再一次只改一个参数。上位机可通过 Debug 读取数据流，外部控制器继续走 Error 或 CAN。

<a id="external"></a>

## 6. 外部连续位置：发送角度，不是误差

例如外部算法已经算出“电机现在应转到 +2.5°”。先设置并检查全局零点 `zero_valid == 1`，再写独立的细分、位置 PID、加速度、软范围和丢目标策略。这一模式共用全局零点，**不需要再设机械中心**。退出后固件恢复进入前保存的普通位置运行参数。

```c
/* 先停稳、确认不在指令模式，再按需配置。若已保存配置可略过此函数。 */
int configure_external(void)
{
    return command(Step42_BuildExternalPositionConfig(
        TX, 32, 3000, 180.0f, 0.2f, 0.0f, 2000, 0.08f,
        -15.0f, 15.0f, 200, STEP42_EXTERNAL_LOSS_HOLD));
}

/* configure_external 成功后只进入一次，32 要与该页独立细分一致。 */
int start_external(void)
{
    return prepare_motion(STEP42_MODE_EXTERNAL_POSITION, 32);
}

int send_target(float target_deg, uint8_t valid)
{
    return command(Step42_BuildExternalPositionTarget(TX, target_deg, valid));
}
```

| 参数顺序 | 约束 |
|---|---|
| `microsteps, acceleration` | 合法细分之一；加速度 1～65535 pulse/s² |
| `kp, ki, kd` | 每项 0～5000 |
| `output_limit, deadband` | 1～当前细分允许的脉冲速度上限；死区 0～65.535° |
| `minimum_deg, maximum_deg` | −7200°～+7200°，下限必须小于上限。按实际行程留出余量 |
| `timeout_ms, loss_action` | 20～5000 ms；保持、回零或失能 |

每个新样本调用一次 `send_target(2.5f, 1)`。有效目标丢失时，发送 `send_target(0.0f, 0)`（示例范围含 0），或等到超时。**即使 valid 为 0，角度也必须落在配置范围内**，否则板端返回超范围。`STEP42_EXTERNAL_LOSS_HOLD` 保持当前角度，`..._ZERO` 返回全局零点，`..._DISABLE` 失能；保持与回零的目标会被限制在软范围内。新有效帧可重新使能。

<a id="rx"></a>

## 7. 回包、状态和实时波形

### 7.1 三种“成功”不要混淆

| 层级 | 检查方式 | 能说明什么 |
|---|---|---|
| 主控发出 | 构帧长度非零、HAL 发送成功 / CAN 入队成功 | 本地传输已提交 |
| 设备接受 | 匹配命令和序号，`Step42_ResponseStatus` 返回 0 且取出的状态是 `STEP42_STATUS_OK` | 驱动板已接受本条命令 |
| 运动符合预期 | 多次 Query 或遥测，观察角度、转速、误差和使能状态 | 轴是否真的在转、是否到达目标 |

每条请求用独立的 `uint8_t seq`，依次递增，回包带原序号。接收器按**接口/节点 + 命令 + 序号**匹配。建议保留 0 给主动遥测；若序号自然回绕为 0，同时用长度区分。解析器会去掉响应命令的 `0x80` 位，C 结构里直接与 `STEP42_CMD_QUERY` 等比较。

### 7.2 单次查询与数据流

| 项目 | 单次 Query | 主动 Stream |
|---|---|---|
| 调用 | `Step42_BuildQuery(TX)` | `Step42_BuildSetStream(TX, 1)` 开，填 0 关 |
| v20 成功回包 | 71 字节载荷，整帧 77 字节 | 开关 ACK 载荷 1 字节；主动遥测载荷 31 字节，整帧 37 字节 |
| 何时收到 | 每次请求一次 | 默认关闭，目标间隔 50 ms，约 20 Hz；通信忙时可能推迟 |
| 解码 | `Step42_DecodeQueryStatus` → `Step42_Status` | `Step42_DecodeStreamTelemetry` → `Step42_Telemetry` |

全板共用**一条**主动数据流，最后一次请求开启的接口成为输出端，从任一允许的接口关闭都会关掉这条流。若相机使用 Error 发误差，通常让电脑通过 Debug 开流。遥测不包含所有设置；要确认电流、细分、模式或温度请发 Query。

| 状态字段 | 使用说明 |
|---|---|
| `enabled, mode, microsteps, chopper_mode, motion_profile` | 使能、运动模式、实际细分、斩波、加速曲线 |
| `hold_current, run_current` | 保持和运行电流档位，不是安培 |
| `board_mode, response_interface, can_node_id` | 拨码模式；本次响应来自 0 Error / 1 Debug / 2 CAN；CAN 节点号 |
| `zero_valid, home_mode, raw_angle, angle_deg` | 零点有效、回零方式、编码器原始值、相对零点的单圈角 |
| `multi_turn_angle_deg, position_target_deg, position_error_deg` | 当前多圈位置、闭环目标与误差；多圈画图不要用单圈角度 |
| `speed_rpm, temperature_c, sensor_flags` | 有符号实测 RPM、板载温度；bit0 温度有效、bit1 温度警告、bit2 过温关断 |
| `program_mode, program_running, program_count` | 是否处于指令模式、是否正在执行、指令条数 |
| `tracking_primary_error, tracking_secondary_feedback, tracking_output` | 两路输入与追踪输出。Query 的两路误差按有符号 16 位 ×100 存放，大约超过 ±327.67 会饱和，观察大误差请用 Stream 的 32 位字段 |

遥测结构的单圈角和目标字段分别叫 `current_angle_deg` 和 `target_angle_deg`。`absolute_angle_deg` 是编码器原始角，不是机械零点坐标。高频接收时，每个通道初始化一次解析器，UART 按实际收到的字节数送入，不要假设一次读取就是一帧；CAN 先重组。同一通道不要混用后台接收和前面轮询示例。

```c
#include "step42_protocol.h"

void accept_byte(Step42_Parser *p, uint8_t b)
{
    Step42_Response r;
    Step42_Telemetry t;
    Step42_Status s;
    uint8_t code;
    Step42_ParseResult result = Step42_ParseByte(p, b, &r);
    if (result != STEP42_PARSE_FRAME) return; /* 生产环境另计 CRC/长度错误 */
    if (Step42_ResponseStatus(&r, &code) != 0) return;
    if (code != STEP42_STATUS_OK) return;    /* 将错误交给对应的请求 */
    if (Step42_DecodeStreamTelemetry(&r, &t) == 0) {
        /* 用 t.multi_turn_angle_deg、t.speed_rpm 等更新波形 */
    } else if (Step42_DecodeQueryStatus(&r, &s) == 0) {
        /* 按 r.seq 匹配本次查询，保存 s */
    } else {
        /* 按 r.cmd、r.seq 分发 ACK、Ping 或两种配置查询 */
    }
}
```

`STEP42_PARSE_NONE` 表示等待后续字节；`STEP42_PARSE_CRC_ERROR`、`STEP42_PARSE_LENGTH_ERROR` 需要统计并丢弃坏帧。UART 中断可只负责入队，解析放在任务中。CAN 发送时同一节点的分包要串行，接收时及时搬空 FIFO。

<a id="flash"></a>

## 8. RAM、Flash 与参数回读

**调试时只改 RAM，调好后再保存指定页面。** `SetZero`、更改默认回零方式和更改 CAN ID 是例外，发生变化时会主动尝试写入 Flash。当前固件的配置写入有 **2000 ms** 间隔保护，真正写入会停止运动。不要在启动循环、视觉帧回调或定时器内反复保存。

| 要保留的内容 | 如何操作 |
|---|---|
| 全局零点 | `Step42_BuildSetZero(TX)`；显式保存范围 `STEP42_CONFIG_SAVE_GLOBAL` 只指零点 |
| 追踪 PID | `Step42_BuildSaveRuntimeConfigScope(TX, STEP42_CONFIG_SAVE_TRACKING)`，含频率、限幅、各环、反向与高级参数 |
| 外部连续位置 | `Step42_BuildSaveRuntimeConfigScope(TX, STEP42_CONFIG_SAVE_EXTERNAL)` |
| 全部可持久化配置 | `Step42_BuildSaveRuntimeConfig(TX)`，不带参数。不要把 `SAVE_ALL` 传给分范围函数 |
| 普通位置 PID、普通细分、临时运行速度等 | 不在上述保存范围中。保存配置也不是保存动作序列，不会因此上电自动运行 |

首次尚无有效配置镜像时，固件会用当前运行配置初始化整份镜像。首次保存前也应检查其他参数。建议按“写 RAM → 查 RAM → 停稳 → 保存一次 → 查 Flash → 重新上电复查”顺序验证。下面只读，不写 Flash：

```c
int read_tracking_flash(uint8_t *reverse)
{
    Step42_Response r;
    uint16_t n = Step42_BuildTrackQuery(TX, STEP42_CONFIG_SOURCE_FLASH);
    int rc = exchange(tx, n, &r);
    if (rc) return rc;
    if (r.len != 63 || r.payload[61] != STEP42_CONFIG_SOURCE_FLASH ||
        !r.payload[60]) return -6;  /* 非预期回包或没有有效 Flash 配置 */
    *reverse = r.payload[59];
    return 0;
}
```

`STEP42_CONFIG_SOURCE_RAM` 为 0，`STEP42_CONFIG_SOURCE_FLASH` 为 1。SDK 只有状态与遥测的结构化解码器，两种参数页请先确认 `cmd`、`seq`、状态和长度，再按下表取 `r.payload`，偏移从 0 起，均为小端。`/100` 表示读取整数后除以 100.0。

| 查询 | v20 成功回包字段 |
|---|---|
| `TrackQuery`，63 字节 | 1 模式、2 速度%、3 加速度%、4 kHz。5/17/29 各为一组单环/外环/内环 PID，每组 3 个 i32 /100 |
| 同上 | 41 滤波、43/45 最小/最大增益（u16 /1000），47 满量程（u16 /100），49/51 预测与超时（u16 ms），53/55/57 三个死区（u16 /1000） |
| 同上 | 59 反向、60 保存标志、61 来源、62 高级开关 |
| `ExternalPositionQuery`，44 字节 | 1 细分、3 加速度（u16），5/9/13 PID（i32 /100），17 限速（u16），19 死区（u16 /1000），21/25 下限和上限（i32 /100），29 超时（u16） |
| 同上 | 31/35 当前目标和实际角度（i32 /100），39 来源、40 保存标志、41 丢失策略、42 目标有效、43 全局零点有效 |

查 RAM 时“保存标志”表示当前参数是否与已保存值一致；查 Flash 时表示是否有有效配置，0 时不能把返回的零值当成已保存参数。连续位置的目标、实测角度、目标有效和零点有效仍是运行时信息。

<a id="api"></a>

## 9. SDK 函数速查

### 9.1 通用构帧函数

表中省略固定前缀 `Step42_Build` 和前三个参数 `(uint8_t *buf, uint16_t max_len, uint8_t seq)`。例如 `SetSpeed(speed, accel)` 的完整调用是 `Step42_BuildSetSpeed(tx, sizeof(tx), ++seq, 1600, 3200)`。所有构帧函数只返回字节数，不是设备状态。精确参数类型见 [step42_protocol.h](step42_protocol.h)。

| 命令 | 函数及附加参数 | 作用与限制 |
|---|---|---|
| 01 | `Ping()` | 读协议版本，成功载荷 `[0, 20]`，20 为十进制 |
| 02 | `Enable(enable)` | 1 使能、0 失能 |
| 03 | `SetAngle(angle_deg)` | 闭环绝对目标，±7200° |
| 04 | `SetSpeed(speed, accel)` | 带符号 pulse/s；加速度 1～65535 |
| 05 | `SetPID(kp, ki, kd, limit, deadband)` | 普通闭环，限速 1～细分上限，死区 0～10° |
| 06 | `SetStream(enable)` | 1 开启、0 关闭全板主动数据流 |
| 07 | `Query()` | 读当前状态 |
| 08 | `SetMode(mode)` | 运动模式 0～4，见第 4 节 |
| 09 | `Stop()` | 停止当前运动，终止运行中的指令 |
| 0A | `MoveSteps(steps, speed, accel)` | 开环位置，带符号非零脉冲数，速度和加速度为正 |
| 0B | `SetMicrosteps(microsteps)` | 1～256 的 2 次幂；追踪或外部位置模式不可用普通细分命令 |
| 0C | `SetClosedAccel(accel)` | 普通闭环加速度，1～65535 |
| 0D / 0E / 0F | `SetHomeMode(mode)`、`SetZero()`、`Home(mode)` | 保存默认方式、保存当前位置为零、按指定方式回零 |
| 10 | `TrackConfig(mode, speed_percent, accel_percent, frequency_khz)` | 1 单环 / 2 串级；两项 1～100%；1～10 kHz |
| 11 | `TrackPid(loop, kp, ki, kd)` | 0 单环 / 1 外环 / 2 内环；增益各 0～5000 |
| 12 | `TrackAdvanced(alpha, min, max, full, predict_ms, timeout_ms, single_db, outer_db, inner_db, flags)` | 参数含义见第 5 节，最后是功能位 |
| 14 / 15 | `TrackDefaults()`、`TrackQuery(source)` | 恢复运行时追踪算法默认参数、查询指定副本；反向位独立设置 |
| 16 | `SetChopperMode(mode)` | 0 静音 StealthChop，1 力矩 SpreadCycle |
| 17 | `MoveRelativeAngle(delta_deg)` | 闭环相对目标；增量与结果均受 ±7200° 约束 |
| 1E | `SetMotionProfile(profile)` | `STEP42_PROFILE_TRAPEZOID` 梯形或 `STEP42_PROFILE_S_CURVE` S 曲线 |
| 1F | `SetTrackingDirection(reverse)` | 0 正常，1 主误差取反 |
| 20 | `SaveRuntimeConfig()`、`SaveRuntimeConfigScope(scope)` | 持久化全部支持的设置或指定范围 1～3 |
| 21 | `SetCanNodeId(node_id)` | 节点 1～31，会保存 |
| 22 | `ExternalPositionConfig(microsteps, acceleration, kp, ki, kd, limit, deadband, min_deg, max_deg, timeout_ms, loss_action)` | 独立连续位置设置，见第 6 节 |
| 23 / 24 | `ExternalPositionTarget(target_deg, target_valid)`、`ExternalPositionQuery(source)` | 角度在前，有效位在后；读取 RAM 或 Flash |
| 26 | `SetCurrent(hold_current, run_current)` | 保持 0～31，运行 1～31，保持 ≤ 运行。是档位，不是 A 或 mA |
| 27 | `SignalInput(target_detected, custom1, custom2, primary_error, secondary_feedback)` | 三个 0/1 信号与两个 i16 整数，详见第 5 节 |

`Step42_BuildFrame(buf, max_len, cmd, seq, payload, payload_len)` 是自定义原始请求入口，参数顺序为**命令在序号前**。它不检查业务语义。`Step42_Crc8(data, len)` 计算校验，一般不用单独调用。所有浮点输入都应是范围内的有限数，调用前自行检查；不要依赖 C 整数窄化或 SDK 兜底。SDK 未提供离线指令编排的高级函数，建议在 Windows 上位机编排。

### 9.2 STM32 HAL UART 封装

以下函数前缀都是 `Step42_STM32HAL_`，首参均为 `&motor`。没有对应封装的命令（如细分、回零、追踪 PID 设置）走通用构帧与 `Step42_UART_ExampleExchange`，不要把已构造完整帧再喂给 `SendFrame`。

| 函数（省略首参） | 用法 |
|---|---|
| `Init(&huartX, timeout_ms)` | 初始化句柄、序号、解析器，无返回值 |
| `Ping()`、`Query()`、`SetStream(enable)` | Ping、单次查询和流开关 |
| `Enable(enable)`、`SetMode(mode)`、`Stop()` | 使能、切换运动模式、停止 |
| `SetAngle(deg)`、`SetSpeed(speed, accel)` | 普通闭环绝对角、开环速度 |
| `SetPID(kp, ki, kd, limit, deadband)`、`SetCurrent(hold, run)` | 普通闭环 PID、电流档 |
| `SetSignals(found, s1, s2, error, feedback)` | 对应 `SignalInput`，不是字符串 |
| `SetExternalPositionConfig(...)`、`SetExternalPositionTarget(deg, valid)` | 参数顺序同 22、23 |
| `QueryTracking(source)`、`QueryExternalPosition(source)` | 请求参数页，仍需收回包 |
| `SaveRuntimeConfig()`、`SaveRuntimeConfigScope(scope)` | 发起保存，不会自动核验 Flash |
| `SendFrame(cmd, payload, payload_len)` | 仅传命令与载荷，封装自动加序号、帧头和 CRC |
| `ParseByte(byte, &reply)` | 使用句柄内的解析器，返回 `Step42_ParseResult` |

发送函数返回 `STEP42_HAL_OK` (0)、`STEP42_HAL_ERROR` (−1，HAL 发送失败)、`STEP42_HAL_BAD_PARAM` (−2，句柄等无效)、`STEP42_HAL_BAD_FRAME` (−3，构帧失败)。这些是封装返回码，不是 `ExampleExchange` 的返回约定，也不是板端状态码。

<a id="debug"></a>

## 10. 抓包与常见问题

### 10.1 可以直接对照的十六进制帧

```text
请求：A5 5A LEN CMD SEQ PAYLOAD CRC8
响应：5A A5 LEN (CMD | 80) SEQ PAYLOAD CRC8
```

`LEN` 只计载荷，最多 72 字节，完整帧最多 78 字节。多字节数小端在前。CRC-8：初值 0x00、多项式 0x07、从高位开始、不反射、无最终异或；覆盖 LEN 到载荷末尾，**不含两个帧头字节，也不含 CAN 分包头**。下列数据均为十六进制，串口助手选择 HEX 发送、不要附加换行。

```text
Ping 请求，SEQ=01       A5 5A 00 01 01 12
Ping 成功，协议 v20     5A A5 02 81 01 00 14 E4
Query 请求，SEQ=02      A5 5A 00 07 02 65

节点 1 的 CAN Ping（ID / DLC / DATA）
301  8  A0 06 A5 5A 00 01 01 12
341  8  A0 08 5A A5 02 81 01 00
341  3  B1 14 E4
```

以下仅用于核对追踪数据，**接入运动系统时会影响控制**。SEQ=03，已识别、自定义 1 关、自定义 2 开，主误差 −123，内环反馈 +45：

```text
UART      A5 5A 05 27 03 05 85 FF 2D 00 68
CAN 301   A0 0B A5 5A 05 27 03 05
CAN 301   B1 85 FF 2D 00 68
UART ACK  5A A5 01 A7 03 00 77
```

### 10.2 板端状态码

| 状态 | 含义 | 排查方向 |
|---|---|---|
| `00 OK` | 已接受 | 运动是否完成仍须看反馈 |
| `01 BAD_LEN` | 载荷长度不对 | 检查协议版本、是否多发换行或把整帧当载荷 |
| `02 RANGE` | 范围或前置条件错误 | 检查细分限速、最终相对目标、外部模式零点；相对角度用错模式也可能返回此码 |
| `03 UNKNOWN_CMD` | 未知命令 | 检查是否使用旧版 `0x13` 或错误命令号 |
| `04 BAD_MODE` | 运动模式不匹配 | 先 Query，速度、步数和角度分别对应不同模式 |
| `05 BUSY` | 暂时忙 | 检查 Flash 写入间隔，读回状态，不要连续烧写 |
| `06 DENIED` | 无权限 | 检查 Debug 限制、指令模式和离线程序 |
| `07 DEVICE_ERROR` | 设备操作失败 | 检查驱动芯片通信、供电及设备状态，停止重复发送 |

**没有回包不等于收到错误码。** 依次排查：

1. UART 完全无响应：先发 Ping。检查 OFF/OFF、交叉接线、公共地、3.3 V TTL、115200 8N1、是否使用外部 RX/TX、是否被其他接收任务抢走数据。CRC 错帧会被丢弃。
2. CAN 完全无响应：确认 OFF/ON、节点号、标准数据帧、Classic 500 kbit/s、主控收发器、终端电阻和响应 ID。检查是否进了静默/回环模式。
3. Ping 通而长包不通：看末包 DLC、分包顺序、接收 FIFO 溢出、TX 队列空位、30 ms 间隔和 CRC。先关数据流，再只做一次 Query。
4. 有 ACK 但不动：查使能、模式、指令状态、温度、目标与误差；停止外部周期发送任务，断电检查相线和磁铁。不要靠不断重发使能或加大电流排错。
5. 数据流偶尔停顿：检查是否有另一个端口接管了流，以及是否频繁请求完整 Query。若要观察连续数据，优先只保留一条流。
6. 看到 `Step42Motor_InitCan` 或 `Step42_BuildTrackInput` 等旧接口：检查是否误用了其他目录的旧 SDK，确保 `.c` 和 `.h` 均来自当前目录。

### 10.3 在电脑上做协议自检

在完整仓库的 `firmware/SDK` 目录运行（需要 GCC；不需要接板）。测试使用固件的真实字节解析和回包构造函数，`tests/host/main.h` 仅用于替代电脑上没有的 HAL。不要在应用工程加入此目录。

```sh
gcc -std=c99 -Wall -Wextra -Werror -I. -Itests/host -I../STM32G431CBT6_test/Src tests/host/test_protocol.c step42_protocol.c step42_can_transport.c step42_stm32_hal.c ../STM32G431CBT6_test/Src/Step42SlaveProtocol.c -o st42_check
```

Windows PowerShell 执行 `.\st42_check.exe`，Linux 执行 `./st42_check`。应打印 `OK: v20 framing...`。覆盖协议帧、坏 CRC、CAN 分包重组、模拟 UART、状态与遥测解码。**不替代实机测试**：交付前仍应在各自硬件上验证 Ping、Query、小角度、停止、回读及断线处理。

更多字段见[协议说明](../STM32G431CBT6_test/UART_PROTOCOL.md)和[固件命令处理](../STM32G431CBT6_test/Src/Step42Comms.c)。
