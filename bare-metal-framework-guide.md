# STM32 裸机分层与非阻塞调度框架

这是一套面向 STM32CubeMX + HAL 裸机工程的轻量框架。它使用 `while (1)` 主循环和基于系统 tick 的协作式周期调度，不依赖 RTOS，也不要求动态内存。

文档的目标是让读者可以把这套目录、职责和调度方式移植到自己的 CubeMX 工程中。

## 1. 最终目录结构

```text
Project/
├── Core/                       # CubeMX 生成代码
│   ├── Inc/
│   └── Src/
├── User/                      # 用户维护的全部业务代码
│   ├── BSP/                   # 板级资源封装
│   ├── Device/                # 具体设备和设备协议
│   ├── Component/             # 通用、可复用、与业务无关的组件
│   ├── Module/                # 完整业务能力
│   └── Task/                  # 周期任务和调度器
│       ├── scheduler.c
│       ├── scheduler.h
│       ├── led_task.c
│       ├── led_task.h
│       └── ...
├── Docs/                      # 接线图、设计说明和测试记录
├── README.md
└── .gitignore
```

裸机工程不单独设置 `App/` 目录，也不额外增加 `user_app.c/.h`。`main.c` 保留在 CubeMX 的 `Core/Src` 中，负责硬件初始化、用户模块初始化和主循环入口。业务逻辑不写入 `main.c`。

## 2. 分层职责和依赖方向

各层只依赖比自己更底层的层，依赖方向固定为：

```text
main.c
  ↓
Task
  ↓
Module
  ↓
Component / Device
  ↓
BSP
  ↓
HAL / CMSIS
```

### Core

`Core/` 是 CubeMX 生成区域，包含启动文件、HAL 初始化、外设句柄和中断入口。重新生成 CubeMX 代码时，应尽量不修改生成区之外的内容。

### BSP

`BSP` 只封装板级资源，例如 GPIO、定时器、蜂鸣器、LED、系统 tick 和板载存储器。

示例：

```c
void BSP_LedSet(uint8_t on);
uint8_t BSP_KeyRead(void);
uint32_t BSP_TimeGetMs(void);
```

业务层不直接操作 `GPIO_TypeDef`、端口宏或 HAL 句柄。

系统 tick 的 BSP 封装可以非常薄：

```c
#include "main.h"

uint32_t BSP_TimeGetMs(void)
{
    return HAL_GetTick();
}
```

如果项目不使用 HAL 的 `HAL_GetTick()`，只需要替换这一层，调度器和上层任务不需要修改。

### Device

`Device` 负责具体器件和通信协议，例如 OLED、传感器、串口协议和外部 Flash。它可以调用 `BSP`，但不应该调用 `Module` 或 `Task`。

### Component

`Component` 提供与具体业务无关的通用能力，例如按键消抖、环形缓冲区、限幅器、滤波器和协议解析器。通用组件应尽量不依赖 `BSP` 和 `Device`。

### Module

`Module` 把一个完整业务能力封装起来，例如 LED 状态管理、菜单、参数管理和显示内容组织。Module 可以组合 Component、Device 和 BSP，但不负责决定自身多久执行一次。

### Task

`Task` 负责周期调度、消息路由和调用顺序。Task 调用 Module 的非阻塞处理函数，不把具体业务算法堆在调度器里。

框架明确采用“Task 薄封装、Module 内部状态机”的结构：

```text
scheduler.c
    ↓  到期调用
xxx_task.c
    ↓  只转发一次调用
xxx_module.c
    ↓  保存状态并推进业务流程
Device / Component / BSP
```

Task 不保存 OLED 刷新状态、菜单状态或通信协议状态。需要跨多次调用保存的业务状态，放在对应 Module 的内部；这样调度顺序和业务流程不会混在一起。

## 3. `main.c` 只负责启动编排

典型的 `main.c` 结构如下：

```c
int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_USART1_UART_Init();
    MX_I2C1_Init();

    BSP_Init();
    Device_Init();
    Component_Init();
    Module_Init();
    scheduler_init();

    while (1)
    {
        scheduler_run();
    }
}
```

初始化函数不是每个工程都必须全部存在。没有统一初始化动作的层可以省略对应函数，但初始化顺序应保持从底层到上层：

```text
HAL/CubeMX 外设初始化
    → BSP
    → Device / Component
    → Module
    → scheduler
```

`main.c` 可以调用初始化函数和调度入口，但不能放置按键判断、菜单状态切换、OLED 刷新条件等业务逻辑。

## 4. 调度器的使用方式

调度器采用集中任务表。接入一个新任务时，只需：

1. 创建任务自己的 `xxx_task.c/.h`
2. 在 `scheduler.c` 中包含任务头文件
3. 在任务表中增加一行

### 4.1 `scheduler.h`

头文件只暴露主循环需要的两个接口，不包含任何具体任务头文件，也不包含聚合头文件，避免循环依赖。

```c
#ifndef SCHEDULER_H
#define SCHEDULER_H

void scheduler_init(void);
void scheduler_run(void);

#endif
```

### 4.2 `scheduler.c`

下面是推荐的基础实现。任务表的字段依次为：任务函数、执行周期和上次执行时刻。表项顺序就是同一轮中任务的执行顺序。

```c
#include "scheduler.h"

#include "key_task.h"
#include "led_task.h"
#include "display_task.h"

#include "bsp_time.h"

#include <stddef.h>
#include <stdint.h>

typedef struct
{
    void (*handler)(void);
    uint32_t period_ms;
    uint32_t last_run_ms;
} scheduler_task_t;

/* 任务表字段为任务函数、执行周期和上次执行时刻
 * 表项顺序决定同一轮中的任务执行顺序
 */
static scheduler_task_t scheduler_tasks[] =
{
    {key_task_run,     5U,  0U},
    {led_task_run,     10U, 0U},
    {display_task_run, 20U, 0U},
};

static const size_t scheduler_task_count =
    sizeof(scheduler_tasks) / sizeof(scheduler_tasks[0]);

void scheduler_init(void)
{
    uint32_t now_ms = BSP_TimeGetMs();

    for (size_t i = 0U; i < scheduler_task_count; ++i)
    {
        scheduler_tasks[i].last_run_ms = now_ms;
    }
}

void scheduler_run(void)
{
    uint32_t now_ms = BSP_TimeGetMs();

    for (size_t i = 0U; i < scheduler_task_count; ++i)
    {
        scheduler_task_t *task = &scheduler_tasks[i];

        if ((uint32_t)(now_ms - task->last_run_ms) < task->period_ms)
        {
            continue;
        }

        task->last_run_ms = now_ms;
        task->handler();
    }
}
```

代码使用无符号减法判断时间间隔，因此可以正确处理 `uint32_t` tick 回绕。每次进入 `scheduler_run()` 只读取一次时间，避免同一轮任务使用不同的时间基准。

任务表中的 `period_ms` 必须大于 `0U`。当前版本不提供运行时增删任务，任务数量和任务顺序在编译期由表格确定。

如果希望所有任务在调度器初始化后立即执行一次，可以把初始化赋值改为：

```c
scheduler_tasks[i].last_run_ms = now_ms - scheduler_tasks[i].period_ms;
```

默认版本表示“初始化后等待一个完整周期再执行”。整个工程应统一选择一种策略。

### 4.3 新增一个任务

任务头文件只暴露调度器需要调用的处理函数：

```c
#ifndef LED_TASK_H
#define LED_TASK_H

void led_task_run(void);

#endif
```

任务实现只做一次快速、非阻塞的处理：

```c
#include "led_task.h"

#include "module_led.h"

void led_task_run(void)
{
    Module_LedProcess();
}
```

接入调度器时，在 `scheduler.c` 增加头文件和表项：

```c
#include "communication_task.h"
```

```c
static scheduler_task_t scheduler_tasks[] =
{
    {key_task_run,           5U,  0U},
    {led_task_run,           10U, 0U},
    {display_task_run,       20U, 0U},
    {communication_task_run, 2U,  0U},
};
```

不需要修改 `scheduler.h`，也不需要在 `main.c` 中单独调用新任务。

## 5. Task 保持薄封装

Task 文件只负责把调度器的调用转发给 Module，不实现具体业务流程：

```c
#include "display_task.h"

#include "display_module.h"

void display_task_run(void)
{
    DisplayModule_Process();
}
```

这样调度器只需要知道 `display_task_run()`，而不需要知道 OLED 有多少个状态。

## 6. Module 内部实现非阻塞状态机

当一个业务流程需要跨多次调用等待硬件或等待事件时，把状态机放到对应 Module 中。每次 `DisplayModule_Process()` 只执行当前状态的一小步，然后立即返回。

```c
#include "display_module.h"

#include "oled_device.h"

typedef enum
{
    DISPLAY_STATE_START,
    DISPLAY_STATE_WAIT_READY,
    DISPLAY_STATE_WRITE,
} DisplayState_t;

static DisplayState_t s_display_state = DISPLAY_STATE_START;

static void DisplayModule_Start(void)
{
    OLED_Start();
    s_display_state = DISPLAY_STATE_WAIT_READY;
}

static void DisplayModule_WaitReady(void)
{
    if (OLED_IsReady())
    {
        s_display_state = DISPLAY_STATE_WRITE;
    }
}

static void DisplayModule_Write(void)
{
    OLED_WriteBuffer();
    s_display_state = DISPLAY_STATE_START;
}

void DisplayModule_Init(void)
{
    s_display_state = DISPLAY_STATE_START;
}

void DisplayModule_Process(void)
{
    switch (s_display_state)
    {
        case DISPLAY_STATE_START:
            DisplayModule_Start();
            break;

        case DISPLAY_STATE_WAIT_READY:
            DisplayModule_WaitReady();
            break;

        case DISPLAY_STATE_WRITE:
            DisplayModule_Write();
            break;

        default:
            s_display_state = DISPLAY_STATE_START;
            break;
    }
}
```

状态机的可读性来自三个约束：状态名称表达业务阶段、每个状态有独立处理函数、状态变量只属于对应 Module。Task 层不应该出现上面这些 `DISPLAY_STATE_*` 符号。

## 7. 简单任务不需要状态机

如果任务只执行一个短小的周期动作，可以直接在 Module 中判断时间并返回，不需要为了形式增加状态枚举：

```c
#include "led_module.h"

#include "bsp_led.h"
#include "bsp_time.h"

void LedModule_Process(void)
{
    static uint8_t led_state;
    static uint32_t last_tick;
    uint32_t now_tick = BSP_TimeGetMs();

    if ((uint32_t)(now_tick - last_tick) < 500U)
    {
        return;
    }

    last_tick = now_tick;
    led_state = (uint8_t)!led_state;
    BSP_LedSet(led_state);
}
```

每次调用都必须在有限时间内返回。以下操作不应放在周期任务中长期阻塞：

- `HAL_Delay()`
- 等待标志位的死循环
- 无限等待串口、I2C、SPI 或 DMA 完成
- 一次性刷新大量显示数据
- 在任务中执行 Flash 擦写

需要耗时的流程应拆分为状态机、分段处理或中断/DMA 通知。状态机放在 Module，Task 只保留调度入口。

## 8. 中断和任务之间的边界

中断服务函数只做快速动作：

- 读取必要的硬件数据
- 写入环形缓冲区
- 设置事件标志
- 通知主循环

协议解析、数据转换、菜单处理和业务决策放到 `Task` 或 `Module` 中完成。中断与任务共享的数据应使用 `volatile`、原子操作、最小临界区或其他明确的同步方式。

## 9. 任务周期和执行顺序

周期是任务的最小调用间隔，不是任务可以占用的时间。任务表可以按以下方式组织：

```text
输入采集       1~5 ms
通信处理       1~10 ms
控制和状态机   5~20 ms
显示刷新       20~100 ms
低频维护       100 ms 以上
```

同一轮中多个任务同时到期时，调度器按任务表从上到下调用。因此：

- 对延迟敏感的输入和通信任务放在前面
- 依赖输入结果的 Module 任务放在后面
- 显示、日志等低优先级任务放在后面
- 所有任务的最坏执行时间之和必须小于系统可接受的循环延迟

调度器是协作式的，不会抢占正在运行的任务。即使任务周期设置为 `1 ms`，任务本身也不能执行几十毫秒的阻塞操作。

## 10. 从现有工程移植的步骤

### 第一步：建立用户目录

在工程根目录创建 `User/`，并建立 `BSP`、`Device`、`Component`、`Module` 和 `Task` 子目录。

### 第二步：移动或归类代码

- GPIO、定时器、系统 tick 等板级代码放入 `BSP`
- OLED、传感器、串口协议等具体设备代码放入 `Device`
- 环形缓冲区、按键消抖、滤波器等通用代码放入 `Component`
- LED、菜单、参数管理等完整业务代码放入 `Module`
- 周期入口函数和 `scheduler.c/.h` 放入 `Task`

### 第三步：拆除聚合头文件依赖

不要再使用一个包含所有模块的 `bsp_system.h` 作为公共头文件。每个 `.c` 文件只包含自己直接使用的头文件，例如：

```c
#include "key_task.h"
#include "module_key.h"
#include "component_debounce.h"
```

这样可以避免循环包含、隐藏依赖和头文件污染。

### 第四步：统一任务入口

为每个需要周期执行的业务提供一个 `xxx_task_run(void)` 函数。这个函数只做一次非阻塞处理，然后在 `scheduler.c` 的任务表中增加一项。

### 第五步：修改 `main.c`

保留 CubeMX 生成的初始化代码，在 `USER CODE` 区域加入用户层初始化和调度器入口：

```c
/* USER CODE BEGIN 2 */
BSP_Init();
Device_Init();
Module_Init();
scheduler_init();
/* USER CODE END 2 */

while (1)
{
    scheduler_run();
}
```

### 第六步：配置工程文件

把 `User/**` 下的 `.c` 文件加入 IDE 工程，并把以下目录加入 C 编译器头文件搜索路径：

```text
User/BSP
User/Device
User/Component
User/Module
User/Task
```

如果使用 CMake，则把这些目录加入 `target_include_directories()`，把用户源文件加入目标的源文件列表。

## 11. 移植验收检查表

- [x] `main.c` 只负责初始化编排和调用 `scheduler_run()`
- [x] 没有保留职责重复的 `App/` 和 `user_app.c/.h`
- [x] `User/` 下的层次依赖方向没有反向引用
- [x] `scheduler.h` 没有包含具体任务头文件或聚合头文件
- [x] 新任务可以通过“头文件 + 任务表一行”接入
- [x] Task 文件只保留调度入口到 Module 的转发调用
- [x] 跨多次调用保存的业务状态位于对应 Module 内部
- [x] 多步骤异步流程由 Module 内部状态机推进
- [x] 简单周期动作没有为了形式增加不必要的状态机
- [x] 调度器使用无符号时间差判断 tick 间隔
- [x] 每轮调度只读取一次系统时间
- [x] 所有任务函数都能快速返回
- [x] 任务中没有 `HAL_Delay()` 或无限等待循环
- [x] 中断没有执行复杂协议和业务逻辑
- [x] CubeMX 生成代码之外的修改都位于用户代码区域或 `User/` 目录
- [x] 任务表中的周期、函数名和实际行为一致

## 12. 设计结论

这套框架的核心不是把裸机伪装成 RTOS，而是把职责固定下来：

```text
main.c       负责启动
Task         负责何时调用
Module       负责业务做什么
Component    负责通用算法
Device       负责设备协议
BSP          负责板级资源
HAL          负责底层硬件抽象
```

调度器使用集中任务表，保持移植时的可读性。任务表采用“任务函数、周期、上次运行时间”三个字段，适合当前规模的静态裸机工程；如果以后需要动态启停、首次延时、任务优先级或执行超时统计，应先单独评估任务控制块设计，再扩展接口。
