# STM32 用户代码说明

本目录参照 `plane_hanger/User` 的分层方式组织手写 STM32 代码，并将原 `Task` 目录放入 `core/`、改名为 `System`。目前分为 `core/System`、`core/APP`、`core/BSP`、`core/HAL`、`core/Alg`。继续使用原来的 C 语言和 `.c/.h`，没有为了目录统一改成 C++。

本次整理以拆分文件、明确函数归属和接入编译为目标，保留现有参数、协议、任务运行顺序、控制公式和保护条件。Web 页面和功能保持原样，仅更新参数头路径和构建标识的源码扫描目录，使它们直接对应整理后的文件。

## 1. 各层放什么

| 目录 | 职责 | 什么时候来这里找代码 |
| --- | --- | --- |
| `core/System/` | 应用启动、周期调度、HAL 回调转发 | 找系统启动顺序、每轮任务执行顺序、串口中断入口 |
| `core/APP/Flight/` | 飞行业务和状态机 | 找解锁、模式切换、航点任务、视觉任务、保护和遥测 |
| `core/APP/Config/` | 参数结构、校验、默认值入口和 RTOS 配置 | 找参数字段、合法范围、默认参数和 RTOS 开关 |
| `core/APP/Logger/` | 日志记录和数据导出格式 | 找 SD 卡 CSV、相机原始记录、MAVLink 内存及 Flash 日志 |
| `core/BSP/Camera/` | MaixCAM 通信协议 | 找 USART2 接收、XYZ 解析、CRC、相机对时 |
| `core/BSP/MAVLink/` | MAVLink 协议编解码 | 找帧解析、封包、CRC、消息解码 |
| `core/HAL/UART/` | UART8 DMA 传输和环形接收工具 | 找发送队列、接收游标、超时、断流和恢复 |
| `core/HAL/Flash/` | 芯片 Flash 操作适配 | 找 H743 Flash 读写、擦除及硬件日志接口 |
| `core/HAL/SD/` | SD 卡块设备适配 | 找 FatFs 扇区读写、卡状态和超时 |
| `core/Alg/Navigation/` | 导航数据、对时、历史插值和坐标计算 | 找姿态/位置历史、时钟偏移、安装参数及向量旋转 |
| `core/Alg/Vision/` | 视觉控制计算 | 找接近速度计算、图像误差和偏航计算 |

`BSP` 在本工程中表示对接具体外部设备的协议层；`HAL` 放本工程对 STM32 硬件接口的封装，ST 官方 HAL 驱动仍在根目录 `Drivers/`。

## 2. 任务入口与回调

| 文件 | 主要函数 | 作用 |
| --- | --- | --- |
| `core/System/flight_task.h` | `flight_task_init()`、`flight_task_start()` | 提供给 `main.c` 的应用启动接口 |
| `core/System/flight_task.c` | `flight_task_init()` | 按原顺序初始化相机接收、TIM5 传输时钟、飞行状态、Flash 日志和 UART8 接收 |
| 同上 | `flight_task_start()` | 通过原有 `board_log_start()` 创建飞行、SD 日志任务并启动调度器 |
| 同上 | `flight_loop()`，文件私有 | 串起相机接收、UART8 收发、飞行状态机、100 ms 遥测发布和 Flash 日志轮询 |
| `core/System/Callback.c` | `HAL_UARTEx_RxEventCallback()` | 将相机 ReceiveToIdle DMA 事件转发给 `vision_uart_rx_event()` |
| 同上 | `HAL_UART_RxHalfCpltCallback()`、`HAL_UART_RxCpltCallback()` | 将 UART8 DMA 半满、全满事件交给传输模块 |
| 同上 | `HAL_UART_TxCpltCallback()`、两个 Abort 完成回调 | 转发 UART8 发送完成和 DMA 中止完成事件 |
| 同上 | `HAL_UART_ErrorCallback()` | 按 UART8 / 其他串口分发给 PX4 / 相机错误处理接口 |

回调负责报告事件。消息解析、飞行决策、DMA 队列回收和恢复继续在原有任务上下文中执行。

## 3. 飞行应用：原 `flight_app.c` 拆到了哪里

这些文件共用同一个 `FlightApp` 状态对象，没有另建第二套飞行状态。

| 文件 | 主要函数或内容 | 作用 |
| --- | --- | --- |
| `core/APP/Flight/flight_app.h` | `FlightApp`、`FlightSend`、应用公开函数 | 飞行模块对外接口及状态结构 |
| `core/APP/Flight/flight_app.c` | `flight_init()`、`flight_tick()` | 初始化、周期任务状态机及原有轨迹推进流程 |
| `core/APP/Flight/flight_config.c` | `flight_config_load()`、`g_flight_config` 等 | 读取完整参数事务、校验和更新配置；管理参数序号、继续任务请求和构建标识变量 |
| `core/APP/Flight/flight_route.c` | `flight_route_waypoint()`、`flight_route_is_flythrough()` | 获取航点坐标、判断航点通过动作 |
| 同上 | `flight_route_pass_speed()`、`flight_route_advance()` | 计算原有通过速度约束和推进航点索引 |
| `core/APP/Flight/flight_vision.c` | `flight_vision_raw_ready()`、`flight_vision_accept_raw()` | 检查视觉数据有效性和任务门控，将接收到的 FRD 目标转换并记录到当前任务 |
| 同上 | `flight_vision_yaw_command()`、`flight_vision_hold()` | 生成偏航控制输入，执行原有保护暂停时的保持处理 |
| `core/APP/Flight/flight_rx.c` | `flight_receive()` | 消费通过校验的 PX4 消息，更新心跳、位置、姿态、测距、ACK、对时等状态 |
| 同上 | `flight_receive_gap()` | 接收断流后清理解析器和过期状态，保留原有任务终止条件 |
| `core/APP/Flight/flight_commands.c` | `flight_send_message()`、`flight_send_command()` | 打包 MAVLink 消息和 COMMAND_LONG |
| 同上 | `flight_navigation_service()`、`flight_request_attitude()` | 请求数据流、发送 PX4 对时及姿态订阅 |
| 同上 | `flight_send_setpoint()` | 将现有位置/速度/加速度/偏航输出编码为 PX4 设定值 |
| `core/APP/Flight/flight_safety.c` | `flight_takeoff_begin()`、`flight_takeoff_update()` | 维护起飞确认和起飞阶段状态 |
| 同上 | `flight_safety_ground()`、`flight_safety_monitor()`、`flight_safety_stop()` | 记录地面参考，检查定位/姿态/测距/高度一致性，处理原有故障终止状态 |
| `core/APP/Flight/flight_status.c` | `flight_publish_telemetry()`、遥测全局变量 | 发布飞行状态、保护状态和导航日志快照 |
| `core/APP/Flight/flight_telemetry.h` | `FlightTelemetry` | 原有遥测内存布局 |
| `core/APP/Flight/flight_internal.h` | 内部模块函数声明、阶段常量、`flight_data_fresh()` | 只供上述实现文件互相调用；其他模块使用 `flight_app.h` |

模块内部共享函数统一使用 `flight_` 前缀；仅在单个文件使用的辅助函数继续保持 `static`。

新增的视觉高度估计和到达预测见 [HEIGHT_TRACKING.md](core/Alg/Vision/HEIGHT_TRACKING.md)，实现位于 `core/Alg/Vision/vision_height.c/.h`。

## 4. 参数文件

| 文件 | 作用 |
| --- | --- |
| `core/APP/Config/flight_config.h` | `FlightConfig`、`FlightWaypoint`、航点动作定义和参数 ABI |
| `core/APP/Config/flight_config_validation.h` | 原有 `flight_config_valid()` 参数合法性校验 |
| `core/APP/Config/flight_config_generated.h` | 默认参数实际文件，由现有 Web 工具在保存参数时直接更新 |
| `core/APP/Config/flight_build_id.h` | 主机测试或非 CMake 编译使用的构建标识后备值 |
| `core/APP/Config/FreeRTOSConfig.h` | 原有 RTOS 时钟、优先级、栈和静态内存配置 |

**参数直接对应：** `web/server.py` 的 `HEADER_PATH` 已改为 `user_jhh/core/APP/Config/flight_config_generated.h`。这个文件保留了原有参数内容，Web 保存参数直接更新它，固件也直接包含它。旧目录不保留重复参数头或转发头。

正式固件使用 `build/<配置>/generated/flight_build_id.h`，CMake 会将它的搜索顺序放在后备头之前。

倾角保护参数为 `safety_tilt_limit_deg`，在 Web“飞行参数 → 姿态保护 → 倾角保护上限”设置，范围 5～90°，默认 34.77°。判断位于 `core/APP/Flight/flight_safety.c` 的 `safety_attitude_ok()`：比较 `cos(roll)*cos(pitch)` 与设定角度的余弦，表示相对竖直的总倾角，不是单独的前倾角。原常量 `0.8214` 对应约 34.7748°，原注释中的 25°不准确。姿态数据 500ms 过期保护仍独立有效。

新增参数后 `FlightConfig` ABI 为 16；Web 拒绝向旧 ABI 14/15 固件写入，需重启 Web 服务并更新固件后应用新参数。原有加速度、速度和航点设置保留。

航点巡航和视觉接近使用独立的升降速度上限：

| Web 参数 | 字段 | 生效阶段 |
| --- | --- | --- |
| 航点巡航升降速度 | `climb_rate_m_s` | 起飞和普通航点高度轨迹 |
| 目标接近升降速度 | `vision_climb_rate_m_s` | 相机目标接近的独立竖直预测控制 |

两项范围均为 0.1～20 m/s，分别限制各自阶段的上升/下降指令。旧配置首次加载时，新目标接近速度沿用原 `climb_rate_m_s`；迁移之后可单独修改并保存，不再相互覆盖。竖直加速度仍共用原 `climb_accel_m_s2`，本次未拆分加速度。制动仍按原加速度处理，完成后的纯位置保持由 PX4 执行。这些参数是指令上限，实际响应仍需实测确认。

## 5. 通信、硬件接口与算法

除下面特别说明的文件外，`.c` 是实现，配套 `.h` 是对外接口。

| 文件 | 主要函数 | 作用 |
| --- | --- | --- |
| `core/BSP/Camera/vision_uart_rx.c/.h` | `vision_uart_rx_init()`、`vision_uart_rx_service()` | USART2 相机接收初始化、数据消费、XYZ/扩展字段解析、CRC 与相机对时 |
| 同上 | `vision_uart_rx_event()`、`vision_uart_rx_error()` | 接收回调和错误回调的设备侧处理 |
| 同上 | `vision_uart_rx_pose()`、`vision_uart_rx_forget()`、`vision_uart_rx_log_pose()` | 获取当前目标、清理门控前数据、提供日志快照 |
| `core/BSP/MAVLink/mavlink_min.c/.h` | `mav_parser_init()`、`mav_parse_byte()`、`mav_pack_v1/v2()` | MAVLink 帧解析、校验和封包 |
| `core/BSP/MAVLink/mavlink_decode.h` | `mav_decode_native()`、`mav_decode_odometry()` | 已校验消息到官方生成消息结构的转换接口；实现在 `mavlink_min.c` |
| `core/HAL/UART/px4_uart.c/.h` | `px4_uart_clock_init()`、`px4_uart_init()` | TIM5 传输时钟与 UART8 DMA 接收初始化 |
| 同上 | `px4_uart_before_tick()`、`px4_uart_can_tick()`、`px4_uart_after_tick()` | 在飞行状态机调用前后处理接收、错误恢复、任务终止时的队列清理和发送服务 |
| 同上 | `px4_uart_send()`、`px4_uart_invalidate()`、`px4_uart_error_code()` | 有界发送队列、主动标记断流、汇总 UART 错误 |
| `core/HAL/UART/uart_rx_ring.h` | `uart_rx_progress_event()`、`uart_rx_snapshot_position()`、`uart_rx_pending()` 等 | 不依赖硬件寄存器的 DMA 环形接收进度、游标和时间检查工具 |
| `core/HAL/Flash/mavlink_flash_hal.c/.h` | `mavflash_hardware_init()`、`mavflash_hardware_poll()` | H743 Flash 操作适配、擦除许可检查和日志轮询 |
| `core/HAL/SD/sd_disk.c` | `disk_initialize()`、`disk_read()`、`disk_write()`、`disk_ioctl()` | FatFs 块设备接口；函数声明使用原有 FatFs 的 `diskio.h` |
| `core/Alg/Navigation/nav_fusion.c/.h` | `nav_now_ns()`、`nav_sync_begin/finish()`、`nav_clock_valid()` | 扩展单调时间、时钟同步及有效性检查 |
| 同上 | `nav_attitude()`、`nav_position()`、`nav_gyro()`、`nav_fuse()`、`nav_rotate()` | 导航历史、诊断、插值和向量变换工具；实际调用关系沿用当前实现 |
| `core/Alg/Vision/vision_approach.c/.h` | `vision_approach_target()`、`vision_approach_step()` | 原有视觉目标接收和接近速度计算 |
| `core/Alg/Vision/vision_servo.c/.h` | `vision_servo_step()`、`vision_servo_yaw_step()` | 原有图像误差控制和偏航计算 |

## 6. 日志文件

| 文件 | 主要函数 | 作用 |
| --- | --- | --- |
| `core/APP/Logger/board_log.c/.h` | `board_log_start()`、`board_log_tick()` | 创建原有 RTOS 任务、转发调度器节拍；调度器的静态内存钩子仍在此文件 |
| 同上 | `board_log_camera_rx()`、文件私有 `logger()` | 相机原始数据缓冲、SD CSV 记录、RTC 时间、文件列表/读取/清理请求 |
| `core/APP/Logger/mavlink_log.c/.h` | `mavlog_init()`、`mavlog_byte()`、`mavlog_parsed()`、`mavlog_gap()`、`mavlog_flush()` | MAVLink 原始字节、解析消息与断流记录的内存日志 |
| `core/APP/Logger/mavlink_flash.c/.h` | `mavflash_init()`、`mavflash_command()`、`mavflash_service()`、`mavflash_stop()` | 不依赖具体芯片读写实现的 Flash 日志格式和记录状态机 |
| `core/APP/Logger/nav_log.c/.h` | `nav_log_columns()`、`nav_log_csv()` | 导航诊断快照结构、CSV 表头和序列化 |

## 7. `main.c` 与其他目录的边界

`Core/Src/main.c` 保留 CubeMX 生成的 MPU、HAL、时钟、GPIO、DMA、USART2、UART8 初始化。用户代码区只装配应用：

```c
/* 已完成 MX_GPIO_Init / MX_DMA_Init / 串口初始化之后 */
flight_task_init();
flight_task_start();
```

`Core/` 中其他 CubeMX 外设、启动、中断和系统文件，`Drivers/` 和 `ThirdParty/` 中的官方驱动/第三方库继续保留原位置。`stm32h7xx_it.c` 处理芯片中断向量，`core/System/Callback.c` 处理 HAL 回调，两者职责不同。

常见修改位置：

| 要做的事 | 优先查看 |
| --- | --- |
| 修改飞行阶段和任务执行流程 | `core/APP/Flight/flight_app.c` |
| 修改航点读取、通过条件或通过速度约束 | `core/APP/Flight/flight_route.c` |
| 修改视觉数据接收条件和目标坐标处理 | `core/APP/Flight/flight_vision.c` |
| 查看视觉接近控制计算 | `core/Alg/Vision/vision_approach.c` |
| 查看图像偏航计算 | `core/Alg/Vision/vision_servo.c` |
| 增加 PX4 消息接收处理 | `core/APP/Flight/flight_rx.c` |
| 增加 MAVLink 指令发送 | `core/APP/Flight/flight_commands.c` |
| 查看飞行保护 | `core/APP/Flight/flight_safety.c` |
| 查看相机 UART 协议或收包错误 | `core/BSP/Camera/vision_uart_rx.c` |
| 查看 UART8 传输或 DMA 问题 | `core/HAL/UART/px4_uart.c` |
| 增加日志字段 | `flight_status.c`、`flight_telemetry.h` 或 `nav_log.h/.c`，以及 `board_log.c` 中对应序列化；需要注意既有布局兼容性 |

## 8. 编译接入与验证

| 文件 | 作用 |
| --- | --- |
| `CMakeLists.txt` | 将本目录各 STM32 模块加入根工程编译 |
| `sources.cmake` | 统一维护飞行应用源文件清单和头文件搜索目录，供固件和现有主机测试共用 |
| 根目录 `web/build_id.py` | 原有构建工具增加 `user_jhh` 扫描目录，把迁移后的源码、头文件和 CMake 纳入固件标识；输出路径保持原样 |

新增源文件后在本目录 `CMakeLists.txt` 显式登记；如果是需要主机测试一起编译的飞行模块，放入 `sources.cmake` 的 `AIR_CTRL_FLIGHT_SOURCES`。新增头文件目录时更新 `AIR_CTRL_USER_INCLUDE_DIRS`。源码旁边直接放配套头文件，无需再维护一套重复的 `Inc/Src`。

在工程根目录执行：

```bash
cmake --preset Debug
cmake --build --preset Debug
cmake -S tests -B build/host-tests
cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure
```

整理前已保存源码、现有未提交修改和 Git 状态，位置为 `backups/user_jhh_reorganize_20261201_073635/`。

验证记录：固件 Debug 编译通过；现有 5 项主机测试中 3 项通过，`navigation`、`vision_approach` 在整理前后均于相同断言失败（导航：`test_navigation.c:364`，实际 `2.25`、期望 `1`；视觉：`test_vision_approach.c:39` 横向反馈断言）。这些原有失败未在本次目录整理中修改。编译产物不代表实机验证，本次未烧录、未连接或启动设备。

## 最新高度链路升级（参数 ABI 22）

阶段一/三的现行实现、参数与 CSV 13 字段见 [HEIGHT_TRACKING.md](core/Alg/Vision/HEIGHT_TRACKING.md)。此说明覆盖上文较早版本的高度采用与限幅描述：新高度经多帧确认，定高后保存基准，接近竖直运动继续独立限幅，末端冻结最后确认高度。相机 FRD 兼容保留，新增原始 CV 入口只补偿一次外参。Web 对应参数已同步，新旧参数原值保留。
