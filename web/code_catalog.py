"""Read-only descriptions and a live directory tree for user_jhh."""
from __future__ import annotations

import re
from pathlib import Path


FOLDERS = {
    "": ("STM32 用户代码", "手写 STM32 代码的入口。按系统调度、应用任务、设备协议、硬件接口和算法组织。"),
    "core": ("核心模块", "展开下面的目录，查看各层职责及对应文件。"),
    "core/System": ("系统启动与调度", "负责应用初始化、任务循环和 HAL 回调转发，把各模块按运行顺序连接起来。"),
    "core/APP": ("应用任务", "根据当前状态和配置执行飞行任务，管理参数、保护与日志。"),
    "core/APP/Flight": ("飞行任务", "飞行状态机、航点、视觉任务、PX4 消息处理、保护及遥测发布。"),
    "core/APP/Config": ("参数与系统配置", "定义参数结构、当前编译默认值、参数校验和 FreeRTOS 配置。"),
    "core/APP/Logger": ("日志记录", "管理 SD 卡、内存及 Flash 日志，以及导航诊断的 CSV 格式。"),
    "core/BSP": ("设备协议", "对接外部设备的数据格式：MaixCAM 相机协议与 PX4 使用的 MAVLink 协议。"),
    "core/BSP/Camera": ("MaixCAM 相机通信", "通过 USART2 接收相机目标，解析 XYZ、图像误差、CRC 和对时消息。"),
    "core/BSP/MAVLink": ("MAVLink 协议", "解析和封装 MAVLink 帧，为飞行应用提供校验后的消息。"),
    "core/HAL": ("硬件接口", "封装本工程使用的 UART DMA、Flash 和 SD 卡硬件操作。ST 官方驱动仍在 Drivers 目录。"),
    "core/HAL/UART": ("UART8 DMA 收发", "管理与 PX4 的有界发送队列、环形接收、超时检查和断流恢复。"),
    "core/HAL/Flash": ("Flash 硬件适配", "将日志读写请求转换成 STM32H743 的 Flash 编程、读取与擦除操作。"),
    "core/HAL/SD": ("SD 卡块设备", "为 FatFs 提供扇区读写、初始化和卡状态检查。"),
    "core/Alg": ("算法计算", "导航对时、历史插值、坐标变换，以及视觉接近、偏航和高度计算。"),
    "core/Alg/Navigation": ("导航与坐标计算", "保存姿态和位置历史，计算时钟偏移，按图像拍摄时刻重建目标坐标。"),
    "core/Alg/Vision": ("视觉控制计算", "处理视觉接近、横向纠偏、偏航和目标高度估计与竖直规划。"),
}

# Shared descriptions for source/header pairs; individual files override below.
MODULES = {
    "flight_task": ("飞行任务调度", "初始化相机、传输时钟、飞行状态和日志接口；循环处理通信、飞行状态机、遥测和日志。", ["main.c 调用初始化与启动接口。", "周期执行顺序在 flight_loop() 中集中组织。"]),
    "flight_app": ("飞行主流程", "根据当前状态执行解锁、Offboard、航点、悬停、视觉任务和降落等流程。", ["flight_init() 初始化飞行应用。", "flight_tick() 是周期状态机入口，调用其他飞行模块。"]),
    "flight_route": ("航点处理", "读取航点坐标，判断通过动作，计算通过速度约束并推进航点索引。", ["管理航点读取及通过判定。", "整体任务阶段仍由 flight_app.c 组织。"]),
    "flight_config": ("运行参数读取", "读取完整的参数更新事务，校验配置，将有效参数应用到当前飞行任务。", ["管理 g_flight_config 及更新序号。", "处理航点配置变化和继续任务请求。"]),
    "flight_vision": ("视觉任务衔接", "检查图像时效与任务门控，调用拍摄时刻坐标计算和高度估计，把有效目标交给接近算法。", ["连接相机数据、导航计算与视觉控制。", "处理视觉偏航输入和保护暂停时的保持。"]),
    "flight_rx": ("PX4 消息处理", "消费 MAVLink 消息，更新心跳、位置、速度、姿态、测距、命令应答及对时状态。", ["处理的是消息内容，实际 DMA 接收由 px4_uart.c 完成。", "断流时清理过期状态和解析器。"]),
    "flight_commands": ("PX4 指令发送", "组织命令、数据订阅、对时请求以及位置、速度、加速度和偏航设定值。", ["将应用输出编码为 MAVLink 消息。", "通过传入的发送接口交给 UART 传输层。"]),
    "flight_safety": ("起飞确认与保护", "维护起飞阶段状态，检查姿态、定位、测距与高度一致性，并处理故障终止。", ["记录地面参考与起飞确认状态。", "保护条件和故障处理集中在这个文件。"]),
    "flight_status": ("遥测与诊断发布", "汇总飞行、保护、视觉和导航诊断，生成供 Web、调试器和日志读取的快照。", ["flight_publish_telemetry() 是发布入口。", "通过共享快照向外提供当前状态。"]),
    "board_log": ("SD 卡日志管理", "记录飞行 CSV 与相机原始数据，处理时间、文件读取和清理请求；同时创建原有飞行与日志任务。", ["SD 文件系统操作在日志任务中执行。", "board_log_start() 创建任务并启动调度器。"]),
    "mavlink_log": ("MAVLink 内存日志", "将原始字节、解析消息和接收断流事件写入内存环形缓冲区。", ["区分原始接收记录与解析后的消息记录。", "对外发布可读取的日志进度。"]),
    "mavlink_flash": ("Flash 日志状态机", "管理 Flash 日志格式、记录状态、数据块、开始和停止请求。", ["通过 MavFlashIO 接口调用具体硬件。", "硬件操作由 mavlink_flash_hal.c 适配。"]),
    "nav_log": ("导航诊断 CSV", "定义导航诊断快照与 CSV 列，将诊断数据转换成日志行。", ["nav_log_columns() 提供表头。", "nav_log_csv() 输出诊断数据行。"]),
    "vision_uart_rx": ("相机串口协议", "通过 USART2 接收相机消息，解析 XYZ 与扩展字段，检查 CRC，处理对时并发布最新观测。", ["接收相机已经计算出的目标数据。", "提供当前观测、门控清理和日志快照接口。"]),
    "mavlink_min": ("MAVLink 编解码", "将串口字节解析为 MAVLink 消息，并将待发送消息封装成协议帧。", ["处理 MAVLink 1 / 2 帧和 CRC 校验。", "具体消息的飞行业务处理在 flight_rx.c 中。"]),
    "px4_uart": ("PX4 串口传输", "管理 UART8 DMA 收发、发送队列、传输时钟、超时、断流检测与恢复。", ["队列和 DMA 状态在传输模块中管理。", "任务在 flight_tick() 前后调用传输服务。"]),
    "mavlink_flash_hal": ("H743 Flash 适配", "提供实际 Flash 读取、编程、擦除及日志轮询接口，并检查擦除许可。", ["对接 STM32H743 Flash 硬件。", "将硬件操作提供给 Flash 日志状态机。"]),
    "nav_fusion": ("导航对时与坐标计算", "管理 STM32、PX4、相机的时间同步和姿态、位置历史，进行拍摄时刻插值与目标坐标变换。", ["将相机相对观测转换到本地导航坐标。", "同时提供时钟、历史样本和变换诊断。"]),
    "vision_approach": ("视觉接近计算", "管理接近、制动和完成状态，计算水平速度、横向纠偏、预计到达时间并调用高度规划。", ["水平与竖直指令分别按对应限制处理。", "接收到有效目标后更新接近状态。"]),
    "vision_height": ("目标高度估计与规划", "对视觉高度执行门控、多帧一致确认和末端锁定，并连续规划有界竖直参考。", ["保留高度估计，新的有效观测继续更新。", "记录速度、加速度及指令限制诊断。"]),
    "vision_servo": ("图像误差控制", "根据图像误差进行控制计算，提供独立的图像水平居中偏航计算。", ["图像误差控制与世界坐标目标处理分开。", "当前飞行模块调用偏航接口生成偏航输入。"]),
}

FILES = {
    "CMakeLists.txt": ("模块编译入口", "将 user_jhh 中的源文件加入固件编译。", ["新增源文件后，在这里登记对应编译项。"]),
    "sources.cmake": ("共享编译清单", "维护飞行源文件清单、独立算法源文件和头文件搜索目录，供固件与主机测试共用。", ["新增头文件目录时更新搜索目录。"]),
    "README.md": ("用户代码说明", "说明目录分层、文件职责、主要函数、编译方式及整理时的验证记录。", ["这是人工维护的说明文档；目录树根据磁盘上的实际文件读取。"]),
    "core/System/Callback.c": ("HAL 回调入口", "将相机接收、UART8 DMA 半满/全满、发送完成、中止完成和串口错误转发给对应模块。", ["回调报告事件，任务循环继续处理解析与业务。"]),
    "core/APP/Flight/flight_app.h": ("飞行状态与公开接口", "定义 FlightApp 状态结构、FlightSend 发送接口、保护诊断结构及飞行应用公开函数。", ["位置、速度、任务阶段、航点索引等状态在这里定义。"]),
    "core/APP/Flight/flight_internal.h": ("飞行模块内部接口", "声明飞行实现文件之间共享的函数、阶段常量、保护阈值和数据时效辅助函数。", ["飞行模块对外调用通常使用 flight_app.h。"]),
    "core/APP/Flight/flight_telemetry.h": ("飞行遥测格式", "定义对外发布的 FlightTelemetry 数据结构与版本。", ["Web 与日志读取依赖对应的数据布局。"]),
    "core/APP/Config/flight_config.h": ("参数结构定义", "定义 FlightConfig、FlightWaypoint、航点动作、参数 ABI 与共享参数变量。", ["定义有哪些参数及各字段类型。"]),
    "core/APP/Config/flight_config_generated.h": ("当前编译默认参数", "保存由 Web 配置生成的 FLIGHT_CONFIG_DEFAULTS，固件编译直接包含这个文件。", ["Web 保存配置时直接更新它。", "参数数值的定义与运行时应用分别由其他模块管理。"]),
    "core/APP/Config/flight_config_validation.h": ("参数合法性检查", "检查参数范围、有限数值和航点配置等条件。", ["不合法的参数不会作为完整有效配置应用。"]),
    "core/APP/Config/flight_build_id.h": ("构建标识后备值", "提供主机测试或非 CMake 编译时的构建标识后备定义。", ["正式固件优先使用 build 目录自动生成的同名头。"]),
    "core/APP/Config/FreeRTOSConfig.h": ("FreeRTOS 配置", "设置调度节拍、优先级、静态内存、栈溢出检查和中断优先级等 RTOS 选项。", []),
    "core/BSP/MAVLink/mavlink_decode.h": ("官方消息结构转换接口", "声明已校验消息到官方 MAVLink 数据结构的转换接口，实现在 mavlink_min.c 中。", []),
    "core/HAL/UART/uart_rx_ring.h": ("DMA 环形接收工具", "提供 DMA 进度、接收游标、待处理字节和时效检查的内联辅助函数。", []),
    "core/HAL/SD/sd_disk.c": ("FatFs 块设备接口", "实现 SD 卡初始化、状态检查、扇区读写及控制接口，让 FatFs 可以访问 SD 卡。", ["函数声明使用第三方 FatFs 的 diskio.h。"]),
    "core/Alg/Vision/HEIGHT_TRACKING.md": ("视觉高度方案说明", "记录目标高度估计、竖直预测、行为约定、CSV 诊断字段和验证范围。", []),
}

FUNCTIONS = {
    'ground_height_observe': '使用默认测距安装位置，将采样时刻的射线距离换算成机体离地高度并检查跳变。',
    'ground_height_observe_mounted': '将测距射线和实测安装平移按采样姿态投影到竖直方向，拒绝异常后写入高度历史。',
    'ground_height_at': '对测距高度历史插值或短时推算，供诊断与模型测试使用。',
    'vision_height_observe_filtered': '依次检查角速度、水平距离和基准门限，再用多帧窗口极差及中值确认高度。',
    'vision_height_reject': '保留最后确认高度，记录当前拒绝原因并累计对应原因计数。',
    'vision_height_terminal_update': '根据盲区距离或后半程确认观测时龄，将本轮高度切入不可自动解除的末端锁定。',
    'vision_height_hold_velocity': '从当前参考高度、速度和加速度接续有界五次曲线，无可行单段时先平滑制动再规划。',
    'vision_height_stable': '按实测高度误差、竖直速度与连续时间判定定高完成；失效或超限立即清空稳定窗口。',
    'polynomial': '用霍纳法计算规划多项式的函数值。',
    'roots': '利用导数根划分单调区间，再用二分法求区间内的多项式根。',
    'quintic': '构造从当前高度、速度和加速度到静止目标的五次轨迹系数。',
    'requirements': '计算五次轨迹的速度、加速度和加加速度极值，检查规划需求是否超过限制。',
    'arrival_error': '仿真有界速度指令和名义速度环响应，估算剩余时间内的高度到达误差。',
    'vision_approach_period_ms': '按水平距离逐步缩短视觉接近控制周期，制动完成后恢复普通周期。',
    'horizontal_response': '从实测水平速度对指令的响应估计速度环时延，仅供水平到达时间预测使用。',
    'integrate': '按给定加加速度和时间推进起飞参考高度、速度及加速度。',
    'brake': '计算并推进加加速度受限的起飞制动轨迹，使末端速度和加速度归零。',
    'stopping_distance': '模拟完整制动过程，得到当前起飞状态所需的最短停止距离。',
    'candidate': '复制起飞参考状态并积分一步，生成待检查的候选状态。',
    'fits': '检查候选起飞状态的速度余量和制动距离，判断是否可在目标高度前停稳。',
    'takeoff_profile_begin': '按当前高度和目标高度初始化独立的平滑起飞参考。',
    'takeoff_profile_step': '结合实测高度和速度更新起飞参考，限制速度、加速度和加加速度并处理暂停恢复。',
    'nav_sample_ns': '依据有效 PX4 对时结果展开采样的 32 位启动毫秒时间，并检查时间范围。',
    'nav_camera_to_body': '将 OpenCV 原始坐标轴对齐到 FLU，施加一次安装旋转和平移后转换为机体 FRD。',
    'nav_body_flu_to_enu': '将 FLU 机体向量通过 PX4 姿态完整旋转到 ENU，保持地面高度向上为正。',
    'nav_attitude_at': '按指定 PX4 时刻二分查找姿态历史并做四元数插值，不以接收时刻姿态替代。',
    'nav_position_at': '按指定 PX4 时刻二分查找并插值本地位置历史。',
    'nav_velocity_at': '按指定 PX4 时刻二分查找并插值实测速度历史。',
    'nav_vertical_motion': '对指定时间段内的实测上向速度分段梯形积分，检查历史缺口和传输尾部时限。',
    'nav_fuse_exposure': '按已经确定的 STM32 曝光时刻配对姿态与位置，变换目标并记录配对诊断。',
    'flight_height_down': '将机体离地高度转换为飞行算法使用的虚拟 NED 向下坐标。',
    'flight_height_hold_up': '高度有效时返回保持用离地高度，否则返回零。',
    'flight_height_at': '选择曝光或控制时刻之前的测距起点，积分 PX4 实测竖直速度得到该时刻机体高度。',
    'flight_height_update': '对齐测距采样姿态、更新高度历史，并推算当前高度和上向速度；不应用仅供视觉目标使用的下向偏移。',
    'flight_height_align_begin': '初始化原地定高阶段，保持末航点水平位置并从实测高度和速度建立连续参考。',
    'flight_height_align_step': '执行水平余速制动和竖直平滑定高，稳定条件满足后保存基准并放行接近。',
    'exposure_local': '按配置选择同步相机曝光时间或接收时间减总延迟，得到 STM32 时间域的曝光估计。',
    'flight_vision_height_goal': '根据本轮末端锁定状态更新目标机体高度，施加完整姿态下的接触点位置补偿。',

    "flight_task_init": "按启动顺序初始化相机接收、传输时钟、飞行状态、Flash 日志和 PX4 串口。",
    "flight_task_start": "将飞行循环交给 board_log_start()，创建飞行和日志任务并启动调度器。",
    "flight_loop": "持续处理相机和 PX4 通信、运行飞行状态机，定期发布遥测并轮询 Flash 日志。",
    "flight_init": "清空飞行状态，初始化导航、内存日志和 MAVLink 解析器，再读取有效参数。",
    "flight_tick": "根据最新状态和参数执行一轮飞行状态机，处理任务阶段转换并组织本轮指令。",
    "flight_config_load": "读取序号一致的完整参数快照，校验后更新任务配置，并处理航点内容变化。",
    "flight_receive": "逐字节解析 MAVLink 帧，按消息类型更新 PX4 的心跳、位置、姿态、测距、应答及对时状态。",
    "flight_receive_gap": "记录接收断流，清理解析器、同步和过期观测；已满足活动飞行条件时标记任务终止。",
    "flight_publish_telemetry": "汇总飞行状态、保护结果和导航诊断，以序号保护的快照发布给 Web 和日志读取。",
    "flight_send_command": "填写 COMMAND_LONG 的命令编号和参数，发送解锁、模式相关请求或数据订阅等命令。",
    "flight_send_setpoint": "将任务的位置、速度、加速度和偏航输出转换为 PX4 本地 NED 设定值，并按当前状态设置有效字段。",
    "flight_navigation_service": "在心跳有效时维护 PX4 对时请求，并错开发送位置和 IMU 数据订阅。",
    "flight_vision_raw_ready": "检查目标有效性、图像时间、重复帧、姿态时效、相机同步和任务门控，判断本帧是否可继续处理。",
    "flight_vision_observe_height": "独立检查曝光高度、俯仰角速度、距离和多帧一致性；只更新可信目标高度，不决定前向及左右目标是否更新。",
    "flight_vision_planar_target": "使用有效曝光坐标更新前向及左右目标，保留最后可信高度或末端锁定高度；定高期间仅缓存目标并保持原地。",
    "flight_vision_accept_raw": "先检查图像时间、姿态和坐标有效性，再独立更新高度与水平目标；高度拒收不阻止前向、左右及图像转向更新。",
    "flight_vision_yaw_command": "使用当前有效图像的水平误差计算偏航角速度；观测不满足条件时清零偏航输出。",
    "flight_vision_hold": "保护暂停时停止当前视觉推进，清零速度等输出并保持当前位置，同时保留已存目标。",
    "flight_safety_monitor": "检查飞行中的估计器、姿态、测距和高度变化一致性，必要时进入等待或故障终止。",
    "flight_safety_stop": "锁存首个保护故障及时间，标记任务终止和降落，停止自动继续任务。",
    "vision_height_observe": "使用默认的三帧一致性窗口及中值确认目标高度，拒绝旧帧、异常值和距离盲区观测。",
    "vision_height_velocity": "根据高度误差、实测竖直速度和预计到达时间计算竖直速度参考，限幅并记录能力约束诊断。",
    "vision_approach_target": "接收新的本地目标坐标，更新接近方向和任务状态；制动阶段拒绝新目标打断。",
    "vision_approach_step": "计算本周期水平接近、横向纠偏和竖直速度指令，执行限加速度与越过目标后的制动。",
    "vision_servo_yaw_step": "将图像水平误差转换为带死区、角速度和变化率限制的偏航角速度。",
    "nav_fuse": "建立一次导航计算的诊断记录，调用拍摄时刻目标重建，并保存本次成功或拒绝的状态。",
    "nav_sync_finish": "检查对时应答的回显、往返延迟和抖动，接受合格样本后更新远端相对本机的时钟偏移。",
    "nav_rotate": "利用姿态四元数旋转三维向量，得到变换后的向量分量。",
    "vision_uart_rx_service": "在任务上下文消费相机接收字节并维护对时；接收错误时按重试间隔恢复 DMA。",
    "vision_uart_rx_pose": "返回相机模块保存的最新观测，供同一飞行任务中的目标处理使用。",
    "mav_parse_byte": "将一个接收字节送入 MAVLink 状态机，完成校验后输出一条完整消息。",
    "mav_pack_v1": "将消息头和载荷编码为 MAVLink 1 帧，写入校验值并返回帧长度。",
    "mav_pack_v2": "将消息头和载荷编码为 MAVLink 2 帧，处理消息编号、载荷尾零和校验值。",
    "px4_uart_before_tick": "在飞行状态机执行前处理接收与断流恢复，并在任务刚终止时清理旧发送队列。",
    "px4_uart_after_tick": "在飞行状态机执行后检查终止与传输故障，处理接收恢复或启动下一帧发送。",
    "px4_uart_send": "将待发帧复制到传输模块拥有的有界队列，参数错误或队列满时标记传输故障。",
    "board_log_start": "静态创建飞行任务和 SD 日志任务，记录复位原因并启动 FreeRTOS 调度器。",
    "nav_log_csv": "将一份导航诊断快照按既定列顺序转换为 CSV 文本。",
    # System and callbacks.
    "HAL_UARTEx_RxEventCallback": "接收 HAL 的串口空闲或 DMA 接收事件，转交相机接收模块更新接收进度。",
    "HAL_UART_RxHalfCpltCallback": "在 UART8 接收 DMA 半满时，将半缓冲区事件转交 PX4 串口模块。",
    "HAL_UART_RxCpltCallback": "在 UART8 接收 DMA 全满时，将整缓冲区事件转交 PX4 串口模块。",
    "HAL_UART_TxCpltCallback": "收到串口发送完成事件后，通知 PX4 串口模块回收发送状态。",
    "HAL_UART_AbortTransmitCpltCallback": "将发送中止完成事件转交 PX4 串口模块，解除等待 DMA 中止的状态。",
    "HAL_UART_AbortReceiveCpltCallback": "将接收中止完成事件转交 PX4 串口模块，允许后续恢复接收。",
    "HAL_UART_ErrorCallback": "根据出错串口，将 UART8 错误交给 PX4 模块，其他串口交给相机模块检查处理。",
    "Error_Handler": "系统错误处理入口；关闭中断并停留在错误循环中，供调试定位。",
    # Flight application and configuration.
    "flight_send_message": "将消息编号和载荷封装为 MAVLink 1 帧，递增发送序号，再调用传入的发送接口。",
    "flight_request_attitude": "按请求间隔向 PX4 订阅姿态消息，避免每轮循环重复发送请求。",
    "flight_route_is_flythrough": "判断航点动作是否属于通过航点后继续执行的直通动作。",
    "flight_route_waypoint": "按航点索引读取 X、Y 和向上高度，兼容首航点与后续航点的不同存储位置。",
    "flight_route_pass_speed": "根据航段长度、转弯角度、到达半径和加速度，计算航点允许的通过速度。",
    "flight_route_advance": "检查高度、水平位置、通过平面和速度条件，满足时推进到下一航点。",
    "flight_takeoff_begin": "记录起飞参考高度和水平保持位置，初始化测距参考与离地确认状态。",
    "flight_takeoff_update": "综合测距、高度、落地状态和实测速度，连续满足条件后解除起飞等待。",
    "safety_estimate_ok": "检查 PX4 估计器消息是否新鲜，以及定位和高度所需的有效性标志是否满足条件。",
    "safety_range_ok": "检查下视测距有效标志和数据时间，判断测距是否仍可用于保护检查。",
    "safety_attitude_ok": "检查姿态消息时效，并根据配置的倾角限制判断机体姿态是否满足保护条件。",
    "flight_safety_ground": "在地面收集姿态和测距参考，记录后续高度一致性检查使用的基准。",
    "flight_data_fresh": "判断数据是否已收到，并检查从上次接收到当前的时间是否超过允许期限。",
    "flight_config_float_in_range": "检查浮点参数是否为有限数值，并判断是否位于给定的上下限之间。",
    "flight_config_valid": "逐项校验参数版本、数值范围、航点数量与动作组合，判断整份配置能否应用。",
    # Navigation math and timestamp history.
    "finite3": "检查三维向量的三个分量是否都是有限数值，排除 NaN 和无穷大。",
    "abs_ns": "计算有符号纳秒时间差的绝对值，用于比较时钟偏差和抖动。",
    "nav_format_u64": "把无符号 64 位整数转换为十进制字符串，用于输出完整时间戳。",
    "nav_format_i64": "把带符号的 64 位整数转换为十进制字符串，保留负号。",
    "nav_init": "清空导航历史、同步状态和诊断计数，并初始化扩展单调时钟。",
    "nav_now_ns": "将可能回绕的 HAL 毫秒时钟扩展为连续时间，再换算为纳秒表示。",
    "nav_reset_px4": "清除 PX4 时钟同步、姿态位置历史和陀螺仪诊断，使后续数据重新建立同步。",
    "nav_reset_camera": "清除相机时钟同步和安装参数有效状态，等待相机重新发送有效信息。",
    "nav_clock_valid": "检查同步样本是否足够、最后一次有效同步是否过期，判断时钟偏移是否可用。",
    "nav_sync_begin": "记录本次对时请求的发送时间；旧同步超时时重新开始累计同步样本。",
    "nav_mount": "校验并保存相机安装平移量和前向单位向量，更新安装参数有效标志。",
    "sample_ns": "利用 PX4 时钟偏移展开传感器启动毫秒时间戳，并拒绝过旧或异常超前的样本。",
    "quaternion": "把滚转、俯仰、偏航欧拉角转换为四元数，供姿态插值和向量旋转使用。",
    "nav_attitude": "校验姿态与角速度，将带 PX4 采样时间的姿态写入环形历史。",
    "nav_position": "校验位置与速度，将带 PX4 采样时间的位置样本写入环形历史。",
    "nav_gyro": "接收更新的有效陀螺仪样本，保存采样时间与三轴角速度供诊断使用。",
    "slerp": "在两个四元数姿态之间进行球面插值，并将结果归一化。",
    "attitude_at": "查找拍摄时刻前后的姿态历史，插值得到该时刻的四元数和角速度。",
    "position_at": "查找指定时刻前后的位置历史，线性插值得到该时刻的位置。",
    "nav_fuse_impl": "校验对时和观测时效，取拍摄时刻的姿态与位置，将相机相对向量转换为本地目标坐标。",
    "nav_yaw_step": "按最短角度误差限制单步偏航变化，并把结果归一化到标准角度范围。",
    # Vision helpers shared by the current algorithm files.
    "norm": "计算三维向量长度，用于判断目标距离或当前速度大小。",
    "crossed": "根据目标通过平面与当前位置，判断是否已经越过目标；纯竖直情况检查高度误差。",
    "arrival_time": "从实测接近速度和当前指令出发，按水平加速度与名义响应模型预测到达目标平面的时间。",
    "clamp": "把输入数值限制在指定的最小值和最大值之间。",
    "slew": "限制当前输出向目标值变化的单步幅度，避免指令突然跳变。",
    "vision_servo_step": "检查图像误差和限制参数，计算前进、竖直及偏航指令，并限制输出变化速度。",
    # SD log clock, file handling and RTOS hooks.
    "valid_epoch": "检查 Unix 秒时间戳是否位于日志系统支持的日期范围内。",
    "utc": "将有效 Unix 时间戳转换为 UTC 日历日期和时间。",
    "rtc_epoch": "读取并校验 RTC 日历与备份标记，将有效日期时间转换为 Unix 秒。",
    "current_epoch": "优先使用 RTC 时间；RTC 不可用时，根据上次同步时间和运行时长推算当前时间。",
    "rtc_init": "检查低速外部时钟并初始化 RTC，识别是否已有可用的日历时间。",
    "set_time": "保存外部同步时间；RTC 可用时同时更新硬件日期、时间和有效标记。",
    "get_fattime": "将当前时间转换为 FatFs 所需的文件日期时间格式。",
    "file_path": "将经过检查的日志文件名与日志目录拼接，生成文件系统访问路径。",
    "make_name": "生成带启动日期和序号的 CSV 文件名；无有效时间时生成 UNSYNC 文件名。",
    "allowed_name": "检查文件名是否符合允许的日志命名规则，过滤目录路径及非日志文件。",
    "append": "向当前 CSV 文件追加一段文本，并检查文件系统错误和实际写入长度。",
    "board_log_camera_rx": "将相机原始串口字节放入日志环形缓冲区，记录缓冲不足时丢弃的字节数。",
    "create_log": "挂载 SD 文件系统、建立日志目录、新建不重名的文件，并写入 CSV 表头。",
    "rename_current": "获得有效时间后，将当前 UNSYNC 日志改为日期命名，再重新打开并定位到文件末尾。",
    "millimetres": "将有效的米单位数值四舍五入为整数毫米；无效或过大的值返回日志占位值。",
    "sample": "读取飞行、保护、相机与导航快照，拼成一行 CSV 并追加到当前日志。",
    "list_logs": "从指定偏移开始枚举允许的日志文件名，分批放入返回缓冲区。",
    "clear_logs": "停止本次启动的日志采样并关闭文件，删除日志目录中符合命名规则的文件并计数。",
    "read_log": "根据请求查询日志大小或分块读取内容，读取当前活动日志后恢复其写入位置。",
    "respond": "读取一份完整 SWD 日志请求，执行状态、对时、列表、读取或清理操作，再发布回应。",
    "logger": "运行 SD 日志任务，处理请求、初始化时间和文件，并定期采样与同步写盘。",
    "vApplicationGetIdleTaskMemory": "为 FreeRTOS 空闲任务提供静态任务控制块和栈内存。",
    "vApplicationStackOverflowHook": "在 FreeRTOS 检测到任务栈溢出时进入系统错误处理。",
    "board_log_tick": "调度器已启动时，将系统节拍转交 FreeRTOS 的 SysTick 处理函数。",
    # MAVLink memory/Flash logging.
    "barrier": "设置内存顺序屏障，保证日志数据与提交进度按约定顺序对读取方可见。",
    "record": "为一条内存日志生成记录头、复制载荷并对齐，最后发布已完成写入的字节进度。",
    "mavlog_init": "初始化 MAVLink 内存日志状态、构建标识与待写入缓冲。",
    "mavlog_flush": "将暂存的原始接收字节作为一条记录提交到内存日志。",
    "mavlog_byte": "累计一个原始接收字节及时间，在时间变化或缓冲写满时提交记录。",
    "mavlog_parsed": "记录已解析消息的版本、序号、来源、消息编号和载荷，并更新解析帧计数。",
    "mavlog_gap": "提交已有原始字节后写入接收断流记录，并更新断流次数。",
    "mavflash_crc32": "计算 Flash 日志头或数据块的 CRC32，用于检查存储内容完整性。",
    "read_bytes": "通过 Flash 后端的逐字读取接口，复制一段日志数据到字节缓冲区。",
    "mavflash_init": "绑定 Flash 后端并扫描已有日志，恢复有效记录进度，识别写满或末尾不完整状态。",
    "mavflash_command": "处理新的开始或停止记录请求，检查擦除许可，并准备新的 Flash 日志头。",
    "mavflash_stop": "记录停止时的内存日志末尾位置，让已接收的尾部数据写完后再结束记录。",
    "mavflash_service": "逐次搬运内存日志并编程一个逻辑字，检查写入结果、耗时、容量及停止状态。",
    "nav_log_columns": "返回导航诊断 CSV 的列名，供创建日志文件时生成表头。",
    # Camera wire-format parsing.
    "crc16_ccitt": "计算相机文本消息的 CRC16-CCITT，检查一行消息是否完整。",
    "camera_sync_service": "维护相机在线和发送状态，定期发送对时请求，超时后清理失效同步。",
    "token_is": "比较指定长度的字段与固定文本，识别相机协议中的消息类型和坐标标记。",
    "parse_u64": "将十进制文本字段转换为无符号 64 位整数，并拒绝非法字符和溢出。",
    "parse_hex4": "将四位十六进制文本转换为 16 位数值，用于读取消息中的 CRC。",
    "parse_float": "解析带符号、小数和科学计数法的数值字段，并检查位数、指数和数值范围。",
    "publish_log_pose": "通过更新序号发布一份完整相机观测，供日志任务读取一致快照。",
    "pose_lost": "记录目标无效帧的序号和时间，清除当前观测有效标志并发布日志快照。",
    "process_line": "检查相机消息 CRC 和字段格式，处理就绪、安装参数、对时及目标观测消息。",
    "consume_received": "消费相机 DMA 环形缓冲中的新字节，按换行组帧，并将完整消息交给协议解析。",
    "start_receive": "重置相机接收轮次和游标，启动 USART2 的空闲检测 DMA 接收，失败时标记重启。",
    "vision_uart_rx_init": "清空相机观测、统计与组帧状态，重置相机同步并启动接收。",
    "vision_uart_rx_event": "在相机接收回调中读取 DMA 位置，更新新收字节数、接收时间和事件计数。",
    "vision_uart_rx_error": "记录 USART2 错误、停止运行标志并请求由任务上下文恢复接收。",
    "vision_uart_rx_forget": "清空当前相机观测，保留单调更新计数，避免复用任务门控前的目标。",
    "vision_uart_rx_log_pose": "利用发布序号复制一致的相机观测快照，供 SD 日志任务使用。",
    # MAVLink framing and scalar encoding.
    "accumulate": "将一个字节累加到 MAVLink CRC 校验值中。",
    "mav_crc_extra": "按消息编号查询官方 MAVLink 的附加 CRC 值；未知编号返回专用标记。",
    "mav_decode_native": "校验消息类型和基础长度，将已解析载荷转换为官方 MAVLink 消息结构。",
    "mav_decode_odometry": "将已校验的 ODOMETRY 消息解码为官方里程计数据结构。",
    "mav_parser_init": "清空 MAVLink 逐字节解析器的状态，准备接收新帧。",
    "mav_put_u16": "按 MAVLink 小端字节序将 16 位无符号整数写入载荷。",
    "mav_put_u32": "按 MAVLink 小端字节序将 32 位无符号整数写入载荷。",
    "mav_put_u64": "按 MAVLink 小端字节序将 64 位无符号整数写入载荷。",
    "mav_put_float": "将浮点数的二进制表示按小端字节序写入载荷。",
    "mav_get_u16": "从小端载荷中读取 16 位无符号整数。",
    "mav_get_u32": "从小端载荷中读取 32 位无符号整数。",
    "mav_get_u64": "从小端载荷中读取 64 位无符号整数。",
    "mav_get_float": "从载荷中恢复浮点数的二进制表示。",
    # Flash hardware adapter.
    "flash_address": "将日志的逻辑字节偏移转换为 H743 Flash 字的实际存储地址。",
    "flash_read": "检查偏移范围与对齐后，从日志 Flash 区读取一个逻辑 32 位字。",
    "flash_program": "检查目标字尚未编程后，使用 H743 Flash 字编程接口写入一个逻辑值。",
    "flash_erase": "解锁 Flash，擦除日志使用的 Bank 2 扇区，再重新锁定 Flash。",
    "flash_ticks": "读取 TIM5 独立计数器，用于测量 Flash 编程耗时。",
    "mavflash_hardware_init": "检查 Flash 容量和 Bank 配置，满足支持条件时绑定硬件后端并恢复日志状态。",
    "mavflash_hardware_poll": "处理日志命令和渐进写入，识别解锁后再次上锁以结束记录，并报告是否发生擦除。",
    "mavflash_erase_allowed": "检查飞控未解锁、心跳新鲜、自动解锁已关闭且参数事务一致，判断是否允许擦除日志。",
    # FatFs disk adapter.
    "disk_status": "返回指定逻辑驱动器的 SD 卡初始化状态。",
    "disk_initialize": "对支持的逻辑驱动器初始化 SDMMC2，并返回磁盘状态。",
    "card_ready": "在超时范围内等待 SD 卡进入可传输状态；出错或超时后标记为未初始化。",
    "transfer": "通过 DMA 读写一个 SD 卡扇区，在任务上下文处理完成状态，失败时中止并释放硬件状态。",
    "disk_read": "校验驱动器和扇区数量，逐扇区读取 SD 卡数据到调用方缓冲区。",
    "disk_write": "校验驱动器和扇区数量，逐扇区将调用方数据写入 SD 卡。",
    "disk_ioctl": "处理 FatFs 的同步、扇区数量、扇区大小与块大小查询。",
    # UART8 bounded transport.
    "px4_uart_clock_init": "将 TIM5 初始化为独立的自由运行传输时钟，供串口期限与断流检测使用。",
    "px4_uart_clock_ticks": "返回 TIM5 当前计数，用于计算 UART 传输经过的时间。",
    "uart_tx_flush": "清空待发队列并请求中止活动发送，在 DMA 中止完成前保留缓冲区所有权。",
    "uart_request_gap": "累计接收错误标记并请求重启接收，让后续任务处理断流。",
    "uart_tx_service": "回收已完成的发送，检查队列与传输期限，并启动下一帧 DMA 发送。",
    "uart_rx_snapshot": "短暂屏蔽 CPU 中断，结合 DMA 标志和剩余计数取得一致的接收进度快照。",
    "uart_rx_start": "重置 UART8 接收进度和游标并启动 DMA，启动失败时保留重试请求。",
    "uart_rx_recover": "报告断流、清理发送、等待接收中止完成，再按重试间隔恢复 UART8 DMA 接收。",
    "uart_rx_service": "检查并复制新收到的 DMA 字节，复核数据没有覆盖或过期后交给飞行消息解析。",
    "px4_uart_rx_half_complete": "在 UART8 DMA 半满事件中推进接收进度，并检测事件顺序错误。",
    "px4_uart_rx_complete": "在 UART8 DMA 全满事件中推进接收进度，记录完整接收轮次。",
    "px4_uart_tx_complete": "标记 UART8 活动帧发送完成，由任务服务回收队列槽位。",
    "px4_uart_tx_abort_complete": "清除 UART8 发送中止等待标志，允许后续复用发送缓冲。",
    "px4_uart_rx_abort_complete": "清除 UART8 接收中止等待标志，允许后续重新启动接收。",
    "px4_uart_error": "累计 UART8 错误并请求接收重启；活动发送同时标记传输故障。",
    "px4_uart_init": "保存飞行状态对象引用并启动 UART8 DMA 接收，记录启动错误。",
    "px4_uart_can_tick": "检查当前是否没有接收重启或发送中止等待，判断能否执行本轮飞行状态机。",
    "px4_uart_invalidate": "主动标记接收断流并调用恢复处理，用于耗时硬件操作后的重新同步。",
    "px4_uart_error_code": "汇总接收、发送及 HAL 串口错误，供遥测发布。",
    "uart_rx_progress_event": "累计 DMA 半满和全满事件，检查事件是否按预期交替发生。",
    "uart_rx_snapshot_position": "由 DMA 剩余数和边界标志计算绝对接收位置，判断可用、需重试或已断流。",
    "uart_rx_cursor_reset": "将环形接收消费位置清零，并记录当前独立传输时钟。",
    "uart_rx_pending": "计算尚未消费的字节数，检查观察间隔过长或缓冲区覆盖。",
    "uart_rx_sample_lower_bound": "结合独立传输时钟和 HAL 时钟，为本批字节计算保守的接收时间下界。",
    "uart_rx_commit": "提交已确认快照中的消费位置和观察时间，作为下一轮接收检查的起点。",
}

DECLARATION = re.compile(
    r"^[ \t]*(?:(?:static|inline|extern)\s+)*(?:[A-Za-z_]\w*[ \t*]+)+"
    r"([A-Za-z_]\w*)\s*\([^;{}]*\)\s*(?:\{|;)", re.MULTILINE)


def functions_in(source: str) -> list[dict]:
    # Preserve line breaks for source locations; comments may contain fake signatures.
    source = re.sub(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'',
                    lambda m: "\n" * m[0].count("\n"), source, flags=re.DOTALL)
    result, seen = [], set()
    for match in DECLARATION.finditer(source):
        name = match[1]
        prefix = source[:match.start()]
        if prefix.count("{") != prefix.count("}"):
            continue
        if (name in seen or name.startswith("__") or
                name in {"if", "for", "while", "switch", "volatile"} or
                match[0].lstrip().startswith(("typedef ", "return ", "else "))):
            continue
        seen.add(name)
        result.append({"name": name, "summary": FUNCTIONS.get(name, "此函数的作用说明尚未补充。"),
                       "scope": "private" if re.search(r"\bstatic\b", match[0]) else "public"})
    return result


def describe_file(relative: str) -> tuple[str, str, list[str]]:
    if relative in FILES:
        return FILES[relative]
    path = Path(relative)
    if path.stem in MODULES:
        title, summary, details = MODULES[path.stem]
        if path.suffix == ".h":
            return title + " · 接口", "声明该模块的函数接口、数据结构或常量。模块职责：" + summary, details
        return title, summary, details
    if path.suffix == ".c":
        return "C 源文件", "该模块的函数实现文件，可在下方查看扫描到的函数。", []
    if path.suffix == ".h":
        return "C 头文件", "该模块的函数声明、数据结构或宏定义。", []
    return "模块说明", "本目录中的说明或构建文件。", []


def build_catalog(root: Path) -> dict:
    """Scan only a fixed, server-provided root; never follow symbolic links."""
    if root.is_symlink() or not root.is_dir():
        raise FileNotFoundError("没有找到 user_jhh 代码目录")
    count = {"files": 0, "folders": 0}

    def scan(path: Path) -> dict:
        if count["files"] + count["folders"] >= 1000:
            raise ValueError("目录文件过多，暂时无法展示")
        relative = path.relative_to(root).as_posix()
        relative = "" if relative == "." else relative
        if path.is_dir():
            count["folders"] += 1
            title, summary = FOLDERS.get(relative, ("模块目录", "展开查看这个目录下的文件与作用。"))
            children = []
            for item in sorted(path.iterdir(), key=lambda p: (not p.is_dir(), p.name.casefold())):
                if item.name.startswith(".") or item.is_symlink():
                    continue
                if item.is_dir() or (item.is_file() and item.suffix.lower() in {".c", ".h", ".md", ".cmake", ".txt"}):
                    children.append(scan(item))
            return {"name": path.name, "path": relative, "kind": "directory", "title": title,
                    "summary": summary, "children": children}
        size = path.stat().st_size
        if size > 1024 * 1024:
            raise ValueError("代码文件过大，暂时无法展示")
        source = path.read_text(encoding="utf-8", errors="replace")
        title, summary, details = describe_file(relative)
        count["files"] += 1
        return {"name": path.name, "path": relative, "kind": "file", "title": title,
                "summary": summary, "details": details, "size": size,
                "lines": len(source.splitlines()), "extension": path.suffix.lower(),
                "functions": functions_in(source) if path.suffix.lower() in {".c", ".h"} else []}

    tree = scan(root)
    return {"root": tree, "counts": count}
