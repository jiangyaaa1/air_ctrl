> 当前视觉控制已改为原始 XYZ + 画面居中接近，见 [VISION_IMAGE_SERVO.md](VISION_IMAGE_SERVO.md)。
> 本文的姿态插值/NED 融合说明属于旧控制路径；相机双向接线、SYNC 时钟新鲜度机制仍保留。

# MaixCAM 时间对齐与固定相机目标跟踪（历史方案）

本目录是修改后的完整 STM32H743 air_ctrl 工程，相机配套工程在 `vision_fly_detect/`。
原工程目录在当前工具环境中只读。代码修改及编译在本目录完成，使用配套更新脚本写回原工程。
没有修改 PX4 固件，没有烧录或执行飞行任务。
STM32 与 MaixCAM 必须一起更新；旧相机程序不会回复新增对时消息，融合将保持无效。

## 接线与数据方向

| STM32 | 当前相机配置（UART0） | 用途 |
|---|---|---|
| USART2 PA3 / RX | A16 / TX | 图像坐标、对时回复 |
| USART2 PA2 / TX | A17 / RX | 新增对时请求，必须补接 |
| GND | GND | 共地 |

USART2 从仅接收改为 TX/RX，115200、8N1，使用中断发送对时请求和 DMA 接收。
飞控仍使用 UART8，921600、8N1。相机发出的 `XYZ` 仍为 FRD：前、右、下，米。
相机 UART 编号若不同，以相机实际配置的 TX/RX 引脚为准。

## 计算与飞控发送

STM32 保留 128 条带 PX4 测量时间戳的姿态/角速度和 128 条位置/速度。
`ATTITUDE` 申请 50 Hz；`LOCAL_POSITION_NED` 申请 30 Hz；`HIGHRES_IMU` 申请 50 Hz。
飞控可能限流或拒绝频率请求；缺少插值所需的样本时不会使用最新姿态替代。

所有融合在 STM32 上进行：

```text
图像的 MaixCAM 时间 -> STM32 单调时间 -> PX4 测量时间
该时刻的姿态 = 前后两个姿态四元数 SLERP
该时刻的飞机位置 = 前后两个位置线性插值
拍摄时相对 NED 位移 = R_FRD_to_NED(拍摄时刻) × 相机发来的 FRD 位移
目标的 PX4 本地 NED 位置 = 拍摄时飞机位置 + 拍摄时相对 NED 位移
当前相对 NED 位移 = 目标位置 - 当前飞机位置
```

FRD 数据在相机端已经包含 `R_camera2body` 和 `t_camera2body`，STM32 不重复加杆臂。
相对位移随飞机平移而变化；目标静止、飞机仅原地转向时，正确补偿后的 NED 位移才应保持一致。
这里没有对运动目标预测其拍摄后的位置，也没有新增跨帧目标 ID。

计算后的目标接入原有速度、加速度和位置前导限制，继续发送消息 84
`SET_POSITION_TARGET_LOCAL_NED`，`MAV_FRAME_LOCAL_NED`。
相对坐标先转为飞控本地绝对 NED，再由原轨迹规划器生成位置目标；不会把 FRD 或起飞相对位置直接当作 PX4 绝对位置。
输出的 `time_boot_ms` 在对时有效时使用当前 PX4 时钟，图像时间戳另外记录。

相机跟踪仍在全部航点完成后启用，拍摄时刻早于该门槛的延迟图像也被拒绝。
任务重启后重新等待全部航点完成。

## 三个时钟

PX4↔STM32：定向 MAVLink 2 `TIMESYNC` 请求；兼容旧版的广播回复，但只接受已选飞控组件、
与当前未完成请求精确匹配的回显时间戳。PX4 v1.14～v1.17 可能未初始化回复目的地址扩展，
因此回复目的地址仅作诊断，不用它拒绝已精确匹配的回复；源 system/component 仍必须是已选飞控。
接受后的请求立即消耗，重复回复、其他请求的回显和其他组件的数据不会改变对时结果。

MaixCAM↔STM32：同一双向 USART2 链路，CRC-16/CCITT-FALSE 文本四时间戳对时。

```text
请求：SYNC,t1*CRC\r\n
回复：SYNC,t1,t2,t3,tx,ty,tz,fx,fy,fz*CRC\r\n
```

`t1` 为 STM32 请求发送时刻，`t2` 为相机读到完整请求的时刻，`t3` 为相机准备发送回复的时刻，
`t4` 为 STM32 解析完整回复的时刻。`tx,ty,tz` 是相机光心在机体中的位置，
`fx,fy,fz` 是相机光轴在机体中的单位向量，来自相机当前外参。

偏移统一定义为 `远端时钟 - STM32时钟`：

```text
offset = ((t2-t1) + (t3-t4)) / 2
rtt = (t4-t1) - (t3-t2)
```

MaixCAM 串口线程在启动时和每秒发送 `READY,<本次线程启动单调纳秒>*CRC16`。
STM32 收到 CRC 正确的 READY 后才开始发送对时请求，未检测到目标也可对时。
CRC 正确的 FRD/XYZ 报文也可触发请求，以兼容已有相机程序。
同一 READY 会话不会重置时钟；会话变化清除相机偏移、安装参数有效标记及旧图像。
超过 1500 ms 未收到有效应用报文时，STM32 清除相机同步并停止发送探测请求。
这只避免应用未就绪时的主动串口探测，不代替 UART 引脚电气隔离或正确供电。

每 200 ms 重新估计，至少 3 个一致样本后有效；往返时间超过 40 ms 拒绝，
队列延迟明显增大的样本拒绝。持续更新偏移以跟随漂移，3 秒无合格样本失效，
偏移跳变超过 20 ms 重新锁定。PX4 重启/时间跳变时清空历史样本。
STM32 HAL tick 和 PX4 的 uint32 启动毫秒均处理回绕。

这是软件对时。STM32 时间基准为 1 ms HAL tick，串口、Linux 调度和推理/采集存在延迟；
纳秒字段是单位，不代表纳秒精度，也不是硬件同步。

## 曝光时刻与数据有效性

相机 SDK 当前没有提供本工程可直接使用的硬件曝光时间戳，沿用
`camera.read()` 返回时刻加 `image_time_offset_ms` 作为曝光时刻估计。
当前偏移仍为 0，必须通过实测设置；例如读出比曝光晚 35 ms 时填写 -35。
没有实测之前，不能声称运动中的坐标已经消除时间误差。

图像最大年龄 300 ms；姿态插值间隔最大 60 ms；位置插值间隔最大 120 ms；
最近姿态/位置测量不得落后当前 PX4 时钟超过 150 ms。需要双侧样本，不外推。
重复图像时间戳不会刷新有效期，乱序图像、CRC 错误、非 FRD 帧不会成为新的测量。

丢失目标、图像过期或对时失效后，已进入视觉跟踪的任务停止接近，
锁住当时的飞机位置并清零运动前馈；新有效图像到来后可恢复。
飞控链路和估计器故障仍由原有故障处理逻辑处理。

## 固定相机 yaw 对准

默认启用飞机自动转向：使用目标位置、当前飞机位置和相机光心偏移计算视线方位，
并考虑安装光轴及当前 roll/pitch 的影响。默认 yaw 目标变化上限 45°/s，最短角度跨越 ±180°。
距离目标水平小于 0.15 m 或光轴接近竖直时不计算不确定的方位。

跟踪有效时消息 84 的 mask 为 `0x0800`（使用 yaw、忽略 yaw_rate），
其余状态保持 `0x0C00`（不接管 yaw）。

`g_nav_tracking_config.yaw_enabled` 为运行时开关，默认 1；
`yaw_rate_limit_rad_s` 默认 0.785398163，可在调试器修改，允许范围大于 0 且不超过 1.570796327。
这是独立调试配置，没有改变原 Web 飞行参数 ABI。
固定相机的 yaw 控制只能校正水平方位，不能保证目标垂直居中，也不能保证目标始终在视场内。

外参保留原配置：理想水平朝前安装，光心在机体原点上方 0.1 m。
请按实物核对 `R_camera2body`、`t_camera2body` 和相机内参；代码不能自动测出这些数值。

## 查看日志

SD CSV 新增字段均使用 `maxicam_` 前缀，包括：

| 字段 | 含义 |
|---|---|
| `maxicam_image_ns` | 相机原始图像时间戳 |
| `maxicam_image_px4_ns` | 对齐到 PX4 的曝光估计时刻 |
| `maxicam_px4_offset_ns` / `maxicam_camera_offset_ns` | 两路时钟偏移 |
| `maxicam_px4_sync` / `maxicam_camera_sync` | 两路对时有效标志 |
| `maxicam_attitude_boot_ms` / `maxicam_position_boot_ms` | 最新测量的 PX4 原始毫秒时间戳 |
| `maxicam_gyro_time_usec` | HIGHRES_IMU 原始时间戳，保留发送方语义 |
| `maxicam_rollspeed_mrad_s` 等 | 图像时刻插值得到的角速度 |
| `maxicam_gyro_x_mrad_s` 等 | 最新 HIGHRES_IMU 陀螺仪数据 |
| `maxicam_relative_n_now_mm` 等 | 当前相对目标位移，NED 毫米 |
| `maxicam_yaw_target_mrad` / `maxicam_yaw_active` | yaw 输出和接管状态 |

`maxicam_fusion_status`：0 成功；1 对时无效；2 图像时间无效/过期；3 姿态缺失；
4 位置缺失；5 向量无效；6 图像早于任务门槛；8 目标丢失。
状态为最近一次融合尝试或保持原因，须同时查看 `maxicam_vision_valid`。
调试器也可查看 `g_nav_fusion` 和 `g_flight_safety`。

对时链路新增监视项（计数为本次上电累计；时钟自身的 samples 可随重锁清零）：

| 监视项 | 含义 |
|---|---|
| `g_nav_diag.px4_requests` | STM32 向发送队列提交的 PX4 对时请求，不代表线上发送完成 |
| `g_nav_diag.px4_replies` / `px4_accepted` | 已选 PX4 组件的对时回复 / 被接受的回复 |
| `g_nav_diag.px4_wrong_target` | 回复目的地址异常次数；日志版本 2 起只作诊断 |
| `g_nav_diag.px4_compat_accepted` | 目的地址异常但源、回显、时效均验证通过的接受数 |
| `g_nav_diag.px4_unmatched_echo` / `px4_other_source` | 非当前请求回显 / 非已选飞控来源次数 |
| `g_nav_diag.attitude_frames` / `position_frames` / `gyro_frames` | 已选 PX4 的对应消息数，不代表测量通过时效检查 |
| `g_vision_uart_stats.camera_ready` | 最近 1500 ms 内收到相机应用报文 |
| `g_vision_uart_stats.camera_sessions` | 相机串口线程启动会话数 |
| `g_vision_uart_stats.sync_requests` / `sync_replies` / `sync_accepted` | 相机对时请求 / 回复 / 接受数 |
| `g_nav_fusion.px4_clock.last_reject` | PX4 最近一次对时校验结果 |
| `g_nav_fusion.camera_clock.last_reject` | 相机最近一次对时校验结果 |

`last_reject`：0 最近样本接受；1 回显/时间戳或总延迟不合法；2 往返超时；3 延迟/偏移抖动过大。
初始值也为 0，因此必须结合 samples 或 accepted 计数判断。
`rx_frames=0` 时先区分 `rx_bytes=0`（尚未向解析器交付字节）与收到字节但无有效帧。
不能通过强制设定两个 sync 标志来代替真正对时。

## 构建与验证

新增的 75 列对时诊断、应用步骤和地面采集说明见 [对时诊断日志](NAV_SYNC_LOGGING.md)。
PX4 回复扩展地址兼容修复见 [PX4 对时修复](PX4_TIMESYNC_FIX.md)。

```bash
cmake --preset Debug
cmake --build --preset Debug
cmake -S tests -B build/host-tests -G Ninja
cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure

cmake -S vision_fly_detect/tests -B vision_fly_detect/build-host -G Ninja
cmake --build vision_fly_detect/build-host
ctest --test-dir vision_fly_detect/build-host --output-on-failure

cd vision_fly_detect
bash tools/build_maixcam.sh
```

STM32 已交叉编译并生成 ELF/BIN/HEX；MaixCAM 已使用 RISC-V 工具链编译、链接并生成安装包。
当前受限环境的 MaixCDK 后处理试图修改 SDK 中的共享库，因此使用生成的链接指令单独完成链接，
复制已有配套运行库并通过工程打包程序生成发布包；原 SDK 未修改。

导航测试启用 AddressSanitizer/UBSan，覆盖 37 个 yaw 角、225 组 roll/pitch/yaw、
±180° 插值、时间回绕/重启/过期、平移补偿、串口去重/CRC、任务门槛、
实际 MAVLink 接收与位置/yaw 指令编码、丢目标后保持。
相机 8 项测试通过，包含伪终端双向对时与外参回复。

没有进行 PX4 SITL、接线台架或真实飞行验证。已有自动解锁/任务启动配置保持原样；
烧录后仍由原任务逻辑决定何时解锁。使用前先完成不带桨的接线、对时和转向坐标检查。
