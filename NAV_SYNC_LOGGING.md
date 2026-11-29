# 对时诊断日志

本次只增加 STM32 SD 卡 CSV 诊断字段，不更改飞行目标、解锁、速度或朝向控制逻辑。
PX4 与 MaixCAM 无需为本次日志更新重新编译；MaixCAM 仍需运行此前带 SYNC 应答的完整识别程序。

## 应用

当前环境无法写入原工程。电脑普通终端执行：

```bash
python3 "/home/jhh/文档/ChatGPT/air_ctrl/artifacts/apply_nav_log_update.py"
```

脚本检查冲突、备份并更新 `/home/jhh/code/stm32/air_ctrl`，然后重新编译。
在原工程停止旧调试，再使用现有“STM32: 下载并连续运行 (J-Link)”烧录新固件。
本次编译改变了新增诊断结构的位置，调试应使用本次烧录对应的 ELF。

SD 日志在上电、未解锁时就能采集。保持完整识别程序与飞控运行，地面采集至少 30 秒，
使用原 Web 日志页面下载本次新生成的 CSV，等待最后一次日志同步后再断电。
原日志仍保留；旧文件没有新增字段，烧录后重启会创建带新表头的日志。
在地面验收对时后，再检查本次定位与航向有效状态。
对时通过本身不代表位置估计、航向或测距一致性已通过检查。

## 采集内容

沿用原日志的 200 ms 周期，增加 75 列，统一以 `maxicam_` 开头。
`maxicam_sync_log_version=2` 表示已应用 PX4 目的地址扩展兼容修复；版本 1 只有原来的 65 列。
保留 `uptime_ms`、`rx_bytes`、`rx_frames`、`uart_errors`、`rx_gaps`、`estimator_flags`，
以及既有图像时间戳、同步标志、过滤后偏移、角速度、目标坐标和完整相机 RX 十六进制列。
新字段插在 `maxicam_uart2_hex` 前；分析程序应按列名读取。
所有纳秒值以完整十进制整数写入，不能用浮点或电子表格自动格式化后再导出。

| 字段组 | 内容 |
|---|---|
| `maxicam_sync_log_version` / `sync_snapshot_ms` / `stm32_now_ns` | 日志诊断版本、本次快照 MCU 毫秒与扩展纳秒 |
| `maxicam_px4_sync_requests/replies/accepted/wrong_target` | PX4 请求入队数、回复数、接受数、地址不匹配数 |
| `maxicam_px4_sync_compat_accepted` | 目的地址异常但源、回显和延迟检查通过的回复接受数 |
| `maxicam_px4_sync_unmatched_echo/other_source` | 未匹配当前请求 / 非已选飞控组件的消息数 |
| `maxicam_px4_sync_reply_target_system/target_component/wire_len` | 最近已选飞控回复的原始目的地址和线上 payload 长度 |
| `maxicam_px4_sync_reply_echo_matched` | 最近回复是否精确匹配本机未完成请求 |
| `maxicam_px4_sync_reply_tc1_ns/ts1_ns/stm32_ns` | 最近已选飞控回复的远端时间、回显时间、STM32 处理时间，包含未匹配回显的回复 |
| `maxicam_px4_peer_sync_requests` | PX4 主动发送的对时请求数 |
| `maxicam_px4_attitude_frames/position_frames/gyro_frames` | 已选 PX4 组件的三类消息数 |
| `maxicam_camera_ready/sessions` | 相机应用链路就绪状态与启动会话数 |
| `maxicam_camera_sync_requests/replies/accepted` | 相机对时发送提交数、回复数、接受数 |
| `maxicam_camera_crc_errors/format_errors/frames/duplicate_frames` | 相机解析、坐标帧、重复帧计数 |
| `maxicam_attitude_history_count/position_history_count` | 可用于插值的历史样本数 |
| `maxicam_fused_count/rejected_sensor_samples/mount_valid` | 融合成功次数、测量拒绝次数、安装参数有效状态 |
| `maxicam_estimator_age_ms/attitude_age_ms` | 最近估计器状态、姿态消息年龄 |
| `maxicam_latest_attitude_px4_ns/latest_position_px4_ns` | 最新保留姿态与位置的 PX4 测量时间 |
| `maxicam_attempt_*` | 最近一次实际融合尝试，包括失败的尝试 |

下面的 clock 字段各有 PX4 与 camera 两组，例如 `maxicam_px4_sync_samples`、
`maxicam_camera_sync_samples`：

| 后缀 | 内容 |
|---|---|
| `samples`、`rejected`、`reject_reason` | 当前时钟状态的接受数、拒绝数、最近校验结果 |
| `pending_ns`、`last_good_ns`、`best_rtt_ns` | 未完成请求、最近成功时间、最佳往返延迟 |
| `request_local_ns` | 最近请求的 STM32 时间；可能已是下一次尚未完成的请求 |
| `echo_local_ns` | 最近回复回显的原请求时间，可与对应请求对照 |
| `remote_rx_ns`、`remote_tx_ns` | 最近回复中的远端时间；PX4 TIMESYNC 只有一个远端时刻，两列相同 |
| `reply_local_ns` | STM32 处理完整回复时的本地时间 |
| `last_rtt_ns` | 最近一次回复计算出的往返延迟；时间戳不合法时为 -1 |
| `sample_offset_ns` | 最近一次合法时间戳推算的候选偏移，可能因延迟/抖动被拒绝 |

`reject_reason`：0 最近接受；1 回显/时间戳/总耗时不合法；2 RTT 超过 40 ms；
3 延迟或偏移抖动过大。初始值同样为 0，须结合 samples、accepted 和回复时间判断。
时钟重置会清空该时钟字段；请求/接受累计计数保留到 STM32 再次初始化，
结合 `rx_gaps`、相机错误/重启/会话计数定位重置来源。

版本 2 中 `wrong_target` 是观测计数，不能单独解释成“回复被拒绝”。
对于 PX4 v1.14～v1.17，目的地址未初始化时该计数和 `compat_accepted` 可以同时增长。
回复仍必须来自已选 PX4 system/component、精确回显当前未完成请求，并满足原来的
时间戳、40 ms RTT、抖动等检查。回显不匹配不会消耗当前请求，也不会扰动已有时钟。

这些是 5 Hz 的状态快照，不是每一条对时事件单独一行。
快照由飞行任务发布，SD 任务只读取发布完成的数据，避免 64 位字段被更新一半；
遥测与诊断快照的 MCU 毫秒必须一致才写入该行。

## 图像与测量时间匹配

`maxicam_attempt_sequence` 为最近融合尝试序号，`attempt_status` 为该次结果；
`attempt_image_camera_ns` 是相机图像时间，`attempt_stm32_ns` 是融合尝试时的 STM32 时间，
`attempt_image_stm32_ns`、`attempt_image_px4_ns` 是映射到两端时钟的图像时间。
`attempt_attitude_before_px4_ns/after_px4_ns` 和
`attempt_position_before_px4_ns/after_px4_ns` 记录用于匹配图像的前后测量时刻。
精确命中一个样本时前后值相同；0 表示没有找到或未执行到该匹配步骤。

结果沿用原枚举：0 成功，1 未同步，2 图像时间无效/过期，3 姿态缺失，
4 位置缺失，5 向量无效。任务门槛与丢目标另看 `maxicam_fusion_status`。
航点门槛前不会调用实际目标融合，attempt 序号可以为 0；这不阻止对时日志采集。
可先使用 `maxicam_image_ns`、偏移及最新测量时间进行地面时序排查。

对静止目标的测量应满足：姿态、位置前后时间分别包围映射后的图像时间，
并通过原有样本间隔与新鲜度检查。失败日志不再只保留上一次成功图像时间。
本日志不把无效定位变为有效，也不测量真实曝光延迟。
图像时间仍为采集返回时刻加 `image_time_offset_ms` 的曝光估计，偏移需实测。

## 验证范围

导航测试覆盖原有对时与坐标行为、成功及失败的插值时间记录、发布快照，
CSV 列数对应、64 位整数精度和缓冲区边界。STM32 Debug 交叉编译通过。
没有完成实体 SD 卡写入、时序精度或飞行验证。
