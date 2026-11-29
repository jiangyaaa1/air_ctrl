# PX4 对时目的地址扩展兼容修复

## 原因和证据

本次 ULog 报告 `micoair743-v1.14.3`。对应 STM32 CSV（build_id=91e19d1a）
记录 446 次对时请求、445 条回复，其中 439 条被原目的地址校验拦截，接受 6 条。
6 个接受时刻之间最短也约 4.4 秒，超过 3 秒对时有效期，所以样本数始终不超过 1。
相机同步已成功，PX4 同步未成功；姿态/位置融合历史均为 0，813 次融合尝试全部失败。

MAVROS 2.17.0 的维护者变更记录明确说明：PX4 v1.14～v1.17 的 TIMESYNC 回复可能
没有初始化 target_system/target_component，按这两个字段过滤会丢弃本机请求的回复。
其修复同样采用已选飞控源 system/component 与待处理请求 ts1 匹配。

来源：
- https://index.ros.org/p/mavros/ （2.17.0，sys_time: check TIMESYNC target ids in the handler）
- https://github.com/mavlink/mavros/pull/2358

该已知兼容问题与本次版本和大量地址拒绝的现象一致。
此前 CSV 未包含 439 条被拒包的具体地址与回显值，不能把本次测试称为原始报文逐包回放。
新日志已增加这几项原始字段，用于设备上的再次验证。

## 修改后的回复判定

1. MAVLink 帧 CRC 通过，消息为 TIMESYNC。
2. 消息源 system/component 必须与已选 PX4 相同。
3. tc1 必须大于 0，且 ts1 精确等于本机尚未完成请求的时间戳。
4. 沿用原时间戳边界、100 ms 总耗时、40 ms RTT 与延迟/偏移抖动检查。
5. 一个请求只接受一次回复；重复、过期或其他请求的回复不消耗当前待处理请求。

回复目的地址只记录诊断；发送请求仍定向至选定 PX4。
日志版本升为 2，在已有列后增加 10 列，补录目的地址、回显、线上长度和兼容接受计数。
当旧 PX4 返回异常目的地址时，`maxicam_px4_sync_wrong_target` 仍可增长，
应同时查看 `maxicam_px4_sync_compat_accepted`、`maxicam_px4_sync_accepted` 和同步标志。

## 应用到原 STM32 工程

当前工具环境不能直接写入原工程目录。电脑普通终端执行：

```bash
python3 "/home/jhh/文档/ChatGPT/air_ctrl/artifacts/apply_px4_timesync_fix.py"
```

脚本会检查冲突，先备份，再更新 `/home/jhh/code/stm32/air_ctrl` 并编译。
随后在原工程结束旧调试，运行已有“STM32: 下载并连续运行 (J-Link)”烧录。
本次修复不需要重编译 MaixCAM，也不需要修改 PX4 固件。

保持未解锁运行至少 30 秒，检查：

- `g_flight_safety.nav_px4_sync` 变为 1 并持续有效；
- `g_nav_diag.px4_accepted` 持续增加；若目的地址异常，`px4_compat_accepted` 同时增加；
- 姿态和位置报文存在时，`g_nav_fusion.attitude_count/position_count` 开始积累；
- `g_flight_safety.nav_camera_sync` 继续为 1；
- 下载本次新生成 CSV，确认 `maxicam_sync_log_version=2`。

真实目标融合仍在原航点门槛满足后启用；地面对时验收时 fused_count 可以为 0。
接近速度、飞行参数、任务配置和高度保护逻辑由原工程配置决定。
本次对时修复不代表日志中其他高度保护、航向有效性和电池问题已解决。

## 验证范围

- 主机测试通过真实 MAVLink 编码、解析和 flight_receive 接收路径。
- 验证异常目的地址、16/17/18 字节 payload、MAVLink 1/2 与尾零裁剪。
- 验证其他 system/component、回显不匹配、旧回复、重复回复、CRC 错误和 RTT 超限不被接受。
- 使用本次 445 条回复 / 439 次地址不匹配的计数与 6 个正常回复的时间分布建立模拟回归。
  旧逻辑接受 6 条、最大样本数 1；修复后接受 445 条，第三个样本后同步有效，并完成坐标融合。
  地址异常值是模拟构造的，不是未保存的原始目的地址。
- ASan/UBSan、CSV 的 75 列对应、64 位整数精度、缓冲区边界与 STM32 Debug 交叉编译通过。

尚未烧录到实体设备，实际对时锁定与原始目的地址仍需通过上述地面记录确认。
