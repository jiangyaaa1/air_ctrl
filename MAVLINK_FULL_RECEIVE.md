# MAVLink 完整载荷接收与解码

接收解析器已支持 255 字节载荷、MAVLink 2 的完整 24 位消息 ID，以及
MAVLink Common 中 205 种消息的 CRC_EXTRA。长包会完整保存并校验，不再因为
超过 64 字节而跳过。CRC 不通过的包不会交给业务层。

固件解码定义来自随项目提供的标准 Common C 头文件。Web 的字段定义与 C
头文件从同一组 XML 生成，不依赖运行时安装 pymavlink。

## 在代码中使用解码结果

`flight_receive()` 里的 `MavMessage m` 已通过 CRC 校验，可以这样解码：

```c
#include "mavlink_decode.h"

if (m.msgid == MAVLINK_MSG_ID_ODOMETRY) {
  mavlink_odometry_t odometry;
  if (mav_decode_odometry(&m, &odometry)) {
    /* time_usec、x/y/z、q、vx/vy/vz、角速度、协方差、坐标系等 */
  }
}

/* 其他 Common 消息使用同一转换入口和对应标准解码函数。 */
if (m.msgid == MAVLINK_MSG_ID_AUTOPILOT_VERSION) {
  mavlink_message_t native;
  mavlink_autopilot_version_t version;
  if (mav_decode_native(&m, &native)) {
    mavlink_msg_autopilot_version_decode(&native, &version);
  }
}
```

新增消息的接收和解码用于诊断记录；原有起飞、航点、位置和视觉融合的数据
来源没有因此改变。是否用于控制还需要处理发送者、时效和坐标系。

## 查看完整字段

重启 Web 服务、烧录新固件后，进入“接收数据 → 记录与导出 MAVLink”，
开始记录并下载日志包：

- `frames.jsonl`：原始接收字节经电脑独立 CRC 校验后的全部已知字段。
- `stm32_frames.jsonl`：STM32 实际接收校验的消息及完整字段。
- `raw_rx.bin`：接收原始字节，包括尚无消息定义的自定义消息。
- `summary.json`：电脑与固件解析结果的比较、CRC 和记录缺口统计。

新解析记录使用类型 4，保存 3 字节消息 ID 和最多 255 字节载荷。
Web 导入器仍能读取原来的类型 2 短包记录；Flash 导出的分块可以跨越记录边界。
SD 导航 CSV 继续记录原来的任务遥测列，完整消息字段在上述 MAVLink 诊断包中。

未知自定义消息没有 CRC_EXTRA 定义，保留原始字节但不会冒充校验成功。
带签名消息保持原有策略：完整读完签名，不把未认证数据交给控制业务。

## 验证

- `ctest --test-dir build/host-tests --output-on-failure`
- `python3 tests/test_mavlink_interop.py /tmp/air_ctrl_mavlink_full.so`
  （共享库构建命令见该文件开头；此独立编码器测试需要 pymavlink 2.4.49）
- `cmake --build --preset Debug`

已验证 Common 205/205 消息从独立编码器到 C 接收、RAM 记录、Web 字段解码
完全一致，包括 255 字节 ENCAPSULATED_DATA、233 字节 ODOMETRY 和
AUTOPILOT_VERSION。另覆盖长包后的心跳、CRC 错误、签名尾部、未知消息、
零尾裁剪、24 位 ID、日志跨块和旧记录导入。尚未烧录或进行实机串口验证。
