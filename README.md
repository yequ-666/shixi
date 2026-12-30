# 课题2：地质样品运输监控终端（code1 优化版）

> 对应《大四嵌入式培训课程_三款定位终端_地质勘探版.docx》课题方向 2。
> 目标板：FS6818 (S5P6818, ARM Linux)，交叉编译工具链 `arm-none-linux-gnueabi-gcc`。

本目录是对 `code/` 的优化版本，主要改动：

1. **协议库替换**：弃用旧的 `protocol.c/protocol.h`（V2.0，无 7E/7D 转义、无半包/粘包、下行需手工应答），
   统一改用 `proto/` 目录交付的 **`proto.c` / `proto.h`（V2.1）**，自动处理转义、半包/粘包/坏帧跳过，
   并提供下行统一应答 `proto_handle_down()`。
2. **平台/终端配置**：IP `120.27.12.200`、端口 `15343`（设备协议 TCP 端口，非 15342）；
   终端手机号 `015908432923`（左补 0 到 12 位）、终端 ID `000000000014`。
3. **收包逻辑简化**：`net.c` 用 `proto_parse()` 循环拆帧，删除手写的“按 7E..7E 切分 + 手工校验”逻辑。
4. **下行应答简化**：`proto_handle_down()` 统一生成 0x0001/0x0019 应答，业务侧只负责驱动外设。

## 一、终端身份与平台配置（`common.h`）

| 项 | 值 | 说明 |
| --- | --- | --- |
| 平台 IP | `120.27.12.200` | `SERVER_IP` |
| 设备协议端口 | `15343` | `SERVER_PORT` |
| 终端手机号 | `015908432923` | `TERM_PHONE` → BCD `01 59 08 43 29 23` |
| 终端 ID | `000000000014` | `TERM_ID` → BCD `00 00 00 00 00 14` |

BCD 字节写死在 `main.c` 的 `proto_init()`（`TERM_PHONE_BCD` / `TERM_ID_BCD`）。
换终端时只需改 `common.h` 里的两个宏字符串 + 对应 BCD 宏。

## 二、课题要求与实现对照

| 课题要求 | 实现 |
| --- | --- |
| 温度采集并上传 | `device.c` 的 `temp_read_100()` I2C 读 LM75(0x4f)，`temp_thread` 周期采样，`upload_status()` 以 0x0200 附加项 `0xE1` 上报 |
| 联动风扇调控 | 越上限自动开风扇、越下限关风扇；`fan_auto` 区分自动/平台手动(0x8812) |
| 温度越界报警并上传 | 越界置 `temp_alarm`，0x0200 报警位 `bit15`(ALM_BUZZER)，驱动 `/dev/beep` |
| 光电开关检测箱门 | `door_read_state()` 阻塞读 `/dev/light_E`(边沿触发)，开关门变化以 0x0200 状态位 `bit22`(ST_SAMPLE_DOOR) 上报；长时间开门检测由 `temp_thread` 周期轮询 |
| 长时间开门平台下发报警 | 平台下发 0x8811：`1` 报警 `0` 解除，关门本地同步解除 |

## 三、文件结构

```
code1/
├── main.c           主程序：线程调度 + 命令行 + 数码管显示页 + proto_init
├── common.h         公共定义：设备节点、平台/终端配置、全局状态、业务参数
├── proto.h/.c       通信协议库(V2.1)：组帧/解析/转义/校验/下行统一应答
├── device.h/.c      硬件封装：LED/蜂鸣器/风扇/LM75/光电开关/数码管/按键
├── net.h/.c         网络：TCP 上报 + proto_parse 收包 + proto_handle_down 应答 + GPS + uppath
├── history_path.txt 预存历史路径坐标(供 uppath 回放)
├── Makefile         交叉编译 / PC 模拟
└── README.md        本说明
```

## 四、协议要点（V2.1，来自 proto/）

报文结构：`7E | 消息头(22B) | 消息体 | 校验码(1B) | 7E`；校验码为从消息 ID 首字节起逐字节异或；
发送前对 7E→7D 02、7D→7D 01 转义。

本终端用到的消息：
- 上行：`0x0001` 通用应答、`0x0002` 心跳、`0x0019` 温度阈值应答、`0x0200` 位置报警汇报；
- 下行：`0x8001` 平台应答、`0x8811` 箱门开报警、`0x8812` 风扇开关、`0x8813` 电话号码、
  `0x8816` 准入认证、`0x8817` 解锁/锁车、`0x8818` 作业状态、`0x8819` 温度阈值设置。

关键字段：
- 0x0200 报警标志(DWORD)：`ALM_BUZZER`(bit15) 蜂鸣器；状态(DWORD)：`ST_LOCATED`(bit1)、
  `ST_SAMPLE_DOOR`(bit22)、`ST_FAN`(bit23)、`ST_SOUTH`(bit2)、`ST_WEST`(bit3)；
- 附加项 `0xE1`：样品箱温度(有符号 1/100℃ 补码，12.50℃=0x04E2、-6.00℃=0xFDA8)；
- 经纬度：度×10^6 取整后大端 DWORD 上报，南纬/西经用状态位表示并取绝对值。

## 五、编译与运行

### 目标板（FS6818 ARM Linux）
```bash
make                 # 使用 arm-none-linux-gnueabi-gcc 交叉编译
# 将生成的 sample_transport_terminal 拷贝到实验箱执行
```

### PC 模拟调试（无硬件，Linux 主机）
```bash
make sim             # 用本机 gcc 编译并定义 SIMULATION 宏
./sample_transport_terminal
```
模拟模式下：温度在阈值附近波动、门每 25 秒翻转、GPS 返回固定坐标、
上报报文以十六进制打印到控制台。

### 协议库单元自测
`proto.c` 为纯 C（仅依赖 `stdint.h`/`string.h`），其 103 项回归测试与测试入口
在上级 `code/proto/`（`proto_test.c` + `main.c`）：
```bash
cd ../code/proto && make test        # 103 项断言 ALL PASS
```

## 六、设备与驱动对应

| 功能 | 设备节点 | 驱动来源 |
| --- | --- | --- |
| RGB 状态指示灯 | `/dev/led` | sources/14.fs6818_led |
| 蜂鸣器 | `/dev/beep` | Arduino_driver/beep_driver |
| 风扇 | `/dev/dc_motor` | Arduino_driver/dc_motor_driver |
| 温度传感器 | `/dev/i2c-2` (LM75 0x4f) | Arduino_driver/lm75_app |
| 光电开关(箱门) | `/dev/light_E` | Arduino_driver/light_electric_driver |
| LED 数码管 | `/dev/zlg72128-0` | sources/19.zlg72128 |
| 按键 | `/dev/input/event0` | sources/19.zlg72128/app |
| GPS / 4G | `/dev/ttyUSB1`、`/dev/ttyUSB2` | sources/20.Farsight_gprs_test_ec20_v.1 |

> 运行前需先在实验箱上 `insmod` 相应驱动（led/beep/dc_motor/light_E/zlg72128 等）。
