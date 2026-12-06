# CH572Q BLE ⇄ UART 透传固件（MounRiver Studio II 工程）

基于 WCH 官方 **CH572EVT V1.5** SDK 的 BLE 从机透传工程：手机/主机通过 BLE 写入的数据原样从串口发出，串口收到的数据通过 BLE Notify 回传，无自定义帧头，双向透明。

- MCU：CH572Q（CH572/CH570 系列，RV32IMBC，256KB Flash / 12KB SRAM）
- 协议栈：`libCH572BLE_PERI.a` + `CH572BLEPeri_LIB.h`（随工程提供）
- 工具链：MounRiver Studio II（内置 WCH RISC-V GCC12）

---

## 1. 目录结构

```
CH572Q_BLE_UART/
├── App/                         应用层（本工程新增）
│   ├── include/
│   │   ├── app_config.h         全部可配置参数（波特率/引脚/缓冲/UUID/看门狗）
│   │   ├── app_ringbuf.h        环形缓冲区接口
│   │   ├── app_uart.h           串口驱动接口
│   │   └── app_ble.h            BLE 透传服务接口
│   ├── app_main.c               主函数、时钟、看门狗、主循环
│   ├── app_uart.c               串口中断收发 + 收发缓冲
│   ├── app_ringbuf.c            单生产者/单消费者环形缓冲
│   └── app_ble.c                GAP/GATT、广播、连接管理、Notify 调度
├── HAL/                         WCH HAL（MCU.c / RTC.c / SLEEP.c + 头文件）
├── StdPeriphDriver/             WCH 标准外设库（按需裁剪，见下）
├── Startup/startup_CH572.S      启动文件与中断向量
├── Ld/Link.ld                   链接脚本（Flash 240KB / RAM 12KB）
├── RVMSIS/core_riscv.h          内核头文件
├── LIB/                         BLE 协议栈库与头文件
├── .project / .cproject         Eclipse/CDT 工程描述（MRS 兼容）
├── CH572Q_BLE_UART.wvproj       MRS2 工程清单（芯片、编译、烧录、调试配置）
└── .template                    芯片/烧录模板信息
```

`StdPeriphDriver` 只保留本工程实际使用的源文件：`CH57x_clk.c`、`CH57x_flash.c`、`CH57x_gpio.c`、`CH57x_pwr.c`、`CH57x_sys.c`、`CH57x_timer.c`、`CH57x_uart.c`，头文件为全量。

---

## 2. 编译

> 完整的环境准备、编译、烧录与排障步骤见 [编译与烧录说明.md](./编译与烧录说明.md)。

1. 用 MounRiver Studio II 打开本工程目录（`CH572Q_BLE_UART.wvproj` 所在目录）。
2. 确认工程芯片为 `CH572Q`、工具链为 WCH RISC-V GCC12。
3. 直接 Build，输出 `obj/CH572Q_BLE_UART.elf` / `.hex`。

工程已写入的编译配置：

| 配置项 | 值 | 说明 |
| --- | --- | --- |
| `BLE_BUFF_MAX_LEN` | `100` | 决定 ATT_MTU=96、单包 Notify 93 字节；改大需评估 12KB SRAM |
| 优化 | `-Os` + `-ffunction-sections -fdata-sections` + `--gc-sections` | 体积优先 |
| 语言 | gnu99 | |
| 链接库 | `CH572BLE_PERI`（`LIB/`） | |
| 链接脚本 | `Ld/Link.ld` | |

> 修改 `BLE_BUFF_MAX_LEN` 时，`app_config.h` 中的 `APP_BLE_RX_MAX` / `APP_BLE_NOTIFY_MAX`
> 会自动跟随，无需改代码；但需同时确认 RAM 余量（建议不超过 130）。

---

## 3. 硬件连接

默认串口：**TXD = PA3，RXD = PA2，115200 8N1**。

| CH572Q | 对端设备 |
| --- | --- |
| PA3 (TXD) | MCU/模块 RXD |
| PA2 (RXD) | MCU/模块 TXD |
| GND | GND |
| VCC（3.3V 或 5V，芯片内置 LDO5V） | 电源 |

注意：

- PA2/PA3 与两线调试口复用，工程中 `APP_UART_DISABLE_DEBUG_IO = TRUE` 会关闭调试口以释放引脚。
  如需保留调试，请在 [`app_config.h`](file:///C:/Users/Administrator/Documents/Trae-CN/temp_20261129_01/CH572Q_BLE_UART/App/include/app_config.h)
  中改用其它引脚组合（`UART_TX_REMAP_*` / `UART_RX_REMAP_*` 与对应 `bTXD_x` / `bRXD_x` 必须成对修改），并把该宏置 `FALSE`。
- 串口为 TTL 电平，不要直接接 RS-232 电平。

---

## 4. BLE 协议

128 位 UUID（兼容 Nordic UART Service 的通用上位机，如 nRF Connect、Serial Bluetooth Terminal）：

| 角色 | UUID | 属性 |
| --- | --- | --- |
| Service | `6E400001-B5A3-F393-E0A9-E50E24DCCA9E` | 广播中包含 |
| RX（主机→串口） | `6E400002-B5A3-F393-E0A9-E50E24DCCA9E` | Write / Write Without Response |
| TX（串口→主机） | `6E400003-B5A3-F393-E0A9-E50E24DCCA9E` | Notify（需写 CCCD 0x0001） |

- 设备名：`CH572Q-BLE-UART`（`APP_BLE_DEVICE_NAME` 可改，上限 20 字符）
- 广播间隔 100ms，连接后延时 500ms 请求 7.5–15ms 连接间隔，800ms 后请求 2M PHY
- 支持 Just Works 配对与绑定（无密钥、无 MITM），安卓系统蓝牙可直接配对连接；绑定信息存于 SNV。如需提高安全等级，请配置 `GAPBOND_PERI_MITM_PROTECTION` 并在属性表加权限
- MTU：默认 23，主机发起 MTU 协商后最高 96（受 `BLE_BUFF_MAX_LEN` 限制）
- 数据无帧头、无校验，BLE 与 UART 字节流一一对应；分包边界不对应用户协议边界

---

## 5. 可靠性设计

- **双向环形缓冲**：串口↔BLE 各 1KB，中断只做搬运，协议栈任务负责发送
- **溢出保护**：缓冲区满时丢弃新数据并计数（`app_uart_rx_dropped()` / `app_uart_tx_dropped()`），不会死锁或越界
- **断连处理**：断开时停止发送定时器、清空未发送的串口数据、自动重新广播
- **看门狗**：IWDG 约 2s 溢出复位，主循环喂狗；协议栈异常卡死可自恢复
- **发送节流**：每 5ms 轮询一次，单次最多 4 包；协议栈缓冲不足时下一轮再发，不阻塞主循环
- **Flash 保护**：启动即 `FlashLock()`，避免误写代码区

---

## 6. 量产注意事项

1. **MAC 地址**：默认 `BLE_MAC = FALSE`，使用芯片出厂唯一 MAC，无需逐台烧录；若必须自定义，置 `TRUE` 并保证不重复。
2. **SNV 区**：`BLE_SNV_ADDR = 0x3B000`（最后 1KB），应用代码不得占用；链接脚本已限制代码区 240KB。
3. **代码保护**：量产时通过 WCH-LinkUtility / ISP 工具使能读保护，防止固件被读出。
4. **吞吐**：115200 连续满速时 BLE 侧可能跟不上（尤其 iOS 连接间隔较大）。建议：
   - 上位机把 MTU 协商到 96，并开启 2M PHY；
   - 业务层做应答/流控，或降低波特率到 57600；
   - 需要更高吞吐时提高 `BLE_BUFF_MAX_LEN` 并评估 RAM。
5. **电源/射频**：按《蓝牙芯片的电路及PCB设计的重要注意事项》布局，天线净空、地平面完整；5V 供电时注意 LDO5V 散热。
6. **上电时序**：串口对端若在芯片启动前发送数据会丢失，必要时在协议层加重传。

---

## 7. 二次开发入口

| 需求 | 修改位置 |
| --- | --- |
| 改波特率/引脚 | `App/include/app_config.h` |
| 改设备名/广播间隔/连接参数 | `App/include/app_config.h` |
| 改 UUID | `App/app_ble.c` 顶部 `appBleServUUID` / `appBleRxUUID` / `appBleTxUUID`（小端序） |
| 改缓冲区大小 | `APP_UART_TO_BLE_BUF_SIZE` / `APP_BLE_TO_UART_BUF_SIZE`（2 的幂） |
| 业务层协议处理 | `appBle_WriteAttrCB()`（主机下行）与 `appBle_NotifyPoll()`（串口上行） |

---

## 8. 验证情况与对 SDK 的改动

- 已用 Clang 对 `App/` 全部源码做 `-std=gnu99 -Wall -Wextra -Werror` 的语法/类型/告警检查：
  **0 error，0 warning**；对裁剪后的 `HAL/`、`StdPeriphDriver/` 源码做同样检查同样无告警
  （仅 `CH57x_flash.c` 中的 RISC-V 专用寄存器绑定 `asm("s0")` 无法在 x86 主机目标下检查）。
- 本机未安装 WCH RISC-V GCC12，因此**未执行最终链接与 MRS2 内构建**；首次导入后直接 Build 即可，
  如出现与芯片型号相关的提示，将工程芯片选择为同系列 `CH572D` 不影响编译与运行。
- 对 SDK 仅做了一处等价修改：`StdPeriphDriver/CH57x_sys.c` 中 `_sbrk()` 的
  `return NULL - 1;` 改为 `return (void *)(-1);`，消除 `int` 隐式转指针告警，行为不变。

---

## 9. 版本

- V1.0：首个版本，基础透传 + 环形缓冲 + 看门狗 + 断连恢复，基于 CH572EVT V1.5 生成。
