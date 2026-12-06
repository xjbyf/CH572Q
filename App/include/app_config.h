/********************************** (C) COPYRIGHT *******************************
 * File Name          : app_config.h
 * Version            : V1.0
 * Date               : 2026-11-29
 * Description        : CH572Q BLE-UART 透传工程编译期配置
 *
 * 功能概述：
 *   集中存放本工程所有可调参数（串口、缓冲区、BLE、看门狗），
 *   修改后重新编译即可生效，应用代码中不再出现“魔法数字”。
 *
 * 注意事项：
 *   1. 所有参数均带取值范围/单位说明，改动前请阅读对应注释。
 *   2. APP_BLE_RX_MAX / APP_BLE_NOTIFY_MAX 依赖 CONFIG.h 中的 BLE_BUFF_MAX_LEN，
 *      本工程在 .cproject / .wvproj 中通过 -DBLE_BUFF_MAX_LEN=100 覆盖默认值（27），
 *      对应 ATT_MTU = 96、单包有效载荷 93 字节。
 *   3. 缓冲区大小必须是 2 的整数次幂，否则环形缓冲区的掩码计算会出错。
 *******************************************************************************/
#ifndef __APP_CONFIG_H
#define __APP_CONFIG_H

#include "CONFIG.h"

/* ========================================================================== */
/*                              串口配置                                       */
/* ========================================================================== */

/**
 * @brief 串口波特率（8 数据位、1 停止位、无校验）
 * @note  芯片主频 100MHz，UART 分频误差 < 0.1%，115200 及以下均可稳定通信。
 *        若对端设备速率较低（如 9600、57600），直接修改此处即可。
 */
#define APP_UART_BAUDRATE            115200u

/**
 * @brief 串口引脚重映射
 * @note  TX/RX 的 REMAP 宏与 GPIO 宏必须成对修改，否则会出现“配置了 A 引脚、
 *        实际驱动 B 引脚”的问题。默认 TXD=PA3、RXD=PA2，与 WCH 官方例程一致。
 *
 *        可选组合（REMAP / GPIO）示例：
 *          PA3 / PA2 : UART_TX_REMAP_PA3 / UART_RX_REMAP_PA2, bTXD_0 / bRXD_0
 *          PA9 / PA8 : UART_TX_REMAP_PA9 / UART_RX_REMAP_PA8, bTXD_5 / bRXD_5
 */
#define APP_UART_TX_REMAP            UART_TX_REMAP_PA3
#define APP_UART_RX_REMAP            UART_RX_REMAP_PA2
#define APP_UART_TX_GPIO             bTXD_0
#define APP_UART_RX_GPIO             bRXD_0

/**
 * @brief 是否关闭两线调试口
 * @note  PA2/PA3 与 SWD 调试口复用，使用默认引脚时必须置 TRUE 才能正常收发。
 *        量产固件建议保持 TRUE；研发阶段若需保留调试，可改用其它引脚组合
 *        并把此宏改为 FALSE。
 */
#define APP_UART_DISABLE_DEBUG_IO    TRUE

/* ========================================================================== */
/*                              缓冲区配置                                     */
/* ========================================================================== */

/**
 * @brief 串口 -> BLE 方向缓冲区大小（字节）
 * @note  必须是 2 的整数次幂，实际可用容量为 SIZE-1。
 *        该缓冲区用于吸收串口突发数据，等待 BLE 连接间隔到达后分包发出。
 *        12KB SRAM 下建议 1KB；增大可抗更长突发，但需同步评估 RAM 余量。
 */
#define APP_UART_TO_BLE_BUF_SIZE     1024u

/**
 * @brief BLE -> 串口方向缓冲区大小（字节）
 * @note  必须是 2 的整数次幂，实际可用容量为 SIZE-1。
 *        主机一次写入的数据先进入该缓冲区，再由 UART 发送中断搬入 FIFO，
 *        从而避免在 BLE 回调中长时间阻塞。
 */
#define APP_BLE_TO_UART_BUF_SIZE     1024u

/* ========================================================================== */
/*                              BLE 配置                                       */
/* ========================================================================== */

/**
 * @brief GAP 设备名
 * @note  长度上限为 GAP_DEVICE_NAME_LEN-1（本 SDK 为 20 个字符），
 *        超长会被截断。同时会写入扫描响应包，主机扫描时可见。
 */
#define APP_BLE_DEVICE_NAME          "CH572Q-BLE-UART"

/**
 * @brief 启动时清除所有配对绑定信息
 * @note  仅用于更换固件/更换手机后清理历史密钥：
 *        置 1 编译烧录，上电一次即可清空设备端绑定（SNV）；
 *        随后必须改回 0 重新烧录，否则每次上电都会丢失绑定，
 *        手机侧仍保存旧密钥，重连时会提示“PIN码或密钥不正确”。
 *        量产固件必须为 0。
 */
#ifndef APP_BLE_ERASE_BONDS_ON_BOOT
#define APP_BLE_ERASE_BONDS_ON_BOOT  0
#endif

/**
 * @brief 广播间隔
 * @note  单位 625us；160 = 100ms。间隔越小越容易被发现，但功耗越高。
 *        量产建议 100~500ms；配网/调试阶段可临时改为 32（20ms）。
 */
#define APP_BLE_ADV_INTERVAL         160u

/**
 * @brief 期望的最小/最大连接间隔
 * @note  单位 1.25ms。6 = 7.5ms，12 = 15ms。
 *        Android 一般可接受 7.5ms；iOS 会强制不低于 15ms，属正常现象。
 *        连接建立 500ms 后由从机发起参数更新请求。
 */
#define APP_BLE_MIN_CONN_INTERVAL    6u      /* 7.5ms  */
#define APP_BLE_MAX_CONN_INTERVAL    12u     /* 15ms   */

/**
 * @brief 从机延迟（可跳过多少个连接事件不响应）
 * @note  透传业务要求低延迟，固定为 0。
 */
#define APP_BLE_SLAVE_LATENCY        0u

/**
 * @brief 连接超时时间
 * @note  单位 10ms；400 = 4s。需满足：
 *        timeout > (1 + slaveLatency) * maxInterval * 2。
 */
#define APP_BLE_CONN_TIMEOUT         400u    /* 4s     */

/**
 * @brief 连接建立后发起连接参数更新的延时（ms）
 * @note  等主机完成服务发现后再请求，成功率更高。
 */
#define APP_BLE_PARAM_UPDATE_DELAY   500u

/**
 * @brief 连接建立后请求 2M PHY 的延时（ms）
 * @note  2M PHY 可将空口速率翻倍；若主机不支持会自动保持 1M，不影响通信。
 */
#define APP_BLE_PHY_UPDATE_DELAY     800u

/**
 * @brief 串口 -> BLE 方向的发送轮询周期（ms）
 * @note  由 TMOS 定时器周期触发，把接收缓冲区的数据通过 Notify 发出。
 *        5ms 小于常见连接间隔，可保证每个连接事件都有数据可发。
 */
#define APP_BLE_TX_POLL_MS           5u

/**
 * @brief 单次轮询最多发送的 Notify 包数
 * @note  用于限制单次占用协议栈的时间，避免影响 BLE 事件处理；
 *        协议栈缓冲区不足时会提前退出，剩余数据下一轮继续发送。
 */
#define APP_BLE_TX_BURST             4u

/**
 * @brief 单次 BLE 写操作允许的最大字节数（ATT 属性值上限）
 * @note  由协议栈缓冲区长度推导：BLE_BUFF_MAX_LEN - 4。
 *        默认 100-4 = 96 字节，与 ATT_MTU-3 对应。
 */
#define APP_BLE_RX_MAX               ((uint16_t)(BLE_BUFF_MAX_LEN - 4))

/**
 * @brief 单次 Notify 允许的最大有效载荷
 * @note  由协议栈缓冲区长度推导：BLE_BUFF_MAX_LEN - 4 - 3（ATT 头 3 字节）。
 *        默认 100-7 = 93 字节。
 */
#define APP_BLE_NOTIFY_MAX           ((uint16_t)(BLE_BUFF_MAX_LEN - 7))

/* ========================================================================== */
/*                              看门狗配置                                     */
/* ========================================================================== */

/**
 * @brief 独立看门狗重载值
 * @note  IWDG 时钟为 LSI 32768Hz，预分频 IWDG_PR_64 时计数频率 512Hz，
 *        重载值 1024 对应约 2s 溢出复位。
 *        主循环每轮喂狗；若协议栈或业务代码卡死超过 2s，芯片自动复位。
 *        调整公式：超时时间(s) = APP_IWDG_RELOAD / 512。
 */
#define APP_IWDG_RELOAD              1024u

/* ========================================================================== */
/*                              版本信息                                       */
/* ========================================================================== */

#define APP_FW_VERSION_MAJOR         1u   /* 主版本号：不兼容变更时递增 */
#define APP_FW_VERSION_MINOR         0u   /* 次版本号：兼容性功能/修复时递增 */

#endif /* __APP_CONFIG_H */
