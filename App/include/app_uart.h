/********************************** (C) COPYRIGHT *******************************
 * File Name          : app_uart.h
 * Version            : V1.0
 * Date               : 2026-11-29
 * Description        : 串口驱动接口（中断收发 + 双向环形缓冲）
 *
 * 使用说明：
 *   1. 上电后调用 app_uart_init()，之后串口即可自动收发。
 *   2. BLE -> 串口方向：在 BLE 写属性回调中调用 app_uart_write()。
 *   3. 串口 -> BLE 方向：由 BLE 发送轮询调用 app_uart_read()。
 *   4. 所有接口均不阻塞，可在中断/任务上下文中安全调用（注意注释中的限制）。
 *******************************************************************************/
#ifndef __APP_UART_H
#define __APP_UART_H

#include <stdint.h>

/**
 * @brief  初始化串口
 * @return none
 * @note   完成 GPIO 模式、引脚重映射、8N1、波特率、FIFO 触发深度与中断配置；
 *         需在 BLE 协议栈初始化之前调用。
 */
void app_uart_init(void);

/**
 * @brief  BLE -> 串口：写入待发送数据
 * @param  data 数据首地址，不能为 NULL
 * @param  len  数据长度，必须大于 0
 * @return 实际接受（放入发送缓冲区）的字节数，0 表示参数非法或缓冲区已满
 * @note   非阻塞；未接受的字节被丢弃并计入统计值。可在 BLE 回调中直接调用。
 */
uint16_t app_uart_write(const uint8_t *data, uint16_t len);

/**
 * @brief  串口 -> BLE：读取待发送数据
 * @param  dst     目标缓冲区首地址，不能为 NULL
 * @param  max_len 本次最多读取的字节数
 * @return 实际读取的字节数，0 表示当前无数据
 * @note   只能在 TMOS 任务上下文（非中断）中调用。
 */
uint16_t app_uart_read(uint8_t *dst, uint16_t max_len);

/**
 * @brief  查询串口 -> BLE 方向待发送字节数
 * @return 接收缓冲区中已缓存的字节数
 * @note   用于判断是否需要发起 Notify，不改变缓冲区状态。
 */
uint16_t app_uart_rx_available(void);

/**
 * @brief  清空串口 -> BLE 方向的接收缓冲区
 * @return none
 * @note   在 BLE 断开连接时调用，避免下次连接收到过期数据。
 */
void app_uart_rx_flush(void);

/**
 * @brief  获取串口接收溢出丢弃字节数
 * @return 累计丢弃字节数（掉电清零）
 * @note   用于诊断串口速率与 BLE 吞吐是否匹配。
 */
uint32_t app_uart_rx_dropped(void);

/**
 * @brief  获取 BLE 下行溢出丢弃字节数
 * @return 累计丢弃字节数（掉电清零）
 * @note   主机下发速度超过串口发送能力时该值会增长。
 */
uint32_t app_uart_tx_dropped(void);

#endif /* __APP_UART_H */
