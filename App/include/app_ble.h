/********************************** (C) COPYRIGHT *******************************
 * File Name          : app_ble.h
 * Version            : V1.0
 * Date               : 2026-11-29
 * Description        : BLE 从机透传服务接口
 *
 * 服务定义（128 位 UUID，兼容 Nordic UART Service 的通用上位机）：
 *   Service : 6E400001-B5A3-F393-E0A9-E50E24DCCA9E
 *   RX 特征 : 6E400002-B5A3-F393-E0A9-E50E24DCCA9E  Write / Write Without Response
 *   TX 特征 : 6E400003-B5A3-F393-E0A9-E50E24DCCA9E  Notify
 *
 * 使用说明：
 *   1. 在 GAPRole_PeripheralInit() 之后调用 app_ble_init()。
 *   2. 初始化完成后自动开始广播，主机连接并打开 Notify 后即可双向透传。
 *   3. 其余查询接口用于产品自检/日志，不参与数据通路。
 *******************************************************************************/
#ifndef __APP_BLE_H
#define __APP_BLE_H

#include <stdint.h>

/**
 * @brief  初始化 BLE 应用层
 * @return none
 * @note   完成 TMOS 任务注册、GAP 从机参数、GATT 服务注册、广播数据配置，
 *         并通过 APP_START_DEVICE_EVT 事件启动从机设备。
 *         必须在 GAPRole_PeripheralInit() 之后、主循环之前调用。
 */
void app_ble_init(void);

/**
 * @brief  查询当前连接状态
 * @return TRUE 已连接；FALSE 未连接（广播中或空闲）
 * @note   仅反映协议栈记录的连接句柄，不代表主机已打开 Notify。
 */
uint8_t app_ble_connected(void);

/**
 * @brief  查询当前协商的 ATT_MTU
 * @return ATT_MTU 值（默认 23，协商后最大为 APP_BLE_NOTIFY_MAX + 3）
 * @note   单包 Notify 有效载荷 = MTU - 3，且不超过 APP_BLE_NOTIFY_MAX。
 */
uint16_t app_ble_mtu(void);

#endif /* __APP_BLE_H */
