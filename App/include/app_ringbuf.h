/********************************** (C) COPYRIGHT *******************************
 * File Name          : app_ringbuf.h
 * Version            : V1.0
 * Date               : 2026-11-29
 * Description        : 单生产者/单消费者环形缓冲区（中断与主循环之间传递数据）
 *
 * 适用场景：
 *   一个上下文只写（生产者），另一个上下文只读（消费者），例如：
 *     - UART 接收中断写 / BLE 任务读
 *     - BLE 任务写 / UART 发送中断读
 *
 * 并发约定（必须遵守）：
 *   1. 同一时刻只能有一个生产者调用 put，只能有一个消费者调用 get。
 *   2. 生产者只修改 head，消费者只修改 tail，因此无需关中断/加锁。
 *   3. flush() 会修改 tail，只能由消费者调用。
 *   4. 只要不违反以上约定，本模块在中断与主循环之间使用是安全的。
 *
 * 容量说明：
 *   预留 1 字节用于区分“空”和“满”，因此 size 为 N 时实际可缓存 N-1 字节。
 *******************************************************************************/
#ifndef __APP_RINGBUF_H
#define __APP_RINGBUF_H

#include <stdint.h>

/**
 * @brief 环形缓冲区控制块
 */
typedef struct
{
    uint8_t *buf;               /* 存储区首地址，由调用者提供，生命周期需覆盖使用期 */
    uint16_t size;              /* 存储区大小，必须是 2 的整数次幂 */
    uint16_t mask;              /* size - 1，用于取模运算替代除法 */
    volatile uint16_t head;     /* 写指针（生产者私有），取值 0 ~ size-1 */
    volatile uint16_t tail;     /* 读指针（消费者私有），取值 0 ~ size-1 */
    volatile uint32_t dropped;  /* 累计因空间不足被丢弃的字节数，用于诊断 */
} app_ringbuf_t;

/* ========================================================================== */
/*                              接口说明                                       */
/* ========================================================================== */

/**
 * @brief  初始化环形缓冲区
 * @param  rb      控制块指针
 * @param  storage 外部提供的存储区首地址
 * @param  size    存储区大小，必须为 2 的整数次幂且大于 1（如 256/512/1024）
 * @return none
 * @note   初始化前不得调用其它接口；重复初始化会清空数据与统计值。
 */
void app_ringbuf_init(app_ringbuf_t *rb, uint8_t *storage, uint16_t size);

/**
 * @brief  获取当前已缓存字节数
 * @param  rb 控制块指针（只读）
 * @return 已缓存字节数（0 ~ size-1）
 * @note   任意上下文均可调用，结果可能随时被另一侧改变，仅作参考。
 */
uint16_t app_ringbuf_used(const app_ringbuf_t *rb);

/**
 * @brief  获取当前剩余可写字节数
 * @param  rb 控制块指针（只读）
 * @return 可写入字节数（0 ~ size-1）
 */
uint16_t app_ringbuf_free(const app_ringbuf_t *rb);

/**
 * @brief  写入数据（仅生产者调用）
 * @param  rb  控制块指针
 * @param  src 源数据首地址
 * @param  len 期望写入的字节数
 * @return 实际写入的字节数；空间不足时只写入能容纳的部分
 * @note   未写入的部分会计入 dropped，调用者可通过该字段判断是否需要流控。
 */
uint16_t app_ringbuf_put(app_ringbuf_t *rb, const uint8_t *src, uint16_t len);

/**
 * @brief  读取数据（仅消费者调用）
 * @param  rb  控制块指针
 * @param  dst 目标缓冲区首地址
 * @param  len 期望读取的字节数
 * @return 实际读取的字节数；缓冲区为空时返回 0
 */
uint16_t app_ringbuf_get(app_ringbuf_t *rb, uint8_t *dst, uint16_t len);

/**
 * @brief  丢弃全部缓存数据（仅消费者调用）
 * @param  rb 控制块指针
 * @return none
 * @note   只移动读指针追上写指针，不清零存储区，不影响 dropped 统计。
 */
void app_ringbuf_flush(app_ringbuf_t *rb);

#endif /* __APP_RINGBUF_H */
