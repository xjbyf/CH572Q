/********************************** (C) COPYRIGHT *******************************
 * File Name          : app_ringbuf.c
 * Version            : V1.0
 * Date               : 2026-11-29
 * Description        : 单生产者/单消费者环形缓冲区实现
 *
 * 实现原理：
 *   用 head（写）和 tail（读）两个单调递增、按 size 回绕的指针描述数据区间，
 *   used = (head - tail) & mask。由于 size 为 2 的整数次幂，
 *   “取模”可以用按位与完成，效率高于除法。
 *
 *   预留 1 字节空间用于区分空/满：
 *     - 空：head == tail
 *     - 满：used == size - 1
 *   因此实际容量为 size-1。若允许 used == size，则空与满的表达式相同，无法区分。
 *******************************************************************************/
#include "app_ringbuf.h"

/*********************************************************************
 * @fn      app_ringbuf_init
 *
 * @brief   初始化环形缓冲区
 *
 * @param   rb      - 控制块指针
 * @param   storage - 存储区首地址
 * @param   size    - 存储区大小，必须是 2 的整数次幂且大于 1
 *
 * @return  none
 *
 * @note    mask = size-1 是后续所有取模运算的基础，因此 size 必须满足 2^n，
 *          否则 used/put/get 的边界计算会出错。
 */
void app_ringbuf_init(app_ringbuf_t *rb, uint8_t *storage, uint16_t size)
{
    rb->buf = storage;
    rb->size = size;
    rb->mask = (uint16_t)(size - 1u);   /* 仅对 2 的整数次幂成立 */
    rb->head = 0u;                      /* 写指针清零 */
    rb->tail = 0u;                      /* 读指针清零，此时为空 */
    rb->dropped = 0u;                   /* 丢弃计数清零 */
}

/*********************************************************************
 * @fn      app_ringbuf_used
 *
 * @brief   获取当前已缓存字节数
 *
 * @param   rb - 控制块指针
 *
 * @return  已缓存字节数（0 ~ size-1）
 *
 * @note    head/tail 均为 uint16_t，减法按无符号回绕，
 *          因此指针越过 65535 或越过 size 边界时结果依然正确。
 */
uint16_t app_ringbuf_used(const app_ringbuf_t *rb)
{
    uint16_t head = rb->head;
    uint16_t tail = rb->tail;

    return (uint16_t)((head - tail) & rb->mask);
}

/*********************************************************************
 * @fn      app_ringbuf_free
 *
 * @brief   获取当前剩余可写字节数
 *
 * @param   rb - 控制块指针
 *
 * @return  可写入字节数（0 ~ size-1）
 *
 * @note    预留 1 字节用于区分“空”和“满”，故最大可写为 size-1。
 */
uint16_t app_ringbuf_free(const app_ringbuf_t *rb)
{
    return (uint16_t)(rb->mask - app_ringbuf_used(rb));
}

/*********************************************************************
 * @fn      app_ringbuf_put
 *
 * @brief   写入数据（仅生产者调用）
 *
 * @param   rb  - 控制块指针
 * @param   src - 源数据首地址
 * @param   len - 期望写入的字节数
 *
 * @return  实际写入的字节数
 *
 * @note    单字节循环写入，支持跨缓冲区末尾回绕；
 *          空间不足时只写入能容纳的部分，其余计入 dropped。
 */
uint16_t app_ringbuf_put(app_ringbuf_t *rb, const uint8_t *src, uint16_t len)
{
    uint16_t space = app_ringbuf_free(rb);          /* 剩余可写空间 */
    uint16_t n = (len < space) ? len : space;       /* 本次实际能写入的长度 */
    uint16_t head = rb->head;                       /* 缓存写指针，减少结构体访问 */
    uint16_t i;

    /* 逐字节写入，(head+i) & mask 自动完成回绕 */
    for(i = 0u; i < n; i++)
    {
        rb->buf[(uint16_t)((head + i) & rb->mask)] = src[i];
    }

    /* 只在全部写完后更新一次写指针，消费者看到的要么是旧值、要么是完整新值 */
    rb->head = (uint16_t)((head + n) & rb->mask);

    /* 空间不足的部分计入丢弃统计，便于上层做流控或诊断 */
    if(n < len)
    {
        rb->dropped += (uint32_t)(len - n);
    }

    return n;
}

/*********************************************************************
 * @fn      app_ringbuf_get
 *
 * @brief   读取数据（仅消费者调用）
 *
 * @param   rb  - 控制块指针
 * @param   dst - 目标缓冲区首地址
 * @param   len - 期望读取的字节数
 *
 * @return  实际读取的字节数，0 表示缓冲区为空
 *
 * @note    单字节循环读取，支持跨缓冲区末尾回绕；
 *          读完后一次性更新读指针，保证中断/任务看到的数据一致。
 */
uint16_t app_ringbuf_get(app_ringbuf_t *rb, uint8_t *dst, uint16_t len)
{
    uint16_t used = app_ringbuf_used(rb);           /* 当前可读数据量 */
    uint16_t n = (len < used) ? len : used;         /* 本次实际能读取的长度 */
    uint16_t tail = rb->tail;                       /* 缓存读指针 */
    uint16_t i;

    for(i = 0u; i < n; i++)
    {
        dst[i] = rb->buf[(uint16_t)((tail + i) & rb->mask)];
    }

    rb->tail = (uint16_t)((tail + n) & rb->mask);

    return n;
}

/*********************************************************************
 * @fn      app_ringbuf_flush
 *
 * @brief   丢弃全部缓存数据（仅消费者调用）
 *
 * @param   rb - 控制块指针
 *
 * @return  none
 *
 * @note    读指针直接追上写指针即可，无需清零存储区；
 *          不影响 dropped 统计，便于事后分析丢弃历史。
 */
void app_ringbuf_flush(app_ringbuf_t *rb)
{
    rb->tail = rb->head;
}
