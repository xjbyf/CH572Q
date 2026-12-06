/********************************** (C) COPYRIGHT *******************************
 * File Name          : app_uart.c
 * Version            : V1.0
 * Date               : 2026-11-29
 * Description        : 串口驱动（中断收发 + 环形缓冲）
 *
 * 数据流：
 *   BLE 写入  -> app_uart_write() -> s_tx_ring -> UART 发送中断 -> TXD
 *   RXD 接收  -> UART 接收中断     -> s_rx_ring -> app_uart_read() -> BLE 通知
 *
 * 设计要点：
 *   1. 中断只做“搬运”：接收中断把 FIFO 数据搬入 s_rx_ring，发送中断把
 *      s_tx_ring 数据搬入 FIFO，不在中断内做协议处理或耗时操作。
 *   2. 每个方向都是单生产者/单消费者模型，读写指针各自只有一个上下文修改，
 *      因此无需关中断即可保证数据一致性。
 *   3. 缓冲区满时丢弃新数据并累加 dropped 计数，绝不阻塞中断。
 *   4. 发送中断在缓冲区空时自动关闭，避免 THR 空中断持续触发形成中断风暴。
 *******************************************************************************/
#include "CONFIG.h"
#include "app_config.h"
#include "app_ringbuf.h"
#include "app_uart.h"

/* ========================================================================== */
/*                              模块内部变量                                   */
/* ========================================================================== */

/* 串口 -> BLE 方向的物理存储区（实际可用容量为 SIZE-1） */
static uint8_t s_rx_storage[APP_UART_TO_BLE_BUF_SIZE];
/* BLE -> 串口 方向的物理存储区（实际可用容量为 SIZE-1） */
static uint8_t s_tx_storage[APP_BLE_TO_UART_BUF_SIZE];

/* 串口 -> BLE：UART 接收中断写入，BLE 任务读取 */
static app_ringbuf_t s_rx_ring;
/* BLE -> 串口：BLE 任务写入，UART 发送中断读取 */
static app_ringbuf_t s_tx_ring;

/* ========================================================================== */
/*                              内部函数                                       */
/* ========================================================================== */

/*********************************************************************
 * @fn      app_uart_tx_fill
 *
 * @brief   把发送缓冲区中的数据填入 UART FIFO（仅在中发送断中调用）
 *
 * @return  none
 *
 * @note    1. UART FIFO 深度为 8 字节，只要 FIFO 未满就继续搬运，
 *             直到 FIFO 满或缓冲区为空。
 *          2. 缓冲区为空时关闭 THR 空中断；关闭后再次检查一次，
 *             防止“关闭瞬间 BLE 任务刚好写入”导致数据滞留到下一次写入。
 */
static void app_uart_tx_fill(void)
{
    uint8_t byte;   /* 单字节中转变量，避免多次访问环形缓冲区结构体 */

    /* FIFO 未满且缓冲区有数据时持续填充 */
    while(R8_UART_TFC < UART_FIFO_SIZE)
    {
        if(app_ringbuf_get(&s_tx_ring, &byte, 1u) == 0u)
        {
            break;  /* 缓冲区已空 */
        }
        UART_SendByte(byte);
    }

    /* 缓冲区已空则关闭发送中断，避免中断风暴；
     * 关闭后再次确认，防止与 BLE 任务写入产生竞争导致数据滞留 */
    if(app_ringbuf_used(&s_tx_ring) == 0u)
    {
        UART_INTCfg(DISABLE, RB_IER_THR_EMPTY);
        if(app_ringbuf_used(&s_tx_ring) != 0u)
        {
            UART_INTCfg(ENABLE, RB_IER_THR_EMPTY);
        }
    }
}

/*********************************************************************
 * @fn      app_uart_rx_drain
 *
 * @brief   把 UART FIFO 中的数据搬到接收缓冲区（仅在接收中断中调用）
 *
 * @return  none
 *
 * @note    先读空 FIFO 再批量写入环形缓冲区，减少函数调用开销；
 *          若环形缓冲区剩余空间不足，多出的字节会被丢弃并计入 dropped。
 */
static void app_uart_rx_drain(void)
{
    uint8_t tmp[UART_FIFO_SIZE];    /* 与 FIFO 深度相同的临时缓冲区 */
    uint8_t cnt = 0u;               /* 当前已缓存字节数 */

    /* R8_UART_RFC 为 FIFO 中待读取字节数，读空为止 */
    while(R8_UART_RFC)
    {
        tmp[cnt] = UART_RecvByte();
        cnt++;

        /* 临时缓冲区满则整批写入环形缓冲区 */
        if(cnt == UART_FIFO_SIZE)
        {
            (void)app_ringbuf_put(&s_rx_ring, tmp, cnt);
            cnt = 0u;
        }
    }

    /* 把不足一批的剩余数据写入 */
    if(cnt)
    {
        (void)app_ringbuf_put(&s_rx_ring, tmp, cnt);
    }
}

/* ========================================================================== */
/*                              对外接口                                       */
/* ========================================================================== */

/*********************************************************************
 * @fn      app_uart_init
 *
 * @brief   串口初始化（GPIO、波特率、FIFO、中断）
 *
 * @return  none
 *
 * @note    必须在 BLE 协议栈初始化之前调用，保证连接建立前串口已就绪。
 *          初始化顺序：IO 模式 -> 引脚重映射 -> 串口默认配置 -> 波特率
 *          -> FIFO 触发深度 -> 中断使能。
 */
void app_uart_init(void)
{
    /* 初始化双向环形缓冲区 */
    app_ringbuf_init(&s_rx_ring, s_rx_storage, (uint16_t)sizeof(s_rx_storage));
    app_ringbuf_init(&s_tx_ring, s_tx_storage, (uint16_t)sizeof(s_tx_storage));

    /* 先配置 IO 模式，再配置串口，最后使能中断 */
    GPIOA_SetBits(APP_UART_TX_GPIO);                        /* TXD 默认输出高电平（空闲态） */
    GPIOA_ModeCfg(APP_UART_RX_GPIO, GPIO_ModeIN_PU);        /* RXD 上拉输入，防止悬空误收 */
    GPIOA_ModeCfg(APP_UART_TX_GPIO, GPIO_ModeOut_PP_5mA);   /* TXD 推挽输出，5mA 驱动能力 */

    UART_Remap(ENABLE, APP_UART_TX_REMAP, APP_UART_RX_REMAP); /* 引脚映射到配置的 TX/RX */
    UART_DefInit();                                          /* 8N1、使能发送、FIFO 复位 */
    UART_BaudRateCfg(APP_UART_BAUDRATE);                     /* 按主频计算分频值 */
    UART_ByteTrigCfg(UART_4BYTE_TRIG);                       /* 收到 4 字节或超时即触发接收中断 */

    /* 使能接收就绪、线路状态中断；发送中断在有数据时按需开启 */
    UART_INTCfg(ENABLE, RB_IER_RECV_RDY | RB_IER_LINE_STAT);
    PFIC_EnableIRQ(UART_IRQn);
}

/*********************************************************************
 * @fn      app_uart_write
 *
 * @brief   BLE -> 串口：把主机下发的数据放入发送缓冲区
 *
 * @param   data    - 待发送数据首地址，不能为 NULL
 * @param   len     - 待发送数据长度，必须大于 0
 *
 * @return  实际接受（写入缓冲区）的字节数，0 表示参数非法或缓冲区全满
 *
 * @note    本函数不阻塞，可在 BLE 写属性回调中直接调用；
 *          未接受的字节已被丢弃并计入 s_tx_ring.dropped。
 */
uint16_t app_uart_write(const uint8_t *data, uint16_t len)
{
    uint16_t written;

    /* 入参保护，避免空指针与零长度操作 */
    if((data == NULL) || (len == 0u))
    {
        return 0u;
    }

    written = app_ringbuf_put(&s_tx_ring, data, len);

    /* 有新数据后打开发送空中断，由中断把数据搬入 FIFO */
    if(written)
    {
        UART_INTCfg(ENABLE, RB_IER_THR_EMPTY);
    }

    return written;
}

/*********************************************************************
 * @fn      app_uart_read
 *
 * @brief   串口 -> BLE：从接收缓冲区取出待发送数据
 *
 * @param   dst     - 目标缓冲区首地址，不能为 NULL
 * @param   max_len - 本次最多读取的字节数
 *
 * @return  实际读取的字节数，0 表示无数据或参数非法
 *
 * @note    由 BLE 发送轮询在 TMOS 任务上下文中调用，不可在中断中调用。
 */
uint16_t app_uart_read(uint8_t *dst, uint16_t max_len)
{
    /* 入参保护 */
    if((dst == NULL) || (max_len == 0u))
    {
        return 0u;
    }

    return app_ringbuf_get(&s_rx_ring, dst, max_len);
}

/*********************************************************************
 * @fn      app_uart_rx_available
 *
 * @brief   查询串口 -> BLE 方向待发送的字节数
 *
 * @return  当前接收缓冲区中的字节数
 *
 * @note    仅用于判断是否需要发起 Notify，不改变缓冲区状态。
 */
uint16_t app_uart_rx_available(void)
{
    return app_ringbuf_used(&s_rx_ring);
}

/*********************************************************************
 * @fn      app_uart_rx_flush
 *
 * @brief   清空串口 -> BLE 方向的接收缓冲区
 *
 * @return  none
 *
 * @note    在 BLE 断开连接时调用，避免下次连接收到上一次的过期数据。
 *          该操作只移动读指针，不影响中断写入。
 */
void app_uart_rx_flush(void)
{
    app_ringbuf_flush(&s_rx_ring);
}

/*********************************************************************
 * @fn      app_uart_rx_dropped
 *
 * @brief   获取串口 -> BLE 方向因缓冲区满而丢弃的字节数
 *
 * @return  累计丢弃字节数（掉电清零）
 *
 * @note    可用于产品自检/日志上报，判断波特率与 BLE 吞吐是否匹配。
 */
uint32_t app_uart_rx_dropped(void)
{
    return s_rx_ring.dropped;
}

/*********************************************************************
 * @fn      app_uart_tx_dropped
 *
 * @brief   获取 BLE -> 串口方向因缓冲区满而丢弃的字节数
 *
 * @return  累计丢弃字节数（掉电清零）
 *
 * @note    主机下发速度超过串口发送能力时该计数会增长。
 */
uint32_t app_uart_tx_dropped(void)
{
    return s_tx_ring.dropped;
}

/* ========================================================================== */
/*                              中断服务程序                                   */
/* ========================================================================== */

/*********************************************************************
 * @fn      UART_IRQHandler
 *
 * @brief   串口中断服务程序
 *
 * @return  none
 *
 * @note    1. 函数放在 __HIGH_CODE 段（RAM 中执行），满足 BLE 射频活动期间的
 *             中断响应要求。
 *          2. UART 的中断标志读取后会自动清除对应标志；线路状态中断需读 LSR。
 *          3. 只处理本次识别到的一种中断源，若还有其他中断挂起，
 *             退出后会立即再次进入，不会丢失事件。
 */
__INTERRUPT
__HIGH_CODE
void UART_IRQHandler(void)
{
    uint8_t int_flag = UART_GetITFlag();    /* 读取 IIR 并清除对应中断标志 */

    if((int_flag == UART_II_RECV_RDY) || (int_flag == UART_II_RECV_TOUT))
    {
        /* FIFO 达到触发深度，或接收超时（不足触发深度也会上报） */
        app_uart_rx_drain();
    }
    else if(int_flag == UART_II_THR_EMPTY)
    {
        /* 发送 FIFO 可写入，补充待发送数据 */
        app_uart_tx_fill();
    }
    else if(int_flag == UART_II_LINE_STAT)
    {
        /* 读 LSR 清除线路状态中断（帧错误/溢出/校验错误等） */
        (void)UART_GetLinSTA();
    }
    else
    {
        /* 无中断或未知中断，直接返回 */
    }
}
