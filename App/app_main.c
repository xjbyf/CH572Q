/********************************** (C) COPYRIGHT *******************************
 * File Name          : app_main.c
 * Version            : V1.0
 * Date               : 2026-11-29
 * Description        : CH572Q BLE <-> UART 透传固件主程序
 *
 * 上电流程：
 *   时钟/串口初始化 -> BLE 协议栈初始化 -> 硬件定时器初始化
 *   -> GAP 从机初始化 -> 透传服务初始化 -> 启动独立看门狗 -> 主循环
 *
 * 设计说明：
 *   1. 主频选择 100MHz（HSE + PLL），为 BLE 协议栈与串口分频提供足够精度。
 *   2. 串口先于 BLE 初始化，避免主机连上后第一批数据因外设未就绪而丢失。
 *   3. TMOS 是 WCH BLE 协议栈自带的任务调度器，所有 BLE 事件都在
 *      TMOS_SystemProcess() 中处理，因此主循环只需不断调用它。
 *   4. 看门狗放在所有外设初始化完成之后启动，防止初始化耗时导致误复位。
 *******************************************************************************/
#include "CONFIG.h"
#include "HAL.h"
#include "app_config.h"
#include "app_uart.h"
#include "app_ble.h"

/* ========================================================================== */
/*                              全局变量                                       */
/* ========================================================================== */

/**
 * @brief BLE 协议栈内存堆
 * @note  1. 大小由 CONFIG.h 中的 BLE_MEMHEAP_SIZE 决定（默认 512*7 = 3584 字节）。
 *          协议栈的收发缓冲区、连接控制块等均从此堆分配。
 *        2. 必须是 4 字节对齐的 uint32_t 数组，且只能定义一次；
 *          协议栈内部通过同名 extern 声明引用。
 *        3. 若增大 BLE_BUFF_MAX_LEN，会占用更多堆空间，需同步评估 RAM 余量。
 */
__attribute__((aligned(4))) uint32_t MEM_BUF[BLE_MEMHEAP_SIZE / 4];

#if(defined(BLE_MAC)) && (BLE_MAC == TRUE)
/**
 * @brief 自定义蓝牙 MAC 地址
 * @note  仅当 CONFIG.h 中 BLE_MAC 置 TRUE 时参与编译。
 *        量产时若使用自定义 MAC，必须保证每台设备唯一，否则会出现
 *        多台设备无法同时被主机识别的问题；默认使用芯片出厂 MAC。
 */
const uint8_t MacAddr[6] = {0x84, 0xC2, 0xE4, 0x00, 0x00, 0x01};
#endif

/* ========================================================================== */
/*                              内部函数                                       */
/* ========================================================================== */

/*********************************************************************
 * @fn      app_wdg_init
 *
 * @brief   启动独立看门狗
 *
 * @return  none
 *
 * @note    1. IWDG 时钟源为内部 LSI（32.768kHz），必须等 HAL_Init() 打开 LSI
 *             之后才能调用，否则看门狗不会正常计数。
 *          2. 预分频 64、重载值 APP_IWDG_RELOAD(1024)，超时约 2s。
 *          3. 一旦启动无法通过软件关闭，只能复位解除，因此放在初始化末尾。
 */
static void app_wdg_init(void)
{
    (void)IWDG_Enable(IWDG_PR_64, APP_IWDG_RELOAD);
}

/*********************************************************************
 * @fn      app_main_loop
 *
 * @brief   主循环：TMOS 调度 + 喂狗
 *
 * @return  永不返回
 *
 * @note    1. TMOS_SystemProcess() 内部处理 BLE 事件、定时器与消息队列，
 *             必须在主循环中不间断调用。
 *          2. 函数放在 __HIGH_CODE 段（RAM 中执行），避免射频活动期间
 *             从 Flash 取指被中断拖慢。
 *          3. 加 noinline 防止编译器把循环优化进 main，导致 highcode 段失效。
 *          4. 每轮循环喂狗，正常运行时不会触发复位。
 */
__HIGH_CODE
__attribute__((noinline))
static void app_main_loop(void)
{
    while(1)
    {
        TMOS_SystemProcess();   /* BLE 协议栈任务调度（含睡眠管理） */
        IWDG_Feed();            /* 喂狗，超时约 2s */
    }
}

/* ========================================================================== */
/*                              主函数                                         */
/* ========================================================================== */

/*********************************************************************
 * @fn      main
 *
 * @brief   固件入口
 *
 * @return  理论上不返回；保留 return 0 以满足编译器要求
 *
 * @note    初始化顺序不可随意调整：
 *          时钟 -> 调试口 -> 串口 -> BLE 协议栈 -> HAL -> GAP 从机
 *          -> 透传服务 -> 看门狗 -> 主循环。
 */
int main(void)
{
    /* 锁定 Flash 写操作，防止程序跑飞时误写代码区；
     * 同时关闭两线调试口以复用 PA2/PA3 作为串口（可通过配置关闭该行为） */
    FlashLock();
#if(APP_UART_DISABLE_DEBUG_IO == TRUE)
    R16_PIN_ALTERNATE &= ~RB_PIN_DEBUG_EN;
#endif

    /* 外部晶振负载电容 18pF，PLL 倍频到 100MHz 作为系统主频 */
    HSECFG_Capacitance(HSECap_18p);
    SetSysClock(CLK_SOURCE_HSE_PLL_100MHz);

    /* 串口先就绪，保证 BLE 建立连接前不会漏掉对端数据 */
    app_uart_init();

    /* BLE 协议栈与硬件抽象层：
     * CH57x_BLEInit 初始化射频与协议栈，HAL_Init 初始化 RTC/LSI 等底层时基，
     * GAPRole_PeripheralInit 初始化从机角色 */
    CH57x_BLEInit();
    HAL_Init();
    if(GAPRole_PeripheralInit() != SUCCESS) { while(1); }

    /* 透传服务、广播与连接管理 */
    app_ble_init();

    /* LSI 已由 HAL_Init 打开，此时才能启动 IWDG */
    app_wdg_init();

    /* 进入主循环，正常情况下不会返回 */
    app_main_loop();

    return 0;
}
