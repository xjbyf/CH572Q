/********************************** (C) COPYRIGHT *******************************
 * File Name          : app_ble.c
 * Version            : V1.0
 * Date               : 2026-11-29
 * Description        : BLE 从机透传服务（GAP 从机 + GATT 自定义 16 位服务）
 *
 * 服务定义（16 位 UUID，HM-10/CC2540 经典透传服务，通用上位机可直接识别）：
 *   Service : 0xFFE0
 *   RX 特征 : 0xFFE1  Write / Write Without Response
 *   TX 特征 : 0xFFE2  Notify
 *
 * 方向说明：
 *   手机/主机写入 RX  -> 串口发送
 *   串口接收到数据    -> 通过 TX 主动 Notify 给主机
 *
 * 关键设计：
 *   1. 一个 TMOS 任务（appBleTaskID）承载全部 BLE 事件，避免多任务竞争。
 *   2. 广播包携带 16 位服务 UUID，扫描响应包携带完整设备名，便于主机过滤。
 *   3. 连接后延时请求连接参数（7.5~15ms）与 2M PHY，提升吞吐、降低延迟。
 *   4. 串口数据由周期定时器轮询取出并通过 Notify 发送，不占用中断上下文，
 *      协议栈缓冲不足时自动退让，下一轮继续。
 *   5. 断开连接时停止轮询、清空未发送数据并重新广播，保证可重复连接。
 *   6. 支持 Just Works 配对与绑定（无密钥、无 MITM），兼容安卓系统蓝牙的
 *      “配对后连接”流程；绑定信息保存在 SNV，重连无需再次配对。
 *
 * 事件流转：
 *   上电 -> APP_START_DEVICE_EVT -> 启动从机并广播
 *   连接 -> APP_PARAM_UPDATE_EVT / APP_PHY_UPDATE_EVT / 周期 APP_TX_POLL_EVT
 *   断开 -> 停止上述定时器、清缓冲、重新广播
 *******************************************************************************/
#include "CONFIG.h"
#include "HAL.h"
#include "app_config.h"
#include "app_uart.h"
#include "app_ble.h"

/*********************************************************************
 * 任务事件位定义
 * 说明：TMOS 事件为 16 位位图，0x8000 已被协议栈占用（SYS_EVENT_MSG），
 *       应用只能使用其余位，且每个事件位必须唯一。
 */
#define APP_START_DEVICE_EVT     0x0001u   /* 启动从机设备（仅上电触发一次） */
#define APP_PARAM_UPDATE_EVT     0x0002u   /* 连接后请求更新连接参数 */
#define APP_PHY_UPDATE_EVT       0x0004u   /* 连接后请求切换到 2M PHY */
#define APP_TX_POLL_EVT          0x0008u   /* 周期性把串口数据 Notify 给主机 */

/* TX 特征值在属性表中的下标（用于获取 Notify 使用的属性句柄）
 * 属性表顺序：0=服务声明 1=RX 特征声明 2=RX 特征值
 *             3=TX 特征声明 4=TX 特征值 5=TX CCCD */
#define APP_ATTR_IDX_TX_VALUE    4u

/*********************************************************************
 * 16 位 UUID 常量
 *
 * 16 位 UUID 在空口按“低字节在前”传输，因此数组第一个元素是低字节
 * （LO_UINT16），第二个是高字节（HI_UINT16）。
 * 例如 0xFFE0 的数组为 {0xE0, 0xFF}。
 *
 * 三个 UUID：
 *   0xFFE0  服务
 *   0xFFE1  RX（主机写入）
 *   0xFFE2  TX（Notify 上报）
 *********************************************************************/
#define APP_BLE_SERV_UUID   0xFFE0u
#define APP_BLE_RX_UUID     0xFFE1u
#define APP_BLE_TX_UUID     0xFFE2u

static const uint8_t appBleServUUID[ATT_BT_UUID_SIZE] = {
    LO_UINT16(APP_BLE_SERV_UUID), HI_UINT16(APP_BLE_SERV_UUID)};

static const uint8_t appBleRxUUID[ATT_BT_UUID_SIZE] = {
    LO_UINT16(APP_BLE_RX_UUID), HI_UINT16(APP_BLE_RX_UUID)};

static const uint8_t appBleTxUUID[ATT_BT_UUID_SIZE] = {
    LO_UINT16(APP_BLE_TX_UUID), HI_UINT16(APP_BLE_TX_UUID)};

/*********************************************************************
 * 广播数据与扫描响应
 *
 * 广播包（31 字节上限）：
 *   [0] 0x02        长度：后续 2 字节
 *   [1] 0x01        Flags 类型
 *   [2] 0x06        通用可发现 + 不支持经典蓝牙
 *   [3] 0x03        长度：后续 3 字节
 *   [4] 0x02        16 位服务 UUID（后续还有数据）
 *   [5..6]          Service UUID 0xFFE0，低字节在前
 *
 * 扫描响应包：
 *   [0] 0x10        长度：后续 16 字节
 *   [1] 0x09        完整本地名称
 *   [2..16]         设备名（15 字符）
 *********************************************************************/
static uint8_t appAdvData[] = {
    0x02, GAP_ADTYPE_FLAGS,
    GAP_ADTYPE_FLAGS_GENERAL | GAP_ADTYPE_FLAGS_BREDR_NOT_SUPPORTED,
    /* 16 位服务 UUID，便于主机按服务过滤 */
    0x03, GAP_ADTYPE_16BIT_MORE,
    LO_UINT16(APP_BLE_SERV_UUID), HI_UINT16(APP_BLE_SERV_UUID)};

/* 扫描响应中携带完整设备名，长度字节 0x10 = 类型 1 字节 + 名称 15 字节 */
static uint8_t appScanRspData[] = {
    0x10, GAP_ADTYPE_LOCAL_NAME_COMPLETE,
    'C', 'H', '5', '7', '2', 'Q', '-', 'B', 'L', 'E', '-', 'U', 'A', 'R', 'T'};

/* GAP 设备名（GAP_DEVICE_NAME_LEN 含结束符，最多 20 个可见字符） */
static uint8_t appDeviceName[GAP_DEVICE_NAME_LEN] = APP_BLE_DEVICE_NAME;

/*********************************************************************
 * 特征值与属性表
 *
 * 属性表下标与含义（顺序不可随意调整，Notify 句柄按下标获取）：
 *   0：服务声明        16 位声明类型（primaryServiceUUID）+ 16 位 Service UUID
 *   1：RX 特征声明     RX 的属性（Write / Write Without Response）
 *   2：RX 特征值       主机写入的数据暂存于此，再转交串口
 *   3：TX 特征声明     TX 的属性（Notify）
 *   4：TX 特征值       Notify 数据源（无读权限，仅占位）
 *   5：TX CCCD         主机写 0x0001 打开通知，写 0x0000 关闭
 *********************************************************************/
static uint8_t appBleRxProps = GATT_PROP_WRITE | GATT_PROP_WRITE_NO_RSP;  /* 允许带响应/无响应写 */
static uint8_t appBleTxProps = GATT_PROP_NOTIFY;                          /* 仅支持 Notify */

/* RX 写入的数据先落到这里，再转交串口（长度取协议栈单包上限） */
static uint8_t appBleRxValue[APP_BLE_RX_MAX];
/* TX 特征无读权限，仅占位，满足协议栈对属性值指针非空的要求 */
static uint8_t appBleTxValue[1];
/* TX 的客户端配置描述符（CCCD），协议栈按 GATT_MAX_NUM_CONN 遍历，需 4 份 */
static gattCharCfg_t appBleTxCfg[GATT_MAX_NUM_CONN];

/* 服务声明体：16 位 Service UUID + 长度 */
static const gattAttrType_t appBleService = {ATT_BT_UUID_SIZE, appBleServUUID};

/* GATT 属性表，注册后由协议栈自动分配属性句柄。
 * 注意：服务声明的“属性类型”必须是 standard 的 primaryServiceUUID(0x2800)，
 *       真正的服务 UUID 放在 pValue 指向的 appBleService 里。
 *       若把服务 UUID 直接写成属性类型，主机做服务发现时识别不出该服务，
 *       表现为连接建立后卡住、最终超时。 */
static gattAttribute_t appBleAttrTbl[] = {
    /* [0] 服务声明 */
    {{ATT_BT_UUID_SIZE, primaryServiceUUID}, GATT_PERMIT_READ, 0, (uint8_t *)&appBleService},
    /* [1] RX 特征声明 */
    {{ATT_BT_UUID_SIZE, characterUUID}, GATT_PERMIT_READ, 0, &appBleRxProps},
    /* [2] RX 特征值：主机下行数据入口 */
    {{ATT_BT_UUID_SIZE, appBleRxUUID}, GATT_PERMIT_WRITE, 0, appBleRxValue},
    /* [3] TX 特征声明 */
    {{ATT_BT_UUID_SIZE, characterUUID}, GATT_PERMIT_READ, 0, &appBleTxProps},
    /* [4] TX 特征值：串口上行数据出口（无读权限） */
    {{ATT_BT_UUID_SIZE, appBleTxUUID}, 0, 0, appBleTxValue},
    /* [5] TX 特征客户端配置（CCCD） */
    {{ATT_BT_UUID_SIZE, clientCharCfgUUID},
     GATT_PERMIT_READ | GATT_PERMIT_WRITE, 0, (uint8_t *)appBleTxCfg},
};

/*********************************************************************
 * 连接状态
 */
/* 本模块的 TMOS 任务号，INVALID_TASK_ID 表示尚未注册 */
static uint8_t appBleTaskID = INVALID_TASK_ID;
/* 当前连接句柄，GAP_CONNHANDLE_INIT 表示未连接 */
static uint16_t appBleConnHandle = GAP_CONNHANDLE_INIT;
/* 当前协商的 ATT_MTU，默认 23，连接后由 MTU 交换事件更新 */
static uint16_t appBleMtu = ATT_MTU_SIZE;

/*********************************************************************
 * 局部函数声明
 * 说明：集中前置声明，避免因函数定义顺序产生隐式声明告警。
 *********************************************************************/
static uint16_t appBle_ProcessEvent(uint8_t task_id, uint16_t events);
static void appBle_ProcessTmosMsg(tmos_event_hdr_t *pMsg);
static void appBle_ProcessGapMsg(gapRoleEvent_t *pEvent);
static void appBle_StateNotifyCB(gapRole_States_t newState, gapRoleEvent_t *pEvent);
static void appBle_RssiCB(uint16_t connHandle, int8_t rssi);
static void appBle_PasscodeCB(uint8_t *deviceAddr, uint16_t connHandle,
                              uint8_t uiInputs, uint8_t uiOutputs);
static void appBle_PairStateCB(uint16_t connHandle, uint8_t state, uint8_t status);
static void appBle_OobCB(uint8_t *deviceAddr, uint16_t connHandle,
                         uint8_t *r_local, uint8_t *c_local);
static void appBle_ParamUpdateCB(uint16_t connHandle, uint16_t connInterval,
                                 uint16_t connSlaveLatency, uint16_t connTimeout);
static bStatus_t appBle_ReadAttrCB(uint16_t connHandle, gattAttribute_t *pAttr,
                                   uint8_t *pValue, uint16_t *pLen, uint16_t offset,
                                   uint16_t maxLen, uint8_t method);
static bStatus_t appBle_WriteAttrCB(uint16_t connHandle, gattAttribute_t *pAttr,
                                    uint8_t *pValue, uint16_t len, uint16_t offset,
                                    uint8_t method);
static void appBle_LinkStatusCB(uint16_t connHandle, uint8_t changeType);
static void appBle_ConnEstablished(gapEstLinkReqEvent_t *pEvent);
static void appBle_ConnTerminated(gapTerminateLinkEvent_t *pEvent);
static void appBle_NotifyPoll(void);

/*********************************************************************
 * GAP / GATT 回调注册
 * 说明：这些结构体在协议栈初始化时注册，之后由协议栈在对应事件发生时回调，
 *       应用不需要主动轮询。
 *********************************************************************/
/* 从机角色回调：状态变化 / RSSI 读取完成 / 连接参数更新完成 */
static gapRolesCBs_t appBleRoleCBs = {
    appBle_StateNotifyCB, /* 状态变化（广播、连接、断开等） */
    appBle_RssiCB,        /* RSSI 读取完成 */
    appBle_ParamUpdateCB  /* 连接参数更新完成 */
};

/* 绑定管理回调：本工程不主动配对，但必须提供非空实现。
 * 若置 NULL，主机主动发起配对时协议栈会回调空指针，导致 HardFault、
 * 设备重启，表现为“能搜到但连不上”。 */
static gapBondCBs_t appBleBondCBs = {
    appBle_PasscodeCB,  /* 配对密钥回调（不显示/不输入密钥） */
    appBle_PairStateCB, /* 配对状态回调（仅接收状态） */
    appBle_OobCB        /* OOB 数据回调（未使用） */
};

/* 自定义服务的属性读写回调 */
static gattServiceCBs_t appBleServiceCBs = {
    appBle_ReadAttrCB,  /* 读属性回调 */
    appBle_WriteAttrCB, /* 写属性回调 */
    NULL                /* 授权回调，未使用 */
};

/*********************************************************************
 * @fn      appBle_AddService
 *
 * @brief   注册透传服务到 GATT 服务器
 *
 * @return  SUCCESS 表示注册成功，其它值为协议栈错误码
 *
 * @note    1. GATTServApp_InitCharCfg 先把 CCCD 恢复为默认值（关闭通知），
 *             否则主机首次连接时可能读到未初始化的配置。
 *          2. linkDB_Register 注册链路状态回调，用于断连时复位 CCCD。
 *          3. GATTServApp_RegisterService 会为属性表分配属性句柄，
 *             之后才能通过 appBleAttrTbl[4].handle 发送 Notify。
 */
static bStatus_t appBle_AddService(void)
{
    bStatus_t status;

    /* CCCD 初始化为“通知关闭”，并注册链路状态变化回调 */
    GATTServApp_InitCharCfg(INVALID_CONNHANDLE, appBleTxCfg);
    (void)linkDB_Register(appBle_LinkStatusCB);

    /* 注册服务：属性表、属性个数、加密密钥长度、读写回调 */
    status = GATTServApp_RegisterService(appBleAttrTbl,
                                         GATT_NUM_ATTRS(appBleAttrTbl),
                                         GATT_MAX_ENCRYPT_KEY_SIZE,
                                         &appBleServiceCBs);

    return status;
}

/*********************************************************************
 * @fn      app_ble_init
 *
 * @brief   BLE 应用层初始化
 *
 * @return  none
 *
 * @note    调用顺序固定：注册 TMOS 任务 -> 配置 GAP 参数 -> 配置绑定策略
 *          -> 注册 GATT 服务 -> 设置设备名 -> 触发启动事件。
 *          本函数不直接启动广播，而是通过 APP_START_DEVICE_EVT 在任务上下文
 *          中启动，保证协议栈状态机按序运行。
 */
void app_ble_init(void)
{
    /* GAP 初始参数（局部变量地址传给协议栈时会被立即拷贝，不会悬空） */
    uint16_t desired_min_interval = APP_BLE_MIN_CONN_INTERVAL;
    uint16_t desired_max_interval = APP_BLE_MAX_CONN_INTERVAL;
    uint16_t adv_interval = APP_BLE_ADV_INTERVAL;
    /* 安全参数：
     *   - 接受主机发起的配对（安卓系统蓝牙默认会先配对，直接拒绝会提示“已拒绝配对”）
     *   - Just Works 模式，无密钥输入/显示，兼容所有手机
     *   - 允许绑定，密钥写入 SNV（0x3B000），重连免重新配对 */
    uint8_t pairing_mode = GAPBOND_PAIRING_MODE_WAIT_FOR_REQ;
    uint8_t bonding_enable = TRUE;                             /* 保存绑定信息 */
    uint8_t mitm_enable = FALSE;                               /* 不做中间人保护 */
    uint8_t io_cap = GAPBOND_IO_CAP_NO_INPUT_NO_OUTPUT;        /* 无输入无显示设备 */

    /* 注册 TMOS 任务，后续所有 BLE 事件都投递到 appBle_ProcessEvent */
    appBleTaskID = TMOS_ProcessEventRegister(appBle_ProcessEvent);

    /* GAP 从机参数：广播数据、扫描响应、期望连接间隔。
     * 注意：广播开关不在这里打开，而是在 GAPROLE_STARTED 回调里、
     * 配置完设备地址之后再打开，保证“先定地址、后广播”，
     * 避免空口地址与广播地址不一致（典型现象：能搜到但连不上）。 */
    (void)GAPRole_SetParameter(GAPROLE_ADVERT_DATA, sizeof(appAdvData), appAdvData);
    (void)GAPRole_SetParameter(GAPROLE_SCAN_RSP_DATA, sizeof(appScanRspData), appScanRspData);
    (void)GAPRole_SetParameter(GAPROLE_MIN_CONN_INTERVAL, sizeof(uint16_t), &desired_min_interval);
    (void)GAPRole_SetParameter(GAPROLE_MAX_CONN_INTERVAL, sizeof(uint16_t), &desired_max_interval);

    /* 可发现广播的最小/最大间隔，单位 625us */
    (void)GAP_SetParamValue(TGAP_DISC_ADV_INT_MIN, adv_interval);
    (void)GAP_SetParamValue(TGAP_DISC_ADV_INT_MAX, adv_interval);

    /* 透传业务采用 Just Works 配对：主机要求配对时自动接受，无需密钥；
     * 绑定信息保存在 SNV，重连无需再次配对 */
    (void)GAPBondMgr_SetParameter(GAPBOND_PERI_PAIRING_MODE, sizeof(uint8_t), &pairing_mode);
    (void)GAPBondMgr_SetParameter(GAPBOND_PERI_BONDING_ENABLED, sizeof(uint8_t), &bonding_enable);
    (void)GAPBondMgr_SetParameter(GAPBOND_PERI_MITM_PROTECTION, sizeof(uint8_t), &mitm_enable);
    (void)GAPBondMgr_SetParameter(GAPBOND_PERI_IO_CAPABILITIES, sizeof(uint8_t), &io_cap);

    /* GATT 服务：通用服务、GATT 服务器基础服务、自定义透传服务
     * 任一服务注册失败都意味着协议栈不完整，必须立即中止。
     * 这里用死循环代替 assert，避免引入额外断言依赖。 */
    if(GGS_AddService(GATT_ALL_SERVICES) != SUCCESS)       { while(1); }
    if(GATTServApp_AddService(GATT_ALL_SERVICES) != SUCCESS){ while(1); }
    if(appBle_AddService() != SUCCESS)                     { while(1); }
    if(GGS_SetParameter(GGS_DEVICE_NAME_ATT, GAP_DEVICE_NAME_LEN, appDeviceName) != SUCCESS) { while(1); }

    /* 触发启动事件，在任务上下文中启动从机设备 */
    (void)tmos_set_event(appBleTaskID, APP_START_DEVICE_EVT);
}

/*********************************************************************
 * @fn      app_ble_connected
 *
 * @brief   查询当前 BLE 连接状态
 *
 * @return  TRUE 已连接；FALSE 未连接
 *
 * @note    仅依据连接句柄判断，不表示主机已打开 TX 的 Notify。
 */
uint8_t app_ble_connected(void)
{
    return (appBleConnHandle != GAP_CONNHANDLE_INIT) ? TRUE : FALSE;
}

/*********************************************************************
 * @fn      app_ble_mtu
 *
 * @brief   查询当前协商的 ATT_MTU
 *
 * @return  ATT_MTU 值，默认 23
 *
 * @note    单包 Notify 有效载荷 = MTU-3，且不超过 APP_BLE_NOTIFY_MAX。
 */
uint16_t app_ble_mtu(void)
{
    return appBleMtu;
}

/*********************************************************************
 * @fn      appBle_ProcessEvent
 *
 * @brief   BLE 应用任务事件处理（TMOS 回调）
 *
 * @param   task_id - TMOS 任务号（本工程只有一个应用任务，未使用该参数）
 * @param   events  - 本次待处理的事件位图
 *
 * @return  未处理的事件位（TMOS 约定：返回 events ^ 已处理位）
 *
 * @note    1. SYS_EVENT_MSG 由协议栈置位，表示消息队列中有 GAP/GATT 消息，
 *             必须最先处理，避免消息积压。
 *          2. 协议栈消息处理完必须 tmos_msg_deallocate 释放，否则会内存泄漏。
 *          3. 每个分支返回前清除对应事件位，未识别的事件原样返回给 TMOS。
 */
static uint16_t appBle_ProcessEvent(uint8_t task_id, uint16_t events)
{
    (void)task_id;  /* 单任务应用，无需区分任务号 */

    /* 协议栈消息：GAP 状态/连接事件、GATT MTU 更新等 */
    if(events & SYS_EVENT_MSG)
    {
        uint8_t *pMsg;

        pMsg = tmos_msg_receive(appBleTaskID);
        if(pMsg != NULL)
        {
            appBle_ProcessTmosMsg((tmos_event_hdr_t *)pMsg);
            (void)tmos_msg_deallocate(pMsg);    /* 必须释放，防止消息堆耗尽 */
        }
        return (uint16_t)(events ^ SYS_EVENT_MSG);
    }

    /* 上电启动从机设备 */
    if(events & APP_START_DEVICE_EVT)
    {
        if(GAPRole_PeripheralStartDevice(appBleTaskID, &appBleBondCBs, &appBleRoleCBs) != SUCCESS)
        {
            /* 启动失败，协议栈已无法正常工作，进入死循环等待复位 */
            while(1);
        }
        return (uint16_t)(events ^ APP_START_DEVICE_EVT);
    }

    /* 连接后请求更快的连接参数 */
    if(events & APP_PARAM_UPDATE_EVT)
    {
        if(appBleConnHandle != GAP_CONNHANDLE_INIT)
        {
            (void)GAPRole_PeripheralConnParamUpdateReq(appBleConnHandle,
                                                      APP_BLE_MIN_CONN_INTERVAL,
                                                      APP_BLE_MAX_CONN_INTERVAL,
                                                      APP_BLE_SLAVE_LATENCY,
                                                      APP_BLE_CONN_TIMEOUT,
                                                      appBleTaskID);
        }
        return (uint16_t)(events ^ APP_PARAM_UPDATE_EVT);
    }

    /* 连接后请求切换到 2M PHY（不支持则协议栈自动保持 1M） */
    if(events & APP_PHY_UPDATE_EVT)
    {
        if(appBleConnHandle != GAP_CONNHANDLE_INIT)
        {
            (void)GAPRole_UpdatePHY(appBleConnHandle, 0u,
                                    GAP_PHY_BIT_LE_2M, GAP_PHY_BIT_LE_2M, 0u);
        }
        return (uint16_t)(events ^ APP_PHY_UPDATE_EVT);
    }

    /* 周期轮询：把串口接收缓冲区的数据通过 Notify 发出 */
    if(events & APP_TX_POLL_EVT)
    {
        appBle_NotifyPoll();
        return (uint16_t)(events ^ APP_TX_POLL_EVT);
    }

    return 0u;  /* 未识别的事件原样返回给 TMOS */
}

/*********************************************************************
 * @fn      appBle_ProcessTmosMsg
 *
 * @brief   TMOS 消息分发
 *
 * @param   pMsg - 协议栈消息指针（由 tmos_msg_receive 取得）
 *
 * @return  none
 *
 * @note    1. GAP_MSG_EVENT 承载连接/断开/扫描请求等 GAP 事件。
 *          2. GATT_MSG_EVENT 承载 GATT 层事件，本工程只关心 MTU 更新。
 *          3. 其它消息直接忽略；消息内存由调用者统一释放。
 */
static void appBle_ProcessTmosMsg(tmos_event_hdr_t *pMsg)
{
    switch(pMsg->event)
    {
        case GAP_MSG_EVENT:
            /* GAP 事件：本工程主要靠状态回调处理，此处仅做兜底分发 */
            appBle_ProcessGapMsg((gapRoleEvent_t *)pMsg);
            break;

        case GATT_MSG_EVENT:
        {
            gattMsgEvent_t *pMsgEvent = (gattMsgEvent_t *)pMsg;

            /* 主机发起 MTU 交换后更新本地记录，用于计算 Notify 分包长度 */
            if(pMsgEvent->method == ATT_MTU_UPDATED_EVENT)
            {
                uint16_t mtu = pMsgEvent->msg.mtuEvt.MTU;

                /* 超过协议栈缓冲区允许的最大值时截断，防止越界发送 */
                if(mtu > (uint16_t)(APP_BLE_NOTIFY_MAX + 3u))
                {
                    mtu = (uint16_t)(APP_BLE_NOTIFY_MAX + 3u);
                }
                appBleMtu = mtu;
            }
            break;
        }

        default:
            break;
    }
}

/*********************************************************************
 * @fn      appBle_ProcessGapMsg
 *
 * @brief   GAP 层消息处理
 *
 * @param   pEvent - GAP 事件
 *
 * @return  none
 *
 * @note    连接建立、断开等关键事件已通过 appBle_StateNotifyCB 处理，
 *          本函数只保留框架位置，便于后续扩展（如扫描请求统计、PHY 结果记录）。
 */
static void appBle_ProcessGapMsg(gapRoleEvent_t *pEvent)
{
    switch(pEvent->gap.opcode)
    {
        case GAP_SCAN_REQUEST_EVENT:    /* 主机扫描请求，可在此统计广播曝光 */
        case GAP_PHY_UPDATE_EVENT:      /* PHY 更新结果，可在此记录当前速率 */
        default:
            break;                      /* 其余事件不处理 */
    }
}

/*********************************************************************
 * @fn      appBle_StateNotifyCB
 *
 * @brief   GAP 状态变化回调
 *
 * @param   newState - 新状态（可能同时带有事件标志位，需用掩码取基础状态）
 * @param   pEvent   - 触发本次回调的 GAP 事件
 *
 * @return  none
 *
 * @note    1. 状态值可能包含 GAPROLE_STATE_ADV_MASK 之外的事件位，
 *             因此先与掩码相与再判断。
 *          2. 上电进入 GAPROLE_STARTED 时配置静态地址，保证同一台设备
 *             每次上电使用相同地址（便于主机记忆）。
 *          3. 断开事件可能在 ADVERTISING/WAITING 状态下上报，两处都要处理。
 *          4. 连接成功后才登记连接句柄并启动后续定时器。
 */
static void appBle_StateNotifyCB(gapRole_States_t newState, gapRoleEvent_t *pEvent)
{
    switch(newState & GAPROLE_STATE_ADV_MASK)
    {
        case GAPROLE_STARTED:
        {
            uint8_t ownAddr[6];
            uint8_t adv_enable = TRUE;

            /* 读取芯片 MAC 并配置为静态地址（同一设备每次上电地址一致） */
            (void)GAPRole_GetParameter(GAPROLE_BD_ADDR, ownAddr);
            (void)GAP_ConfigDeviceAddr(ADDRTYPE_STATIC, ownAddr);

#if(APP_BLE_ERASE_BONDS_ON_BOOT == TRUE)
            /* 清除历史绑定：仅调试/换固件时使用，量产必须关闭 */
            (void)GAPBondMgr_SetParameter(GAPBOND_ERASE_ALLBONDS, 0u, NULL);
#endif

            /* 地址配置完成后再启动广播，避免广播地址与协议栈地址不一致 */
            (void)GAPRole_SetParameter(GAPROLE_ADVERT_ENABLED, sizeof(uint8_t), &adv_enable);
            break;
        }

        case GAPROLE_ADVERTISING:
            /* 广播过程中收到断开事件：恢复广播 */
            if(pEvent->gap.opcode == GAP_LINK_TERMINATED_EVENT)
            {
                appBle_ConnTerminated((gapTerminateLinkEvent_t *)pEvent);
            }
            break;

        case GAPROLE_CONNECTED:
            /* 连接建立成功：登记句柄、启动参数更新/PHY/发送轮询 */
            if(pEvent->gap.opcode == GAP_LINK_ESTABLISHED_EVENT)
            {
                if(pEvent->gap.hdr.status == SUCCESS)
                {
                    appBle_ConnEstablished((gapEstLinkReqEvent_t *)pEvent);
                }
            }
            break;

        case GAPROLE_WAITING:
            /* 空闲等待状态：可能上报断开，也可能上报连接（部分协议栈版本） */
            if(pEvent->gap.opcode == GAP_LINK_TERMINATED_EVENT)
            {
                appBle_ConnTerminated((gapTerminateLinkEvent_t *)pEvent);
            }
            else if(pEvent->gap.opcode == GAP_LINK_ESTABLISHED_EVENT)
            {
                if(pEvent->gap.hdr.status == SUCCESS)
                {
                    appBle_ConnEstablished((gapEstLinkReqEvent_t *)pEvent);
                }
            }
            break;

        case GAPROLE_ERROR:
        default:
            /* 错误状态不做特殊处理，依靠看门狗或下一次广播自恢复 */
            break;
    }
}

/*********************************************************************
 * @fn      appBle_ConnEstablished
 *
 * @brief   连接建立后的处理
 *
 * @param   pEvent - 连接建立事件（含连接句柄、连接间隔等）
 *
 * @return  none
 *
 * @note    1. 记录连接句柄，并把 MTU 复位为默认值 23（等待主机发起交换）。
 *          2. 连接后 500ms 请求更快的连接参数，避免与服务发现过程冲突。
 *          3. 800ms 后请求 2M PHY，主机不支持时协议栈自动保持 1M。
 *          4. 启动 5ms 周期任务，持续把串口数据通过 Notify 发出。
 */
static void appBle_ConnEstablished(gapEstLinkReqEvent_t *pEvent)
{
    appBleConnHandle = pEvent->connectionHandle;    /* 保存连接句柄 */
    appBleMtu = ATT_MTU_SIZE;                       /* MTU 复位为默认 23 */

    /* 连接后延时请求更快的连接参数与 2M PHY */
    (void)tmos_start_task(appBleTaskID, APP_PARAM_UPDATE_EVT,
                          MS1_TO_SYSTEM_TIME(APP_BLE_PARAM_UPDATE_DELAY));
    (void)tmos_start_task(appBleTaskID, APP_PHY_UPDATE_EVT,
                          MS1_TO_SYSTEM_TIME(APP_BLE_PHY_UPDATE_DELAY));

    /* 周期性把串口数据通过 Notify 发出（reload 任务会自动周期重装） */
    (void)tmos_start_reload_task(appBleTaskID, APP_TX_POLL_EVT,
                                 MS1_TO_SYSTEM_TIME(APP_BLE_TX_POLL_MS));
}

/*********************************************************************
 * @fn      appBle_ConnTerminated
 *
 * @brief   连接断开后的处理
 *
 * @param   pEvent - 断开事件（含连接句柄与断开原因）
 *
 * @return  none
 *
 * @note    1. 只处理当前连接的断开事件，忽略历史连接的迟到事件。
 *          2. 停止参数更新、PHY 更新与发送轮询三个定时器，避免空转。
 *          3. 清空串口 -> BLE 缓冲区，防止下次连接收到上一次的残留数据。
 *          4. 重新打开广播，保证设备可被再次连接。
 */
static void appBle_ConnTerminated(gapTerminateLinkEvent_t *pEvent)
{
    uint8_t adv_enable = TRUE;

    /* 过滤非当前连接的断开事件 */
    if(pEvent->connectionHandle != appBleConnHandle)
    {
        return;
    }

    /* 停止本连接相关的全部定时器 */
    (void)tmos_stop_task(appBleTaskID, APP_TX_POLL_EVT);
    (void)tmos_stop_task(appBleTaskID, APP_PARAM_UPDATE_EVT);
    (void)tmos_stop_task(appBleTaskID, APP_PHY_UPDATE_EVT);

    /* 状态复位 */
    appBleConnHandle = GAP_CONNHANDLE_INIT;
    appBleMtu = ATT_MTU_SIZE;

    /* 丢弃未发送完的串口数据，避免下次连接收到过期内容 */
    app_uart_rx_flush();

    /* 重新广播，等待下一次连接 */
    (void)GAPRole_SetParameter(GAPROLE_ADVERT_ENABLED, sizeof(uint8_t), &adv_enable);
}

/*********************************************************************
 * @fn      appBle_RssiCB
 *
 * @brief   RSSI 读取完成回调
 *
 * @param   connHandle - 连接句柄
 * @param   rssi       - 信号强度（dBm，负值）
 *
 * @return  none
 *
 * @note    本工程未使用 RSSI，仅提供空实现满足回调结构体要求；
 *          如需信号强度显示，可在此保存 rssi 并通过串口/特征值上报。
 */
static void appBle_RssiCB(uint16_t connHandle, int8_t rssi)
{
    (void)connHandle;
    (void)rssi;
}

/*********************************************************************
 * @fn      appBle_PasscodeCB
 *
 * @brief   配对密钥回调
 *
 * @param   deviceAddr - 对端地址
 * @param   connHandle - 连接句柄
 * @param   uiInputs   - 需要用户输入的密钥类型
 * @param   uiOutputs  - 需要显示的密钥类型
 *
 * @return  none
 *
 * @note    本工程未启用 MITM，不会用到密钥；提供空实现仅用于防止
 *          协议栈回调空指针导致死机。如需配对，可在此调用
 *          GAPBondMgr_PasscodeRsp() 返回固定密钥。
 */
static void appBle_PasscodeCB(uint8_t *deviceAddr, uint16_t connHandle,
                              uint8_t uiInputs, uint8_t uiOutputs)
{
    (void)deviceAddr;
    (void)connHandle;
    (void)uiInputs;
    (void)uiOutputs;
}

/*********************************************************************
 * @fn      appBle_PairStateCB
 *
 * @brief   配对状态回调
 *
 * @param   connHandle - 连接句柄
 * @param   state      - 配对状态（开始/完成/绑定成功等）
 * @param   status     - 配对结果
 *
 * @return  none
 *
 * @note    仅接收状态，不做处理；可用于产测日志。
 */
static void appBle_PairStateCB(uint16_t connHandle, uint8_t state, uint8_t status)
{
    (void)connHandle;
    (void)state;
    (void)status;
}

/*********************************************************************
 * @fn      appBle_OobCB
 *
 * @brief   OOB（带外）配对数据回调
 *
 * @param   deviceAddr - 对端地址
 * @param   connHandle - 连接句柄
 * @param   r_local    - 本地随机数
 * @param   c_local    - 本地确认值
 *
 * @return  none
 *
 * @note    本工程未启用 OOB，空实现即可。
 */
static void appBle_OobCB(uint8_t *deviceAddr, uint16_t connHandle,
                         uint8_t *r_local, uint8_t *c_local)
{
    (void)deviceAddr;
    (void)connHandle;
    (void)r_local;
    (void)c_local;
}

/*********************************************************************
 * @fn      appBle_ParamUpdateCB
 *
 * @brief   连接参数更新完成回调
 *
 * @param   connHandle       - 连接句柄
 * @param   connInterval     - 实际生效的连接间隔（1.25ms）
 * @param   connSlaveLatency - 实际生效的从机延迟
 * @param   connTimeout      - 实际生效的超时时间（10ms）
 *
 * @return  none
 *
 * @note    主机可能拒绝或修改请求值，此处仅接收结果；
 *          如需自适应调整发送节奏，可在此保存 connInterval。
 */
static void appBle_ParamUpdateCB(uint16_t connHandle, uint16_t connInterval,
                                 uint16_t connSlaveLatency, uint16_t connTimeout)
{
    (void)connHandle;
    (void)connInterval;
    (void)connSlaveLatency;
    (void)connTimeout;
}

/*********************************************************************
 * @fn      appBle_ReadAttrCB
 *
 * @brief   服务读属性回调
 *
 * @param   connHandle - 发起读操作的连接句柄
 * @param   pAttr      - 被读属性
 * @param   pValue     - 输出缓冲区，协议栈已分配
 * @param   pLen       - 输出：实际读出的字节数
 * @param   offset     - 读偏移，长属性才需要支持
 * @param   maxLen     - 输出缓冲区最大长度
 * @param   method     - 读方法（本工程未使用）
 *
 * @return  SUCCESS 成功；ATT_ERR_ATTR_NOT_LONG 不支持长读；
 *          ATT_ERR_ATTR_NOT_FOUND 属性不可读
 *
 * @note    1. 服务声明、特征声明由协议栈内部处理，不会进入本回调。
 *          2. CCCD 通常也由协议栈处理，但部分主机会主动读取，
 *             因此这里显式返回 2 字节配置值，避免读到错误数据。
 *          3. 本服务的特征值均无读权限，其余属性统一返回“未找到”。
 */
static bStatus_t appBle_ReadAttrCB(uint16_t connHandle, gattAttribute_t *pAttr,
                                   uint8_t *pValue, uint16_t *pLen, uint16_t offset,
                                   uint16_t maxLen, uint8_t method)
{
    (void)connHandle;
    (void)maxLen;
    (void)method;

    /* 本工程属性都不支持长读（偏移必须为 0） */
    if(offset > 0u)
    {
        return ATT_ERR_ATTR_NOT_LONG;
    }

    /* 客户端配置描述符由应用侧返回（部分主机会主动读取） */
    if(pAttr->type.len == ATT_BT_UUID_SIZE)
    {
        uint16_t uuid = BUILD_UINT16(pAttr->type.uuid[0], pAttr->type.uuid[1]);

        if(uuid == GATT_CLIENT_CHAR_CFG_UUID)
        {
            *pLen = 2u;                                 /* CCCD 固定 2 字节 */
            tmos_memcpy(pValue, pAttr->pValue, 2u);     /* 返回当前通知开关配置 */
            return SUCCESS;
        }
    }

    *pLen = 0u;
    return ATT_ERR_ATTR_NOT_FOUND;
}

/*********************************************************************
 * @fn      appBle_WriteAttrCB
 *
 * @brief   服务写属性回调
 *
 * @param   connHandle - 发起写操作的连接句柄
 * @param   pAttr      - 被写属性
 * @param   pValue     - 主机写入的数据
 * @param   len        - 数据长度
 * @param   offset     - 写偏移，仅支持 0
 * @param   method     - 写方法（带响应/无响应，本工程处理方式相同）
 *
 * @return  SUCCESS 成功；ATT_ERR_INSUFFICIENT_AUTHOR 无写权限；
 *          ATT_ERR_ATTR_NOT_LONG 偏移非 0；ATT_ERR_INVALID_VALUE_SIZE 超长；
 *          ATT_ERR_ATTR_NOT_FOUND 属性不可写
 *
 * @note    1. 写操作在协议栈任务上下文中执行，不能在此做耗时处理，
 *             因此只把数据放入串口发送缓冲区后立即返回。
 *          2. Write Request 与 Write Command 走同一回调，
 *             后者即使返回错误主机也不会感知，属于正常现象。
 *          3. 串口缓冲区满时多余数据被丢弃，可通过 app_uart_tx_dropped() 统计。
 */
static bStatus_t appBle_WriteAttrCB(uint16_t connHandle, gattAttribute_t *pAttr,
                                    uint8_t *pValue, uint16_t len, uint16_t offset,
                                    uint8_t method)
{
    (void)method;

    /* 属性未开放写权限时直接拒绝 */
    if(gattPermitAuthorWrite(pAttr->permissions))
    {
        return ATT_ERR_INSUFFICIENT_AUTHOR;
    }

    /* CCCD 写入交给协议栈处理（打开/关闭通知） */
    if(pAttr->type.len == ATT_BT_UUID_SIZE)
    {
        uint16_t uuid = BUILD_UINT16(pAttr->type.uuid[0], pAttr->type.uuid[1]);

        if(uuid == GATT_CLIENT_CHAR_CFG_UUID)
        {
            return GATTServApp_ProcessCCCWriteReq(connHandle, pAttr, pValue, len,
                                                  offset, GATT_CLIENT_CFG_NOTIFY);
        }
    }

    /* RX 特征：主机下行数据 -> 串口 */
    if(pAttr->pValue == appBleRxValue)
    {
        if(offset != 0u)
        {
            return ATT_ERR_ATTR_NOT_LONG;       /* 不支持分包偏移写 */
        }
        if(len > APP_BLE_RX_MAX)
        {
            return ATT_ERR_INVALID_VALUE_SIZE;  /* 超过协议栈单包上限 */
        }
        if(len == 0u)
        {
            return SUCCESS;                     /* 空写直接忽略 */
        }

        /* 先落到特征值缓冲（便于调试查看），再放入串口发送缓冲区 */
        tmos_memcpy(appBleRxValue, pValue, len);
        (void)app_uart_write(appBleRxValue, len);
        return SUCCESS;
    }

    return ATT_ERR_ATTR_NOT_FOUND;
}

/*********************************************************************
 * @fn      appBle_LinkStatusCB
 *
 * @brief   链路状态变化回调（由链路数据库在连接/断开时调用）
 *
 * @param   connHandle - 连接句柄
 * @param   changeType - 变化类型：新增、移除、状态标志变化
 *
 * @return  none
 *
 * @note    连接断开时把该连接的 CCCD 恢复为默认关闭状态，
 *          避免下次连接沿用上一次的“已打开通知”配置造成误发。
 */
static void appBle_LinkStatusCB(uint16_t connHandle, uint8_t changeType)
{
    /* 回环测试句柄不参与管理 */
    if(connHandle == LOOPBACK_CONNHANDLE)
    {
        return;
    }

    /* 连接被移除，或链路状态变为断开时复位 CCCD */
    if((changeType == LINKDB_STATUS_UPDATE_REMOVED) ||
       ((changeType == LINKDB_STATUS_UPDATE_STATEFLAGS) && (!linkDB_Up(connHandle))))
    {
        GATTServApp_InitCharCfg(connHandle, appBleTxCfg);
    }
}

/*********************************************************************
 * @fn      appBle_NotifyPoll
 *
 * @brief   把串口接收到的数据通过 Notify 分批发送给主机
 *
 * @return  none
 *
 * @note    1. 由 APP_TX_POLL_EVT 周期调用（默认 5ms），运行在 TMOS 任务上下文。
 *          2. 单包长度 = min(ATT_MTU-3, APP_BLE_NOTIFY_MAX)，
 *             ATT 通知头占 3 字节，故要减去 3。
 *          3. 先向协议栈申请缓冲区，成功后再从串口缓冲区取数据，
 *             避免申请失败时数据已被取走造成丢失。
 *          4. 每轮最多发送 APP_BLE_TX_BURST 包，防止长时间占用任务；
 *             协议栈缓冲区不足时立即退出，下一轮继续。
 *          5. 主机未打开 CCCD 通知开关时不做任何处理，数据暂存在缓冲区。
 */
static void appBle_NotifyPoll(void)
{
    uint8_t i;
    uint16_t chunk;
    attHandleValueNoti_t noti;

    /* 未连接则不发送（数据继续缓存在串口接收缓冲区） */
    if(appBleConnHandle == GAP_CONNHANDLE_INIT)
    {
        return;
    }

    /* 主机未打开通知开关时直接返回 */
    if((GATTServApp_ReadCharCfg(appBleConnHandle, appBleTxCfg) & GATT_CLIENT_CFG_NOTIFY) == 0u)
    {
        return;
    }

    /* 计算单包有效载荷：ATT_MTU-3，且不超过配置上限 */
    chunk = (uint16_t)(appBleMtu - 3u);
    if(chunk > APP_BLE_NOTIFY_MAX)
    {
        chunk = APP_BLE_NOTIFY_MAX;
    }
    if(chunk == 0u)
    {
        return;
    }

    /* 每轮最多发送 APP_BLE_TX_BURST 包 */
    for(i = 0u; i < APP_BLE_TX_BURST; i++)
    {
        /* 缓冲区无数据则结束本轮 */
        if(app_uart_rx_available() == 0u)
        {
            break;
        }

        /* 先申请协议栈缓冲区，失败说明暂存包已满 */
        noti.pValue = (uint8_t *)GATT_bm_alloc(appBleConnHandle, ATT_HANDLE_VALUE_NOTI,
                                               chunk, NULL, 0u);
        if(noti.pValue == NULL)
        {
            /* 协议栈缓冲区暂时不足，下一轮再发 */
            break;
        }

        /* 直接把串口缓冲区数据读入协议栈缓冲区，省去一次拷贝 */
        noti.len = app_uart_read(noti.pValue, chunk);
        if(noti.len == 0u)
        {
            GATT_bm_free((gattMsg_t *)&noti, ATT_HANDLE_VALUE_NOTI);
            break;
        }
        noti.handle = appBleAttrTbl[APP_ATTR_IDX_TX_VALUE].handle;

        /* 发送通知；失败时释放缓冲区，等待下一轮重试 */
        if(GATT_Notification(appBleConnHandle, &noti, FALSE) != SUCCESS)
        {
            GATT_bm_free((gattMsg_t *)&noti, ATT_HANDLE_VALUE_NOTI);
            break;
        }
    }
}
