/**********************************************************************************************************************
 * \file DrvCan.c
 * \brief MultiCAN 드라이버 (TC237 MultiCAN Node 0)
 *
 * 핀 맵 (CAN0):
 *   TX : P20.8  (IfxMultican_TXD0B_P20_8_OUT)
 *   RX : P20.7  (IfxMultican_RXD0B_P20_7_IN)
 *
 * Baud rate: 500 kbps
 * MO 구성:
 *   MO1 : TX  (송신 전용)
 *   MO2 : RX  0x100 DRIVE_CMD   (수신)
 *   MO3 : RX  0x300 MODE_CMD    (수신)
 *   MO4 : RX  0x400 EMERGENCY   (수신)
 *********************************************************************************************************************/
#include "DrvCan.h"
#include "Multican/Can/IfxMultican_Can.h"
#include "_PinMap/IfxMultican_PinMap.h"

/******************************************************************************/
/*                           Module Variables                                 */
/******************************************************************************/
static IfxMultican_Can         s_can;
static IfxMultican_Can_Node    s_node;
static IfxMultican_Can_MsgObj  s_moTx;
static IfxMultican_Can_MsgObj  s_moRxDriveCmd;
static IfxMultican_Can_MsgObj  s_moRxModeCmd;
static IfxMultican_Can_MsgObj  s_moRxEmergency;

/* SW RX 큐 (단순 단일 슬롯) */
static volatile boolean  s_rxPending = FALSE;
static CanMsg_t          s_rxMsg;

/******************************************************************************/
/*                           Static Helpers                                   */
/******************************************************************************/
static void initMsgObj(IfxMultican_Can_MsgObj *mo,
                       IfxMultican_Can        *can,
                       IfxMultican_Can_Node   *node,
                       uint32                  id,
                       IfxMultican_MsgObjDirection dir)
{
    IfxMultican_Can_MsgObj_Config cfg;
    IfxMultican_Can_MsgObj_initConfig(&cfg, node);
    cfg.msgObjId              = (uint16)(mo - &s_moTx + 1u);   /* MO 번호 순차 할당 */
    cfg.messageId             = id;
    cfg.messageMask           = 0x7FFu;                         /* 전체 11bit 매칭 */
    cfg.frame.dir             = dir;
    cfg.frame.dlc             = IfxMultican_DataLengthCode_8;
    (void)IfxMultican_Can_MsgObj_init(mo, &cfg);
}

/******************************************************************************/
/*                           Public API                                       */
/******************************************************************************/
void DrvCan_Init(void)
{
    /* MultiCAN 모듈 초기화 */
    IfxMultican_Can_Config canCfg;
    IfxMultican_Can_initModuleConfig(&canCfg, &MODULE_CAN);
    IfxMultican_Can_initModule(&s_can, &canCfg);

    /* Node 0 초기화 — 500kbps */
    IfxMultican_Can_Node_Config nodeCfg;
    IfxMultican_Can_Node_initConfig(&nodeCfg, &s_can);
    nodeCfg.nodeId                  = IfxMultican_NodeId_0;
    nodeCfg.baudrate                = 500000u;
    nodeCfg.rxPin                   = &IfxMultican_RXD0B_P20_7_IN;
    nodeCfg.rxPinMode               = IfxPort_InputMode_pullUp;
    nodeCfg.txPin                   = &IfxMultican_TXD0B_P20_8_OUT;
    nodeCfg.txPinMode               = IfxPort_OutputMode_pushPull;
    IfxMultican_Can_Node_init(&s_node, &nodeCfg);

    /* TX MO */
    {
        IfxMultican_Can_MsgObj_Config cfg;
        IfxMultican_Can_MsgObj_initConfig(&cfg, &s_node);
        cfg.msgObjId    = 1u;
        cfg.messageId   = CAN_ID_DRIVE_STATUS;
        cfg.messageMask = 0x7FFu;
        cfg.frame.dir   = IfxMultican_MsgObjDirection_transmit;
        cfg.frame.dlc   = IfxMultican_DataLengthCode_8;
        IfxMultican_Can_MsgObj_init(&s_moTx, &cfg);
    }

    /* RX MO — DRIVE_CMD 0x100 */
    {
        IfxMultican_Can_MsgObj_Config cfg;
        IfxMultican_Can_MsgObj_initConfig(&cfg, &s_node);
        cfg.msgObjId    = 2u;
        cfg.messageId   = CAN_ID_DRIVE_CMD;
        cfg.messageMask = 0x7FFu;
        cfg.frame.dir   = IfxMultican_MsgObjDirection_receive;
        cfg.frame.dlc   = IfxMultican_DataLengthCode_4;
        IfxMultican_Can_MsgObj_init(&s_moRxDriveCmd, &cfg);
    }

    /* RX MO — MODE_CMD 0x300 */
    {
        IfxMultican_Can_MsgObj_Config cfg;
        IfxMultican_Can_MsgObj_initConfig(&cfg, &s_node);
        cfg.msgObjId    = 3u;
        cfg.messageId   = CAN_ID_MODE_CMD;
        cfg.messageMask = 0x7FFu;
        cfg.frame.dir   = IfxMultican_MsgObjDirection_receive;
        cfg.frame.dlc   = IfxMultican_DataLengthCode_1;
        IfxMultican_Can_MsgObj_init(&s_moRxModeCmd, &cfg);
    }

    /* RX MO — EMERGENCY 0x400 */
    {
        IfxMultican_Can_MsgObj_Config cfg;
        IfxMultican_Can_MsgObj_initConfig(&cfg, &s_node);
        cfg.msgObjId    = 4u;
        cfg.messageId   = CAN_ID_EMERGENCY;
        cfg.messageMask = 0x7FFu;
        cfg.frame.dir   = IfxMultican_MsgObjDirection_receive;
        cfg.frame.dlc   = IfxMultican_DataLengthCode_1;
        IfxMultican_Can_MsgObj_init(&s_moRxEmergency, &cfg);
    }
}

boolean DrvCan_Send(uint32 id, const uint8 *data, uint8 dlc)
{
    IfxMultican_Message txMsg;
    uint32 dataLow  = 0u;
    uint32 dataHigh = 0u;
    uint8  i;

    for (i = 0u; i < dlc && i < 4u; i++)
        dataLow  |= ((uint32)data[i] << (i * 8u));
    for (i = 4u; i < dlc && i < 8u; i++)
        dataHigh |= ((uint32)data[i] << ((i - 4u) * 8u));

    IfxMultican_Message_init(&txMsg, id, dataLow, dataHigh, (IfxMultican_DataLengthCode)dlc);

    return (IfxMultican_Can_MsgObj_sendMessage(&s_moTx, &txMsg) == IfxMultican_Status_ok)
           ? TRUE : FALSE;
}

boolean DrvCan_Receive(CanMsg_t *msg)
{
    IfxMultican_Can_MsgObj *rxMOs[3] = {
        &s_moRxDriveCmd, &s_moRxModeCmd, &s_moRxEmergency
    };
    uint32 ids[3] = { CAN_ID_DRIVE_CMD, CAN_ID_MODE_CMD, CAN_ID_EMERGENCY };
    uint8  i;

    for (i = 0u; i < 3u; i++)
    {
        if (IfxMultican_Can_MsgObj_isRxPending(rxMOs[i]))
        {
            IfxMultican_Message rxMsg;
            if (IfxMultican_Can_MsgObj_readMessage(rxMOs[i], &rxMsg) == IfxMultican_Status_ok)
            {
                uint8 j;
                msg->id  = ids[i];
                msg->dlc = (uint8)rxMsg.lengthCode;
                for (j = 0u; j < 4u; j++)
                    msg->data[j] = (uint8)((rxMsg.data[0] >> (j * 8u)) & 0xFFu);
                for (j = 0u; j < 4u; j++)
                    msg->data[j + 4u] = (uint8)((rxMsg.data[1] >> (j * 8u)) & 0xFFu);
                return TRUE;
            }
        }
    }
    return FALSE;
}
