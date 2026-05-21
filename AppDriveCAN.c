/**********************************************************************************************************************
 * \file AppDriveCAN.c
 * \brief Main ECU CAN — RX commands + TX telemetry
 *********************************************************************************************************************/
#include "AppDriveCAN.h"
#include "DrvCan.h"
#include "AppVehicle.h"
#include "DrvAdc.h"
#include "DrvGtmTimer.h"
#include "DrvFlash.h"
#include "DrvSensorFusion.h"
#include "DrvMpu9250.h"
#include "AppObstacle.h"
#include "IfxCpu.h"

#define WATCHDOG_TIMEOUT_MS  200u

#define FWDCMD_PING       0x10u
#define FWDCMD_CAL_BAT    0x20u
#define FWDCMD_CAL_SAVE   0x21u
#define FWDCMD_CAL_LOAD   0x22u
#define FWDCMD_CAL_DUTY   0x23u
#define FWDCMD_CAL_TURN   0x24u
#define FWDCMD_CAL_QUERY  0x25u
#define FWDCMD_CAL_ERASE  0x26u
#define FWDCMD_RESET      0x30u

static uint32 s_lastDriveCmdTime;

/* ── helpers: pack bytes into uint32 pair ── */
static void packBytes(const uint8 *d, uint32 *lo, uint32 *hi)
{
    *lo = (uint32)d[0] | ((uint32)d[1]<<8) | ((uint32)d[2]<<16) | ((uint32)d[3]<<24);
    *hi = (uint32)d[4] | ((uint32)d[5]<<8) | ((uint32)d[6]<<16) | ((uint32)d[7]<<24);
}

static void sendAck(uint8 origCmd)
{
    DrvCan_SendMsg(CAN_ID_RESP_ACK, (uint32)origCmd, 0u);
}

static void sendNack(uint8 errCode)
{
    DrvCan_SendMsg(CAN_ID_RESP_NACK, (uint32)errCode, 0u);
}

static void sendCalData(void)
{
    uint8 d[8];
    uint32 lo, hi;
    d[0] = g_calDutyFL;
    d[1] = g_calDutyFR;
    d[2] = g_calDutyRL;
    d[3] = g_calDutyRR;
    d[4] = g_calTurnFront;
    d[5] = g_calTurnRear;
    d[6] = (uint8)(g_batMultiplier >> 8);
    d[7] = (uint8)(g_batMultiplier & 0xFFu);
    packBytes(d, &lo, &hi);
    DrvCan_SendMsg(CAN_ID_CAL_DATA, lo, hi);
}

static void handleCmdFwd(const uint8 *data)
{
    uint8 cmd = data[0];

    switch (cmd)
    {
    case FWDCMD_PING:
        sendAck(cmd);
        break;
    case FWDCMD_CAL_DUTY:
        g_calDutyFL = data[1];
        g_calDutyFR = data[2];
        g_calDutyRL = data[3];
        g_calDutyRR = data[4];
        sendAck(cmd);
        break;
    case FWDCMD_CAL_TURN:
        g_calTurnFront = data[1];
        g_calTurnRear  = data[2];
        sendAck(cmd);
        break;
    case FWDCMD_CAL_BAT:
        g_batMultiplier = ((uint16)data[1] << 8) | (uint16)data[2];
        sendAck(cmd);
        break;
    case FWDCMD_CAL_SAVE:
        DrvFlash_SaveCalibration();
        sendAck(cmd);
        break;
    case FWDCMD_CAL_LOAD:
        DrvFlash_LoadCalibration();
        sendAck(cmd);
        break;
    case FWDCMD_CAL_QUERY:
        sendCalData();
        sendAck(cmd);
        break;
    case FWDCMD_CAL_ERASE:
        DrvFlash_EraseSector();
        sendAck(cmd);
        break;
    case FWDCMD_RESET:
        sendAck(cmd);
        IfxCpu_triggerSwReset();
        break;
    default:
        sendNack(cmd);
        break;
    }
}

/******************************************************************************/
/*                           Public API                                       */
/******************************************************************************/
void AppDriveCAN_Init(void)
{
    s_lastDriveCmdTime = g_1ms_counter;
}

void AppDriveCAN_Update(void)
{
    CanMsg_t msg;
    uint32 elapsed;

    while (DrvCan_Receive(&msg) == TRUE)
    {
        switch (msg.id)
        {
        case CAN_ID_DRIVE_CMD:
            g_vehicleCmd   = msg.data[0];
            g_vehicleSpeed = (float32)msg.data[1];
            s_lastDriveCmdTime = g_1ms_counter;
            break;
        case CAN_ID_MODE_CMD:
            g_vehicleMode = msg.data[0];
            break;
        case CAN_ID_EMERGENCY:
            g_vehicleCmd   = (uint8)VEHICLE_STOP;
            g_vehicleSpeed = 0.0f;
            break;
        case CAN_ID_CMD_FWD:
            handleCmdFwd(msg.data);
            break;
        default:
            break;
        }
    }

    elapsed = g_1ms_counter - s_lastDriveCmdTime;
    if (elapsed >= WATCHDOG_TIMEOUT_MS)
    {
        g_vehicleCmd   = (uint8)VEHICLE_STOP;
        g_vehicleSpeed = 0.0f;
    }
}

void AppDriveCAN_SendStatus(void)
{
    uint8 d[8];
    uint32 lo, hi;
    uint16 batMv = DrvAdc_GetBatteryMv();

    d[0] = g_vehicleCmd;
    d[1] = 0u;
    d[2] = 0u;
    d[3] = 0u;
    d[4] = 0u;
    d[5] = (uint8)(batMv >> 8);
    d[6] = (uint8)(batMv & 0xFFu);
    d[7] = 0u;
    packBytes(d, &lo, &hi);
    DrvCan_SendMsg(CAN_ID_DRIVE_STATUS, lo, hi);
}

void AppDriveCAN_SendSensor(void)
{
    uint8 d[8];
    uint32 lo, hi;
    uint16 irL = DrvSensorFusion_GetIrLeft();
    uint16 irR = DrvSensorFusion_GetIrRight();
    uint16 us  = DrvSensorFusion_GetUltrasonic();
    uint8  obs = (uint8)AppObstacle_Detect();
    sint16 rollX10  = (sint16)(DrvMpu9250_GetRoll()  * 10.0f);
    sint16 pitchX10 = (sint16)(DrvMpu9250_GetPitch() * 10.0f);
    sint16 yawX10   = (sint16)(DrvMpu9250_GetYaw()   * 10.0f);

    /* SENSOR_DATA 0x200 */
    d[0] = (uint8)(irL >> 8);   d[1] = (uint8)(irL & 0xFFu);
    d[2] = (uint8)(irR >> 8);   d[3] = (uint8)(irR & 0xFFu);
    d[4] = (uint8)(us >> 8);    d[5] = (uint8)(us & 0xFFu);
    d[6] = obs;                 d[7] = 0u;
    packBytes(d, &lo, &hi);
    DrvCan_SendMsg(CAN_ID_SENSOR_DATA, lo, hi);

    /* IMU_DATA 0x201 */
    d[0] = (uint8)((uint16)rollX10 >> 8);   d[1] = (uint8)((uint16)rollX10 & 0xFFu);
    d[2] = (uint8)((uint16)pitchX10 >> 8);  d[3] = (uint8)((uint16)pitchX10 & 0xFFu);
    d[4] = (uint8)((uint16)yawX10 >> 8);    d[5] = (uint8)((uint16)yawX10 & 0xFFu);
    d[6] = 0u;                              d[7] = 0u;
    packBytes(d, &lo, &hi);
    DrvCan_SendMsg(CAN_ID_IMU_DATA, lo, hi);
}
