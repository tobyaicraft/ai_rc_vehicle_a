/**********************************************************************************************************************
 * \file AppDriveCAN.c
 * \brief Drive ECU CAN 수신/송신 처리
 *
 * DRIVE_CMD (0x100) 수신 → AppVehicle 명령 반영
 * DRIVE_STATUS (0x101) 송신 → 매 50ms
 * 통신 단절 200ms 경과 시 자동 정지 (Watchdog)
 *********************************************************************************************************************/
#include "AppDriveCAN.h"
#include "DrvCan.h"
#include "AppVehicle.h"
#include "DrvAdc.h"
#include "DrvGtmTimer.h"

/******************************************************************************/
/*                           Configuration                                    */
/******************************************************************************/
#define CAN_TIMEOUT_MS   200u   /* 통신 단절 판단 시간 */

/******************************************************************************/
/*                           Module Variables                                 */
/******************************************************************************/
static uint32 s_lastCmdMs = 0u;

/******************************************************************************/
/*                           Static Functions                                 */
/******************************************************************************/
static void handleDriveCmd(const uint8 *data)
{
    uint8 dir   = data[0];
    uint8 speed = data[1];

    if (speed > 100u) speed = 100u;
    g_vehicleSpeed = (float32)speed;

    switch (dir)
    {
    case CAN_DIR_STOP:       g_vehicleCmd = VEHICLE_STOP;      break;
    case CAN_DIR_FORWARD:    g_vehicleCmd = VEHICLE_FORWARD;   break;
    case CAN_DIR_BACKWARD:   g_vehicleCmd = VEHICLE_REVERSE;   break;
    case CAN_DIR_TURN_LEFT:  g_vehicleCmd = VEHICLE_SPIN_L;    break;
    case CAN_DIR_TURN_RIGHT: g_vehicleCmd = VEHICLE_SPIN_R;    break;
    case CAN_DIR_TURN90_L:   g_vehicleCmd = VEHICLE_TURN90_L;  break;
    case CAN_DIR_TURN90_R:   g_vehicleCmd = VEHICLE_TURN90_R;  break;
    case CAN_DIR_YAW_ZERO:   g_vehicleCmd = VEHICLE_YAW_ZERO;  break;
    default:                 g_vehicleCmd = VEHICLE_STOP;      break;
    }

    s_lastCmdMs = g_1ms_counter;
}

static void handleModeCmd(const uint8 *data)
{
    /* Drive ECU는 모드 정보를 참고용으로만 저장 */
    g_vehicleMode = data[0];
}

static void handleEmergency(void)
{
    g_vehicleCmd   = VEHICLE_STOP;
    g_vehicleSpeed = 0.0f;
    s_lastCmdMs    = g_1ms_counter;  /* 타임아웃 리셋 (정지 유지) */
}

/******************************************************************************/
/*                           Public API                                       */
/******************************************************************************/
void AppDriveCAN_Init(void)
{
    s_lastCmdMs = g_1ms_counter;
}

void AppDriveCAN_Update(void)
{
    CanMsg_t msg;

    /* 수신 처리 */
    while (DrvCan_Receive(&msg))
    {
        switch (msg.id)
        {
        case CAN_ID_DRIVE_CMD:   handleDriveCmd(msg.data);  break;
        case CAN_ID_MODE_CMD:    handleModeCmd(msg.data);   break;
        case CAN_ID_EMERGENCY:   handleEmergency();         break;
        default: break;
        }
    }

    /* Watchdog: 200ms 동안 DRIVE_CMD 없으면 안전 정지 */
    if ((g_1ms_counter - s_lastCmdMs) > CAN_TIMEOUT_MS)
    {
        g_vehicleCmd   = VEHICLE_STOP;
        g_vehicleSpeed = 0.0f;
    }
}

void AppDriveCAN_Send50ms(void)
{
    uint8  data[8];
    uint16 batMv = DrvAdc_GetBatteryMv();

    data[0] = (uint8)g_vehicleCmd;          /* [0] 현재 명령 상태 */
    data[1] = 0u;                           /* [1,2] 좌전류 (미구현) */
    data[2] = 0u;
    data[3] = 0u;                           /* [3,4] 우전류 (미구현) */
    data[4] = 0u;
    data[5] = (uint8)((batMv >> 8) & 0xFFu); /* [5,6] 배터리 mV */
    data[6] = (uint8)(batMv & 0xFFu);
    data[7] = 0u;                           /* [7] 경고 비트 */

    DrvCan_Send(CAN_ID_DRIVE_STATUS, data, 8u);
}
