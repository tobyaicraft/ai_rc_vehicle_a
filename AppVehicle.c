/**********************************************************************************************************************
 * \file AppVehicle.c
 * \brief Drive ECU — 모터 실행 전용 (상태 머신 없음)
 *
 * Sensor ECU가 CAN으로 명령을 보내고, Drive ECU는 받은 명령을 즉시 실행.
 * TURN90/YAW_ZERO 완료 판단은 Sensor ECU(IMU 보유)가 전담 → STOP 명령으로 알림.
 *********************************************************************************************************************/
#include "AppVehicle.h"
#include "DrvMotor.h"
#include "DrvAdc.h"
#include "DrvFlash.h"

/******************************************************************************/
/*                           Configuration                                    */
/******************************************************************************/
#define BAT_VREF_MV     8400u
#define BAT_VMIN_MV     6400u
#define BAT_COMP_MAX    8

/******************************************************************************/
/*                           Global Variables                                 */
/******************************************************************************/
volatile uint8   g_vehicleCmd   = VEHICLE_STOP;
volatile float32 g_vehicleSpeed = 50.0f;
volatile uint8   g_vehicleMode  = 0u;

/******************************************************************************/
/*                           Static Functions                                 */
/******************************************************************************/
static sint16 getBatCompensation(void)
{
    uint16 batMv = DrvAdc_GetBatteryMv();
    if ((batMv == 0u) || (batMv >= BAT_VREF_MV)) return 0;
    if (batMv <= BAT_VMIN_MV)                    return BAT_COMP_MAX;
    return (sint16)(((uint32)(BAT_VREF_MV - batMv) * BAT_COMP_MAX)
                    / (BAT_VREF_MV - BAT_VMIN_MV));
}

/******************************************************************************/
/*                           Public API                                       */
/******************************************************************************/
void AppVehicle_Init(void)
{
    g_vehicleCmd   = VEHICLE_STOP;
    g_vehicleSpeed = 50.0f;
}

boolean AppVehicle_IsTurning(void)
{
    /* Drive ECU는 Sensor ECU가 판단 — 항상 FALSE 반환 */
    return FALSE;
}

void AppVehicle_Update(void)
{
    sint16 comp = getBatCompensation();

    sint16 spdFL = (sint16)(((float32)g_calDutyFL + comp) * g_vehicleSpeed / 100.0f);
    sint16 spdFR = (sint16)(((float32)g_calDutyFR + comp) * g_vehicleSpeed / 100.0f);
    sint16 spdRL = (sint16)(((float32)g_calDutyRL + comp) * g_vehicleSpeed / 100.0f);
    sint16 spdRR = (sint16)(((float32)g_calDutyRR + comp) * g_vehicleSpeed / 100.0f);

    sint16 tFL = (sint16)(((float32)g_calDutyFL + comp) * g_calTurnFront / 100.0f * g_vehicleSpeed / 100.0f);
    sint16 tFR = (sint16)(((float32)g_calDutyFR + comp) * g_calTurnFront / 100.0f * g_vehicleSpeed / 100.0f);
    sint16 tRL = (sint16)(((float32)g_calDutyRL + comp) * g_calTurnRear  / 100.0f * g_vehicleSpeed / 100.0f);
    sint16 tRR = (sint16)(((float32)g_calDutyRR + comp) * g_calTurnRear  / 100.0f * g_vehicleSpeed / 100.0f);

    switch ((VehicleCommand)g_vehicleCmd)
    {
    case VEHICLE_FORWARD:
        DrvMotor_SetDuty(MOTOR_FL,  spdFL); DrvMotor_SetDuty(MOTOR_FR,  spdFR);
        DrvMotor_SetDuty(MOTOR_RL,  spdRL); DrvMotor_SetDuty(MOTOR_RR,  spdRR);
        break;

    case VEHICLE_REVERSE:
        DrvMotor_SetDuty(MOTOR_FL, -spdFL); DrvMotor_SetDuty(MOTOR_FR, -spdFR);
        DrvMotor_SetDuty(MOTOR_RL, -spdRL); DrvMotor_SetDuty(MOTOR_RR, -spdRR);
        break;

    case VEHICLE_SPIN_LEFT:
    case VEHICLE_TURN90_L:    /* Sensor ECU가 완료 판단 후 STOP 송신 */
        DrvMotor_SetDuty(MOTOR_FL, -tFL);  DrvMotor_SetDuty(MOTOR_FR,  tFR);
        DrvMotor_SetDuty(MOTOR_RL, -tRL);  DrvMotor_SetDuty(MOTOR_RR,  tRR);
        break;

    case VEHICLE_SPIN_RIGHT:
    case VEHICLE_TURN90_R:
        DrvMotor_SetDuty(MOTOR_FL,  tFL);  DrvMotor_SetDuty(MOTOR_FR, -tFR);
        DrvMotor_SetDuty(MOTOR_RL,  tRL);  DrvMotor_SetDuty(MOTOR_RR, -tRR);
        break;

    case VEHICLE_YAW_ZERO:    /* Sensor ECU가 방향/완료 판단 후 STOP 송신 */
        DrvMotor_SetDuty(MOTOR_FL,  tFL);  DrvMotor_SetDuty(MOTOR_FR, -tFR);
        DrvMotor_SetDuty(MOTOR_RL,  tRL);  DrvMotor_SetDuty(MOTOR_RR, -tRR);
        break;

    default: /* VEHICLE_STOP */
        DrvMotor_Coast(MOTOR_FL); DrvMotor_Coast(MOTOR_FR);
        DrvMotor_Coast(MOTOR_RL); DrvMotor_Coast(MOTOR_RR);
        break;
    }
}
