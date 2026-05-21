/**********************************************************************************************************************
 * \file AppTask.c
 * \brief Main ECU tasks — sensors + motors + CAN + autonomous
 *********************************************************************************************************************/
#include "AppTask.h"
#include "DrvDio.h"
#include "DrvUart.h"
#include "DrvAdc.h"
#include "DrvGtmTimer.h"
#include "DrvBuzzer.h"
#include "DrvUltrasonic.h"
#include "DrvMpu9250.h"
#include "DrvSensorFusion.h"
#include "AppVehicle.h"
#include "AppDriveCAN.h"
#include "AppObstacle.h"
#include "AppAutonomous.h"

#define BAT_LOW_THRESHOLD   6800u
#define TEST_YAW_TRIGGER    15.0f
#define VEHICLE_MODE_MANUAL 0u
#define VEHICLE_MODE_CALIB  1u
#define VEHICLE_MODE_AUTO   2u
#define VEHICLE_MODE_TEST   3u

static uint8 s_melodyIdx   = 0u;
static uint8 s_sendCounter = 0u;
static uint8 s_prevMode    = 0u;

static const uint16 s_lowBatMelody[] = {
    659, 659, 0, 659, 0, 523, 659, 0,
    784, 0, 0, 0, 392, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0
};
#define MELODY_LEN (sizeof(s_lowBatMelody) / sizeof(s_lowBatMelody[0]))

void AppTask_1ms(void)
{
}

void AppTask_10ms(void)
{
    float32 yaw;

    DrvUltrasonic_Trigger();
    DrvSensorFusion_Update();

    /* Mode transition: AUTO start/stop */
    if ((g_vehicleMode == VEHICLE_MODE_AUTO) && (s_prevMode != VEHICLE_MODE_AUTO))
        AppAutonomous_Start();
    else if ((g_vehicleMode != VEHICLE_MODE_AUTO) && (s_prevMode == VEHICLE_MODE_AUTO))
        AppAutonomous_Stop();
    s_prevMode = g_vehicleMode;

    /* TEST mode: yaw correction */
    if (g_vehicleMode == VEHICLE_MODE_TEST)
    {
        if (!AppVehicle_IsTurning())
        {
            yaw = DrvMpu9250_GetYaw();
            if ((yaw > TEST_YAW_TRIGGER) || (yaw < -TEST_YAW_TRIGGER))
                g_vehicleCmd = (uint8)VEHICLE_YAW_ZERO;
            else
                g_vehicleCmd = (uint8)VEHICLE_FORWARD;
        }
    }
    else if (g_vehicleMode == VEHICLE_MODE_AUTO)
    {
        AppAutonomous_Update();
    }

    AppVehicle_Update();
    AppDriveCAN_Update();

    s_sendCounter++;
    if (s_sendCounter >= 5u)
    {
        s_sendCounter = 0u;
        AppDriveCAN_SendStatus();
    }

    DrvMpu9250_ReadSensors();
}

void AppTask_100ms(void)
{
    uint16 batMv;

    DrvDio_ToggleLed0();
    AppDriveCAN_SendSensor();

    batMv = DrvAdc_GetBatteryMv();
    if ((batMv > 0u) && (batMv < BAT_LOW_THRESHOLD))
    {
        if (s_lowBatMelody[s_melodyIdx] != 0u)
            DrvBuzzer_PlayNote(s_lowBatMelody[s_melodyIdx]);
        else
            DrvBuzzer_Off();
        s_melodyIdx++;
        if (s_melodyIdx >= MELODY_LEN) s_melodyIdx = 0u;
    }
    else
    {
        DrvBuzzer_Off();
        s_melodyIdx = 0u;
    }
}
