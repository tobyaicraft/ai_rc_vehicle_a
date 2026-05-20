/**********************************************************************************************************************
 * \file AppTask.c
 * \brief Drive ECU 태스크
 *
 * Task_1ms  : (없음 — Drive ECU는 UART 프로토콜 불필요)
 * Task_10ms : CAN 수신 처리 + 모터 제어 + IMU 없음
 * Task_100ms: LED 하트비트 + 배터리 UART 디버그 출력
 *********************************************************************************************************************/
#include "AppTask.h"
#include "DrvDio.h"
#include "DrvUart.h"
#include "DrvAdc.h"
#include "DrvGtmTimer.h"
#include "DrvBuzzer.h"
#include "DrvFlash.h"
#include "AppVehicle.h"
#include "AppDriveCAN.h"

/******************************************************************************/
/*                           Configuration                                    */
/******************************************************************************/
#define BAT_LOW_THRESHOLD   6800u

static const uint16 s_lowBatMelody[] = {
    659, 659, 0, 659, 0, 523, 659, 0,
    784, 0, 0, 0, 392, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0
};
#define MELODY_LEN  (sizeof(s_lowBatMelody) / sizeof(s_lowBatMelody[0]))

static uint8  s_melodyIdx   = 0u;
static uint8  s_sendCounter = 0u;   /* 10ms × 5 = 50ms 분주 */

/******************************************************************************/
/*                           Task Functions                                   */
/******************************************************************************/
void AppTask_1ms(void)
{
    /* Drive ECU는 1ms 태스크 없음 */
}

void AppTask_10ms(void)
{
    /* CAN 수신 + Watchdog */
    AppDriveCAN_Update();

    /* 모터 제어 */
    AppVehicle_Update();

    /* 50ms마다 DRIVE_STATUS CAN 송신 */
    s_sendCounter++;
    if (s_sendCounter >= 5u)
    {
        s_sendCounter = 0u;
        AppDriveCAN_Send50ms();
    }
}

void AppTask_100ms(void)
{
    DrvDio_ToggleLed0();

    /* 배터리 디버그 출력 */
    uint16 batMv = DrvAdc_GetBatteryMv();

    /* 저전압 경고 멜로디 */
    if ((batMv > 0u) && (batMv < BAT_LOW_THRESHOLD))
    {
        uint16 note = s_lowBatMelody[s_melodyIdx];
        if (note > 0u) DrvBuzzer_PlayNote(note);
        else           DrvBuzzer_Off();

        s_melodyIdx++;
        if (s_melodyIdx >= MELODY_LEN) s_melodyIdx = 0u;
    }
    else
    {
        DrvBuzzer_Off();
        s_melodyIdx = 0u;
    }
}
