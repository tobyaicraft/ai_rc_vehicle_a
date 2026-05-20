/**********************************************************************************************************************
 * \file Cpu0_Main.c
 * \brief Drive ECU (TC237_A) — 모터 제어 + CAN 수신
 *
 * 초기화 순서:
 *   DrvIntc → DrvDio → DrvGtmTimer → DrvBuzzer → DrvPwm → DrvUart → DrvAdc
 *   → DrvMotor → AppVehicle → DrvFlash → DrvCan → AppDriveCAN
 *   → 인터럽트 Enable → Scheduler loop
 *********************************************************************************************************************/
#include "Ifx_Types.h"
#include "IfxCpu.h"
#include "DrvIntc.h"
#include "DrvDio.h"
#include "DrvGtmTimer.h"
#include "DrvPwm.h"
#include "DrvUart.h"
#include "DrvAdc.h"
#include "DrvMotor.h"
#include "DrvBuzzer.h"
#include "DrvFlash.h"
#include "DrvCan.h"
#include "AppVehicle.h"
#include "AppDriveCAN.h"
#include "Scheduler.h"

void core0_main(void)
{
    DrvIntc_Init();
    DrvDio_Init();
    DrvGtmTimer_Init();
    DrvBuzzer_Init();
    DrvPwm_Init();
    DrvUart_Init();              /* ASCLIN0 38400 — HC-12 (디버그 출력용) */
    DrvAdc_Init();               /* VADC — 배터리 AN0 */
    DrvMotor_Init();
    AppVehicle_Init();
    DrvFlash_LoadCalibration();  /* 캘리브레이션 복원 */
    DrvCan_Init();               /* MultiCAN Node0 500kbps, P20.7/P20.8 */

    IfxCpu_enableInterrupts();

    AppDriveCAN_Init();

    DrvUart_SendString("=== Drive ECU Ready (TC237_A) ===\r\n");

    while (1)
    {
        Scheduler_Run();
    }
}
