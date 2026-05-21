/**********************************************************************************************************************
 * \file Cpu0_Main.c
 * \brief Main ECU (TC237_A) -- motors + sensors + CAN + autonomous driving
 *
 * Init order:
 *   DrvIntc -> DrvDio -> DrvGtmTimer -> DrvBuzzer -> DrvPwm -> DrvUart -> DrvAdc
 *   -> DrvUltrasonic -> DrvSpi -> DrvMotor -> AppVehicle -> DrvFlash_LoadCalibration
 *   -> DrvCan -> IfxCpu_enableInterrupts -> DrvMpu9250_Init -> AppDriveCAN_Init
 *   -> Scheduler loop
 *********************************************************************************************************************/
#include "Ifx_Types.h"
#include "IfxCpu.h"
#include "DrvIntc.h"
#include "DrvDio.h"
#include "DrvGtmTimer.h"
#include "DrvPwm.h"
#include "DrvUart.h"
#include "DrvAdc.h"
#include "DrvSpi.h"
#include "DrvMpu9250.h"
#include "DrvUltrasonic.h"
#include "DrvSensorFusion.h"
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
    DrvUart_Init();              /* ASCLIN0 38400 -- HC-12 (debug output) */
    DrvAdc_Init();               /* VADC -- battery AN0 */
    DrvUltrasonic_Init();        /* HC-SR04: TRIG P02.6, ECHO P02.7 */
    DrvSpi_Init();               /* QSPI3 for MPU-9250 */
    DrvMotor_Init();
    AppVehicle_Init();
    DrvFlash_LoadCalibration();  /* restore calibration from DFLASH */
    DrvCan_Init();               /* MultiCAN Node0 500kbps, P20.7/P20.8 */

    IfxCpu_enableInterrupts();

    DrvMpu9250_Init();           /* requires interrupts enabled (SPI ISR) */
    AppDriveCAN_Init();

    DrvUart_SendString("=== Main ECU Ready (TC237_A) ===\r\n");

    while (1)
    {
        Scheduler_Run();
    }
}
