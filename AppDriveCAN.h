/**********************************************************************************************************************
 * \file AppDriveCAN.h
 * \brief Main ECU CAN interface -- RX commands + TX telemetry
 *
 * RX: DRIVE_CMD (0x100), MODE_CMD (0x300), EMERGENCY (0x400), CMD_FWD (0x500)
 * TX: DRIVE_STATUS (0x101), SENSOR_DATA (0x200), IMU_DATA (0x201),
 *     RESP_ACK (0x501), RESP_NACK (0x502), CAL_DATA (0x503)
 *********************************************************************************************************************/
#ifndef APPDRIVERCAN_H
#define APPDRIVERCAN_H

#include "Ifx_Types.h"

void AppDriveCAN_Init(void);
void AppDriveCAN_Update(void);          /* 10ms: CAN RX + watchdog */
void AppDriveCAN_SendStatus(void);      /* 50ms: DRIVE_STATUS */
void AppDriveCAN_SendSensor(void);      /* 100ms: SENSOR_DATA + IMU_DATA */

#endif /* APPDRIVERCAN_H */
