/**********************************************************************************************************************
 * \file AppDriveCAN.h
 * \brief Drive ECU CAN 인터페이스
 *
 * 수신: DRIVE_CMD (0x100), MODE_CMD (0x300), EMERGENCY (0x400)
 * 송신: DRIVE_STATUS (0x101)
 *********************************************************************************************************************/
#ifndef APPDRIVERCAN_H
#define APPDRIVERCAN_H

#include "Ifx_Types.h"

void AppDriveCAN_Init(void);
void AppDriveCAN_Update(void);      /* AppTask_10ms() 에서 호출 */
void AppDriveCAN_Send50ms(void);    /* AppTask_50ms() 에서 호출 (상태 송신) */

#endif /* APPDRIVERCAN_H */
