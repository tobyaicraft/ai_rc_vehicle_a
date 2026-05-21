/**********************************************************************************************************************
 * \file AppVehicle.h
 * \brief 4WD RC Vehicle control module
 *
 * Commands: stop, forward, reverse, spin L/R, 90-deg turn, yaw-zero return
 * Turn90 and YawZero state machines use IMU feedback (DrvMpu9250)
 *********************************************************************************************************************/
#ifndef APPVEHICLE_H
#define APPVEHICLE_H

#include "Ifx_Types.h"

typedef enum
{
    VEHICLE_STOP      = 0,
    VEHICLE_FORWARD   = 1,
    VEHICLE_REVERSE   = 2,
    VEHICLE_SPIN_L    = 3,
    VEHICLE_SPIN_R    = 4,
    VEHICLE_TURN90_L  = 5,
    VEHICLE_TURN90_R  = 6,
    VEHICLE_YAW_ZERO  = 7
} VehicleCommand;

extern volatile uint8   g_vehicleCmd;      /* VehicleCommand */
extern volatile float32 g_vehicleSpeed;    /* base speed [%] (0~100) */
extern volatile uint8   g_vehicleMode;     /* mode (0=MANUAL,1=CALIB,2=AUTO,3=TEST) */

void    AppVehicle_Init(void);
void    AppVehicle_Update(void);           /* 10ms periodic call */
boolean AppVehicle_IsTurning(void);        /* TRUE while Turn90 or YawZero active */

#endif /* APPVEHICLE_H */
