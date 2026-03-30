#ifndef VESC_CAN_H
#define VESC_CAN_H

#include "stm32f7xx_hal.h"
#include <stdint.h>

/* -------------------------------------------------------------------------
 * VESC CAN packet IDs (matches VESC firmware comm_can.h)
 * ------------------------------------------------------------------------- */
#define VESC_PKT_SET_DUTY          0
#define VESC_PKT_SET_CURRENT       1
#define VESC_PKT_SET_CURRENT_BRAKE 2
#define VESC_PKT_SET_RPM           3
#define VESC_PKT_STATUS_5          27

/* -------------------------------------------------------------------------
 * Motor / VESC configuration
 * Adjust VESC_CTRL_ID to match the CAN ID set in VESC Tool:
 *   App Settings -> General -> Controller ID
 * Adjust MOTOR_POLE_PAIRS to match your motor.
 *   Flipsky 6374: 14 poles -> 7 pole pairs
 * ------------------------------------------------------------------------- */
#define VESC_CTRL_ID        3       /* CAN controller ID programmed in VESC Tool */
#define MOTOR_POLE_PAIRS    7       /* Flipsky 6374: 14 poles = 7 pairs          */
#define MAX_CURRENT_MA      17000   /* 10 A hard output limit; tune conservatively */

/* Gear/pulley ratio: motor turns per 1 output shaft turn.
 * e.g. 5.0 means the motor spins 5x for every 1 degree of output movement.
 * Set to 1.0 if driving directly (no reduction). */
#define GEAR_RATIO          4.0f

/* Motor direction: 1 = tach increase is positive angle, -1 = invert.
 * Flip to -1 if commanding +90 physically moves the arm the wrong way. */
#define MOTOR_DIRECTION     -1

/* Degrees per tachometer tick at the OUTPUT shaft */
#define TACH_TO_DEG   (360.0f / ((float)(MOTOR_POLE_PAIRS) * 6.0f * (GEAR_RATIO)))

/* -------------------------------------------------------------------------
 * API
 * ------------------------------------------------------------------------- */

/* Configure CAN filter for STATUS_5 and start the peripheral.
 * Call once after MX_CAN1_Init(). */
void VESC_CAN_Init(CAN_HandleTypeDef *hcan);

/* Send a current setpoint in milliamps.
 * Positive = one direction, negative = the other.
 * Automatically clamped to ±MAX_CURRENT_MA. */
void VESC_CAN_SetCurrent(CAN_HandleTypeDef *hcan, int32_t current_ma);

/* Send a braking current (always opposes motion). */
void VESC_CAN_SetCurrentBrake(CAN_HandleTypeDef *hcan, int32_t brake_ma);

/* Read the latest raw tachometer value (updated by the CAN RX ISR). */
int32_t VESC_CAN_GetTach(void);

/* Read the latest position in degrees (floating-point). */
float   VESC_CAN_GetPositionDeg(void);

/* Call this from HAL_CAN_RxFifo0MsgPendingCallback to process incoming frames. */
void VESC_CAN_RxCallback(CAN_HandleTypeDef *hcan);

#endif /* VESC_CAN_H */
