/**
 * Orrorin Robotic Arm Controller
 * Copyright (C) 2017 q3ok [https://github.com/q3ok/Orrorin-Project]
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 */

/**
 * Configuration.h
 * 
 * Settings file, self-explainable
 * 
 */
#ifndef CONFIGURATION_H
#define CONFIGURATION_H

/* serial port configuration */
#define SERIAL_SPEED 115200 /*bps*/
#define SERIAL_ECHO false /* not working EXACTLY as expected */

/* connected servos configuration */
#define SERVO_MOTION_TICK_MS 10 /* control loop period in milliseconds */
#define SERVO_MAX_SPEED_DEG_PER_S 120 /* max angular speed */
#define SERVO_ACCEL_DEG_PER_S2 300 /* angular acceleration/deceleration */
#define SERVO_PROFILE_SAFE_SPEED_PCT 50 /* 50% of base speed */
#define SERVO_PROFILE_SAFE_ACCEL_PCT 50 /* 50% of base acceleration */
#define SERVO_PROFILE_NORMAL_SPEED_PCT 100 /* 100% of base speed */
#define SERVO_PROFILE_NORMAL_ACCEL_PCT 100 /* 100% of base acceleration */
#define SERVO_PROFILE_FAST_SPEED_PCT 140 /* 140% of base speed */
#define SERVO_PROFILE_FAST_ACCEL_PCT 140 /* 140% of base acceleration */
#define SERVO_PROFILE_DEFAULT 1 /* 0=safe, 1=normal, 2=fast */
#define SERVO_TIME_SYNC_DEFAULT true /* true: all axes try to finish move at the same time */
#define SERVO_COUNT 4 /* amount of servos used in the arm */
#define SERVO_PORT { 11, 9, 10, 6 } /* arduino ports with PWM */
#define SERVO_MIN_POS { 10, 40, 50, 10 } /* minimal angles for servos */
#define SERVO_MAX_POS { 170, 130, 130, 170 } /* maximum angles for servos */
#define SERVO_DEFAULT_POS { 115, 50, 110, 10 } /* default angles for servos (eg. default position, at start) */
#define SERVO_GRIPPER_NO 3 /* first servo is 0, second 1, etc */

/* misc */
#define ORRORIN_VERSION 0.2
#define PROTOCOL_VERSION 0.2

#include "Servo.h"
#include "Command.h"

#endif
