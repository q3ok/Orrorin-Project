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
 * Orrorin_main.cpp
 * 
 * "the main" code
 */
#include "Configuration.h"

Servo hServo[SERVO_COUNT];
int servoPort[SERVO_COUNT] = SERVO_PORT;
int servoMinPos[SERVO_COUNT] = SERVO_MIN_POS;
int servoMaxPos[SERVO_COUNT] = SERVO_MAX_POS;
int servoDefaultPos[SERVO_COUNT] = SERVO_DEFAULT_POS;
int servoCurrentPos[SERVO_COUNT] = SERVO_DEFAULT_POS;
int servoRequestedPos[SERVO_COUNT] = SERVO_DEFAULT_POS;
long servoCurrentPosScaled[SERVO_COUNT] = { 0 };
long servoVelocityScaled[SERVO_COUNT] = { 0 };
unsigned long servoLastTickMs = 0;

const long SERVO_SCALE = 1000L;
const int MOTION_PROFILE_SAFE = 0;
const int MOTION_PROFILE_NORMAL = 1;
const int MOTION_PROFILE_FAST = 2;
int servoMotionProfile = SERVO_PROFILE_DEFAULT;
long servoMaxSpeedPerTick = 1;
long servoAccelPerTick2 = 1;
long servoAxisMaxSpeedPerTick[SERVO_COUNT] = { 0 };
long servoAxisAccelPerTick2[SERVO_COUNT] = { 0 };
bool servoTimeSyncEnabled = SERVO_TIME_SYNC_DEFAULT;

const int SAVED_MOVES_CAPACITY = 100;
int savedMoves[SAVED_MOVES_CAPACITY][SERVO_COUNT];
int savedMovesCount = 0;
int savedMovesCurrentStep = 0;
unsigned long savedMovesLastRun = 0;
unsigned long savedMovesDelay = 1000;
bool playSaved = false;

void resetServoVelocities() {
  for (int i=0; i<SERVO_COUNT; i++) {
    servoVelocityScaled[i] = 0;
  }
}

void setAxisLimitsToBaseProfile() {
  for (int i=0; i<SERVO_COUNT; i++) {
    servoAxisMaxSpeedPerTick[i] = servoMaxSpeedPerTick;
    servoAxisAccelPerTick2[i] = servoAccelPerTick2;
  }
}

void applyMotionProfile(int profile) {
  int speedPct = SERVO_PROFILE_NORMAL_SPEED_PCT;
  int accelPct = SERVO_PROFILE_NORMAL_ACCEL_PCT;

  if (profile == MOTION_PROFILE_SAFE) {
    speedPct = SERVO_PROFILE_SAFE_SPEED_PCT;
    accelPct = SERVO_PROFILE_SAFE_ACCEL_PCT;
  } else if (profile == MOTION_PROFILE_FAST) {
    speedPct = SERVO_PROFILE_FAST_SPEED_PCT;
    accelPct = SERVO_PROFILE_FAST_ACCEL_PCT;
  } else {
    profile = MOTION_PROFILE_NORMAL;
  }

  servoMotionProfile = profile;

  long long speedNumerator = (long long)SERVO_MAX_SPEED_DEG_PER_S * (long long)speedPct * (long long)SERVO_SCALE * (long long)SERVO_MOTION_TICK_MS;
  long long accelNumerator = (long long)SERVO_ACCEL_DEG_PER_S2 * (long long)accelPct * (long long)SERVO_SCALE * (long long)SERVO_MOTION_TICK_MS * (long long)SERVO_MOTION_TICK_MS;

  servoMaxSpeedPerTick = (long)(speedNumerator / 100000LL);
  servoAccelPerTick2 = (long)(accelNumerator / 100000000LL);

  if (servoMaxSpeedPerTick < 1) servoMaxSpeedPerTick = 1;
  if (servoAccelPerTick2 < 1) servoAccelPerTick2 = 1;

  setAxisLimitsToBaseProfile();
  resetServoVelocities();
}

void computeAxisMotionLimits() {
  long maxAbsDistance = 0;
  long absDistance[SERVO_COUNT] = { 0 };

  for (int i=0; i<SERVO_COUNT; i++) {
    long targetScaled = (long)servoRequestedPos[i] * SERVO_SCALE;
    long distance = targetScaled - servoCurrentPosScaled[i];
    absDistance[i] = (distance >= 0) ? distance : -distance;
    if (absDistance[i] > maxAbsDistance) maxAbsDistance = absDistance[i];
  }

  if (maxAbsDistance <= 0) {
    setAxisLimitsToBaseProfile();
    return;
  }

  for (int i=0; i<SERVO_COUNT; i++) {
    if (absDistance[i] == 0) {
      servoAxisMaxSpeedPerTick[i] = 1;
      servoAxisAccelPerTick2[i] = 1;
      continue;
    }

    long scaledMaxSpeed = ((long long)servoMaxSpeedPerTick * (long long)absDistance[i]) / (long long)maxAbsDistance;
    long scaledAccel = ((long long)servoAccelPerTick2 * (long long)absDistance[i]) / (long long)maxAbsDistance;

    if (scaledMaxSpeed < 1) scaledMaxSpeed = 1;
    if (scaledAccel < 1) scaledAccel = 1;

    servoAxisMaxSpeedPerTick[i] = scaledMaxSpeed;
    servoAxisAccelPerTick2[i] = scaledAccel;
  }
}

void servoTick() {
  unsigned long currentMs = millis();
  if (currentMs - servoLastTickMs < SERVO_MOTION_TICK_MS) return;
  servoLastTickMs = currentMs;

  if (servoTimeSyncEnabled) computeAxisMotionLimits();

  for (int i=0;i<SERVO_COUNT;i++) {
    long accelPerTick = servoTimeSyncEnabled ? servoAxisAccelPerTick2[i] : servoAccelPerTick2;
    long maxSpeedPerTick = servoTimeSyncEnabled ? servoAxisMaxSpeedPerTick[i] : servoMaxSpeedPerTick;

    long targetScaled = (long)servoRequestedPos[i] * SERVO_SCALE;
    long currentScaled = servoCurrentPosScaled[i];
    long distance = targetScaled - currentScaled;
    long absDistance = (distance >= 0) ? distance : -distance;

    long velocity = servoVelocityScaled[i];
    long absVelocity = (velocity >= 0) ? velocity : -velocity;

    if (absDistance == 0 && absVelocity == 0) continue;

    long long stoppingDistance = ((long long)absVelocity * (long long)absVelocity) / (2LL * (long long)accelPerTick);

    if (absDistance <= (long)stoppingDistance) {
      if (absVelocity > accelPerTick) absVelocity -= accelPerTick;
      else absVelocity = 0;
    } else if (absVelocity < maxSpeedPerTick) {
      absVelocity += accelPerTick;
      if (absVelocity > maxSpeedPerTick) absVelocity = maxSpeedPerTick;
    }

    long dir = 0;
    if (distance > 0) dir = 1;
    if (distance < 0) dir = -1;

    long step = dir * absVelocity;
    if (step > absDistance) step = absDistance;
    if (step < -absDistance) step = -absDistance;
    long absStep = (step >= 0) ? step : -step;

    servoCurrentPosScaled[i] = currentScaled + step;
    if (step == 0) servoVelocityScaled[i] = 0;
    else servoVelocityScaled[i] = step;

    long newPos = (servoCurrentPosScaled[i] + (SERVO_SCALE / 2L)) / SERVO_SCALE;
    if (newPos < servoMinPos[i]) newPos = servoMinPos[i];
    if (newPos > servoMaxPos[i]) newPos = servoMaxPos[i];

    if (newPos != servoCurrentPos[i]) {
      servoCurrentPos[i] = (int)newPos;
      hServo[i].write(servoCurrentPos[i]);
    }

    if (servoCurrentPosScaled[i] == targetScaled && absStep <= accelPerTick) {
      servoVelocityScaled[i] = 0;
    }
  }
}

bool servoRequestPos(int servo, int pos) {
  if (servo < 0 || servo >= SERVO_COUNT) return false;
  if (pos < servoMinPos[servo] || pos > servoMaxPos[servo]) return false;
  servoRequestedPos[servo] = pos;
  return true;
}

void setup() {
  Serial.begin(SERIAL_SPEED);
  Serial.println("Orrorin Robotic Arm Controller");
  Serial.setTimeout(100); /* to avoid lags in communication */
  
  for (int i=0;i<SERVO_COUNT;i++) {
    hServo[i].attach( servoPort[i] );
    hServo[i].write( servoDefaultPos[i] );
    servoCurrentPosScaled[i] = (long)servoDefaultPos[i] * SERVO_SCALE;
    servoVelocityScaled[i] = 0;
    delay(30); /* wait for reach */
  }

  applyMotionProfile(servoMotionProfile);
  servoLastTickMs = millis();

  Serial.println("READY");
}

void loop() {
  if ( Serial.available() > 0 ) {
    String serialData = Serial.readStringUntil('\n');
    Command cmd(serialData);
    if (cmd.getInstruction() == "G0") { /* set positions for all servos */
      for (int i=0;i<cmd.getParamCount();i++) {
        if (i >= SERVO_COUNT) break;
        if (!servoRequestPos(i, (cmd.getParam(i+1)).toInt() )) {
          Serial.print("G0: Could not set servo ");
          Serial.print(i);
          Serial.print(" to angle ");
          Serial.println(cmd.getParam(i+1));
        }
      }
      Serial.println("ok");
    } else
    if (cmd.getInstruction() == "M201") { /* set motion profile: 0=safe, 1=normal, 2=fast */
      if (cmd.getParamCount() != 1) {
        Serial.println("M201: Wrong number of parameters");
      } else {
        int profile = (cmd.getParam(1)).toInt();
        if (profile < MOTION_PROFILE_SAFE || profile > MOTION_PROFILE_FAST) {
          Serial.println("M201: Profile out of range (0..2)");
        } else {
          applyMotionProfile(profile);
          Serial.print("ok PROFILE:");
          Serial.println(servoMotionProfile);
        }
      }
    } else
    if (cmd.getInstruction() == "M202") { /* get current motion profile and limits */
      Serial.print("ok PROFILE:");
      Serial.print(servoMotionProfile);
      Serial.print(" TIME_SYNC:");
      Serial.print(servoTimeSyncEnabled ? 1 : 0);
      Serial.print(" MAX_SPEED_PER_TICK:");
      Serial.print(servoMaxSpeedPerTick);
      Serial.print(" ACCEL_PER_TICK2:");
      Serial.println(servoAccelPerTick2);
    } else
    if (cmd.getInstruction() == "M203") { /* set time synchronization mode: 0=off, 1=on */
      if (cmd.getParamCount() != 1) {
        Serial.println("M203: Wrong number of parameters");
      } else {
        int mode = (cmd.getParam(1)).toInt();
        if (mode != 0 && mode != 1) {
          Serial.println("M203: Mode out of range (0..1)");
        } else {
          servoTimeSyncEnabled = (mode == 1);
          setAxisLimitsToBaseProfile();
          resetServoVelocities();
          Serial.print("ok TIME_SYNC:");
          Serial.println(servoTimeSyncEnabled ? 1 : 0);
        }
      }
    } else
    if (cmd.getInstruction() == "M204") { /* get time synchronization mode */
      Serial.print("ok TIME_SYNC:");
      Serial.println(servoTimeSyncEnabled ? 1 : 0);
    } else
    if (cmd.getInstruction() == "G1") { /* set position for specific servo */
      if (cmd.getParamCount() != 2) {
        Serial.println("G1: Wrong number of parameters");
      } else {
        if (!servoRequestPos( (cmd.getParam(1)).toInt(), (cmd.getParam(2)).toInt() ) ) {
          Serial.println("G1: This move is not allowed");
        } else {
          Serial.println("ok");
        }
      }
    } else
    if (cmd.getInstruction() == "G28") { /*  G28: Move to Origin (Home) */
      for (int i=0;i<SERVO_COUNT;i++) {
        servoRequestPos(i,servoDefaultPos[i]);
      }
      Serial.println("ok");
    } else
    if (cmd.getInstruction() == "M0") { /* force stop, disable servo control, restart needed */
      for ( int i=0; i<SERVO_COUNT; i++ ) {
        hServo[i].detach();
      }
      Serial.println("ok HALTED");
      for (;;) {}
    } else
    if (cmd.getInstruction() == "M10") { /* open gripper */
      servoRequestPos(SERVO_GRIPPER_NO, servoMaxPos[SERVO_GRIPPER_NO]);
      Serial.println("ok");
    } else
    if (cmd.getInstruction() == "M11") { /* close gripper */
      servoRequestPos(SERVO_GRIPPER_NO, servoMinPos[SERVO_GRIPPER_NO]);
      Serial.println("ok");
    } else
    if (cmd.getInstruction() == "M114") { /* M114: Get Current Position */
      Serial.print("ok");
      for (int i=0; i<SERVO_COUNT; i++) {
        Serial.print(" ");
        Serial.print(servoCurrentPos[i]);
      }
      Serial.println();
    } else
    if (cmd.getInstruction() == "M115") { /* M115: Get Firmware Version and Capabilities */
      Serial.print("ok ");
      Serial.print("PROTOCOL_VERSION:");
      Serial.print(PROTOCOL_VERSION);
      Serial.print(" FIRMWARE_NAME:Orrorin FIRMWARE_VERSION:");
      Serial.print(ORRORIN_VERSION);
      Serial.println();
    } else
    if (cmd.getInstruction() == "S0") { /* save position as next move in sequence */
      if (savedMovesCount >= SAVED_MOVES_CAPACITY) {
        Serial.println("S0: Maximum number of moves already saved");
      } else {
        for (int i=0;i<SERVO_COUNT;i++) {
          savedMoves[savedMovesCount][i] = servoCurrentPos[i];
        }
        savedMovesCount++;
        Serial.println("ok");
      }
    } else
    if (cmd.getInstruction() == "S1") { /* display all saved positions from sequence (with G0) */
      for (int i=0;i<savedMovesCount;i++) {
        Serial.print("G0");
        for (int j=0;j<SERVO_COUNT;j++) {
          Serial.print(" ");
          Serial.print(savedMoves[i][j]);
        }
        Serial.println();
      }
      Serial.println("ok");
    } else
    if (cmd.getInstruction() == "S2") { /* remove last saved instruction */
      if (--savedMovesCount<0) savedMovesCount=0;
      if (savedMovesCount == 0) {
        savedMovesCurrentStep = 0;
        playSaved = false;
      } else if (savedMovesCurrentStep >= savedMovesCount) {
        savedMovesCurrentStep = 0;
      }
      Serial.println("ok");
    } else
    if (cmd.getInstruction() == "S9") { /* play/pause played moves */
      if (savedMovesCount == 0) {
        playSaved = false;
        Serial.println("S9: No saved moves to play");
      } else {
        playSaved=!playSaved;
        if (savedMovesCurrentStep >= savedMovesCount) savedMovesCurrentStep = 0;
        Serial.println("ok");
      }
    } else {
      String instruction = cmd.getInstruction();
      if (instruction.length() > 0) {
        Serial.print(instruction);
        Serial.println(": Unknown command");
      }
    }
    if (SERIAL_ECHO) Serial.println(cmd.getInstruction());
    Serial.flush();
  }

  if (playSaved) {
    if (savedMovesCount <= 0) {
      playSaved = false;
    }
    unsigned long currentMs = millis();
    if (playSaved && (currentMs - savedMovesLastRun >= savedMovesDelay)) {
      /* next run should be done, the time has already gone */
      for (int i=0;i<SERVO_COUNT;i++) {
        servoRequestPos(i, savedMoves[savedMovesCurrentStep][i]);
      }
      if (++savedMovesCurrentStep >= savedMovesCount) savedMovesCurrentStep=0;
      savedMovesLastRun = currentMs;
    }
  }
  
  servoTick();

}
