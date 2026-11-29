#include <Wire.h>

const uint8_t MPU_ADDR = 0x68;

// Full-scale ranges: ±4 g and ±500 °/s. On the defaults (±2 g, ±250 °/s) impacts clipped at 2.000 g and
// strong flips reached ~247 °/s, so harder flips would all have read the same.
const uint8_t REG_PWR_MGMT_1  = 0x6B;
const uint8_t REG_GYRO_CONFIG = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_CONFIG      = 0x1A;
// Digital low-pass filter, 21 Hz accel / 20 Hz gyro. The chip's default (260 Hz) is far above the 50 Hz sampling,
// so vibration aliases into the readings. Lifts and flips are a few Hz, so they read the same.
const uint8_t DLPF_20HZ       = 0x04;
const uint8_t GYRO_RANGE_500DPS = 0x08; // FS_SEL = 1
const uint8_t ACCEL_RANGE_4G    = 0x08; // AFS_SEL = 1
const float ACCEL_SCALE = 8192.0f; // LSB/g at ±4 g
const float GYRO_SCALE  = 65.5f;   // LSB/(°/s) at ±500 °/s

// Timing intervals (ms)
const unsigned long CALIBRATION_MS         = 2000;
const unsigned long SAMPLE_INTERVAL_MS     = 20;
const unsigned long SETTLE_HOLD_MS         = 400;
const unsigned long REARM_DELAY_MS         = 200;
const unsigned long TWITCH_MAX_DURATION_MS = 400;
const unsigned long HOLD_REQUIRED_MS       = 1000;
// Settled this long far from the calibrated rest means the sensor has moved in its mount, so that pose becomes the
// new calibrated rest. Long enough that nobody holds a heavy table that still.
const unsigned long REHOME_MS              = 10000;
const unsigned long STEADY_WINDOW_MS       = 500;

// Thresholds (tune to your tabletop mass and mounting)
// "At rest" is measured from the rest angle, which is relearned every time the table is set down, so these only
// have to cover wobble, not a table that lands a few degrees off.
const float REST_TOL_G          = 0.10f;
// A settled table this close to the calibrated rest is back at rest in every state and is never a hold, so no state
// can wait forever for an angle it remembered wrongly. New rest angles are only taken from inside it.
const float REST_FROM_HOME_G    = 0.10f;
const float GYRO_STILL_DPS      = 6.0f;

const float HOLD_ACCEL_MIN_G    = 0.12f;
const float HOLD_STABLE_TOL_G   = 0.10f;
// HOLD_START waits until the table has stayed in place, turning slower than this, for HOLD_ANNOUNCE_MS. A hand-held
// table wobbles, so this is looser than "still"; the top of a quick lift is only that slow for a moment.
const float HOLD_STEADY_DPS     = 30.0f;
const unsigned long HOLD_ANNOUNCE_MS = 150;

const float FLIP_ACCEL_MIN_G    = 0.35f;
// After the twitch window, a lift that isn't holding only becomes a FLIP (no hold possible) once it tips past the
// hold angle or has turned faster than this. A gentle lift can take as long as it needs to reach the hold angle.
const float FLIP_SPEED_DPS      = 80.0f;

// Settled = still AND no longer creeping: within this of where it stopped. Stops a slow, careful lift (under the
// gyro's "still") from being taken as the table set down partway up.
const float SETTLE_DRIFT_G      = 0.02f;

// Rest tracking: two 500 ms windows whose average pose differs by less than this mean the table isn't turning
// (under about 1 °/s), so the gyro's leftover reading is drift.
const float STEADY_ACCEL_G      = 0.01f;
// The gyro zero moves at most this much per steady window, so a slow spin on the spot can't drag it far.
const float BIAS_STEP_MAX_DPS   = 0.5f;

// Calibration restarts if the readings wandered more than this during its 2 s.
const float CALIB_MAX_ACCEL_SPREAD_G  = 0.05f;
const float CALIB_MAX_GYRO_SPREAD_DPS = 5.0f;

// 2-sample moving average buffers
const uint8_t WINDOW_SIZE = 2;
float axBuf[WINDOW_SIZE] = {0.0f};
float azBuf[WINDOW_SIZE] = {0.0f};
float gxBuf[WINDOW_SIZE] = {0.0f};
float gyBuf[WINDOW_SIZE] = {0.0f};
float gzBuf[WINDOW_SIZE] = {0.0f};
uint8_t bufIndex = 0;
uint8_t sampleCount = 0;

float avgAx = 0.0f;
float avgAz = 0.0f;
float avgGx = 0.0f;
float avgGy = 0.0f;
float avgGz = 0.0f;

// Calibration baseline values (first 2 seconds)
float axStart = 0.0f;
float azStart = 0.0f;
// The rest angle from calibration. axStart/azStart follow the table but never stray further than REST_FROM_HOME_G.
float axHome = 0.0f;
float azHome = 0.0f;
float gxBias  = 0.0f;
float gyBias  = 0.0f;
float gzBias  = 0.0f;

double calibAxSum = 0.0;
double calibAzSum = 0.0;
double calibGxSum = 0.0;
double calibGySum = 0.0;
double calibGzSum = 0.0;
uint16_t calibSamples = 0;
// Min and max of ax, ay, az, gx, gy, gz during calibration
float calibMin[6];
float calibMax[6];

// Rest tracking
unsigned long settledSinceMs = 0;
float settleAx = 0.0f, settleAz = 0.0f;
unsigned long winStartMs = 0;
uint8_t winSamples = 0;
float winSum[6];
float prevWinAx = 0.0f, prevWinAy = 0.0f, prevWinAz = 0.0f;
bool havePrevWin = false;

enum GameState {
  STATE_CALIBRATING,
  STATE_SCENARIO_SELECT,
  STATE_SENSING,
  STATE_TWITCH,
  STATE_HOLD,
  STATE_FLIPPING,
  STATE_COOLDOWN
};

GameState state = STATE_CALIBRATING;

unsigned long bootMs = 0;
unsigned long lastSampleMs = 0;
unsigned long endedRoundMs = 0;

// Sensing, twitch & hold tracking
unsigned long sensingStartMs = 0;
float sensingPeakGyro = 0.0f;
unsigned long lastTwitchMs = 0;
unsigned long startTimeMs = 0;

bool holdingAngle = false;
bool holdAnnounced = false;
unsigned long holdStartMs = 0;
unsigned long holdSteadySinceMs = 0;
float holdBaseAx = 0.0f;
float holdBaseAz = 0.0f;

// Commands from the PC, one per line (see README)
char commandBuf[16];
uint8_t commandLen = 0;

// Returns 0 on success, otherwise the Wire error code (e.g. 2 = sensor didn't answer: check wiring).
uint8_t writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission();
}

// Every return to idle is announced, so the PC always knows the table is back down.
void announceScenarioSelect() {
  Serial.println("STATUS:SCENARIO_SELECT (TWITCH to scroll, HOLD 1s to select)");
}

// Sent once the table is tilted AND still, with the ms left until the hold completes, so the PC can fill a bar in
// step. Waiting for stillness keeps it quiet while the table only swings through the hold angle.
void announceHoldStart(unsigned long now) {
  unsigned long held = now - holdStartMs;
  Serial.print("STATUS:HOLD_START ");
  Serial.println(held < HOLD_REQUIRED_MS ? HOLD_REQUIRED_MS - held : 0UL);
  holdAnnounced = true;
}

float homeDelta(float ax, float az) {
  float dx = ax - axHome;
  float dz = az - azHome;
  return sqrt(dx * dx + dz * dz);
}

// Wherever the table has just been set down becomes "at rest" from now on, if it's near the calibrated rest.
void adoptRest() {
  if (homeDelta(avgAx, avgAz) > REST_FROM_HOME_G) return;
  axStart = avgAx;
  azStart = avgAz;
}

void returnToIdle() {
  state = STATE_SCENARIO_SELECT;
  announceScenarioSelect();
}

void startSteadyWindow(unsigned long now) {
  winStartMs = now;
  winSamples = 0;
  for (uint8_t i = 0; i < 6; i++) winSum[i] = 0.0f;
}

// Every STEADY_WINDOW_MS, compares the window's average pose with the last one. A table that hasn't changed pose
// isn't turning, so whatever the gyro still reads is drift: the gyro zero absorbs it, and while idle the rest
// angle follows too. This keeps "still" and "at rest" true to the table as the sensor warms up and settles.
void trackRest(unsigned long now, float ax, float ay, float az, float gx, float gy, float gz) {
  const float v[6] = {ax, ay, az, gx, gy, gz};
  for (uint8_t i = 0; i < 6; i++) winSum[i] += v[i];
  winSamples++;
  if (now - winStartMs < STEADY_WINDOW_MS) return;

  float mAx = winSum[0] / winSamples;
  float mAy = winSum[1] / winSamples;
  float mAz = winSum[2] / winSamples;
  bool steady = havePrevWin && fabs(mAx - prevWinAx) < STEADY_ACCEL_G && fabs(mAy - prevWinAy) < STEADY_ACCEL_G &&
                fabs(mAz - prevWinAz) < STEADY_ACCEL_G;
  if (steady) {
    gxBias += constrain(winSum[3] / winSamples, -BIAS_STEP_MAX_DPS, BIAS_STEP_MAX_DPS);
    gyBias += constrain(winSum[4] / winSamples, -BIAS_STEP_MAX_DPS, BIAS_STEP_MAX_DPS);
    gzBias += constrain(winSum[5] / winSamples, -BIAS_STEP_MAX_DPS, BIAS_STEP_MAX_DPS);
    if (state == STATE_SCENARIO_SELECT && homeDelta(mAx, mAz) <= REST_FROM_HOME_G) {
      axStart = mAx;
      azStart = mAz;
    }
  }
  prevWinAx = mAx;
  prevWinAy = mAy;
  prevWinAz = mAz;
  havePrevWin = true;
  startSteadyWindow(now);
}

void startCalibration(unsigned long now) {
  calibAxSum = calibAzSum = calibGxSum = calibGySum = calibGzSum = 0.0;
  calibSamples = 0;
  holdingAngle = false;
  holdAnnounced = false;
  for (uint8_t i = 0; i < 6; i++) {
    calibMin[i] = 1e9f;
    calibMax[i] = -1e9f;
  }
  bootMs = now;
  state = STATE_CALIBRATING;
  Serial.println("*** STATE: STATE_CALIBRATING ***");
}

void runCommand(const char* cmd) {
  if (strcmp(cmd, "PING") == 0) {
    Serial.println("PONG RAGE_QUIT");
  } else if (strcmp(cmd, "CAL") == 0) {
    startCalibration(millis());
  }
}

void readCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (commandLen > 0) {
        commandBuf[commandLen] = '\0';
        runCommand(commandBuf);
        commandLen = 0;
      }
    } else if (commandLen < sizeof(commandBuf) - 1) {
      commandBuf[commandLen++] = (char)toupper(c);
    }
  }
}

float computeAverage(const float* buf, uint8_t count) {
  if (count == 0) return 0.0f;
  float sum = 0.0f;
  for (uint8_t i = 0; i < count; i++) {
    sum += buf[i];
  }
  return sum / count;
}

float maxAbsThree(float a, float b, float c) {
  float m = fabs(a);
  if (fabs(b) > m) m = fabs(b);
  if (fabs(c) > m) m = fabs(c);
  return m;
}

bool readRawSensors(float& axOut, float& ayOut, float& azOut, float& gxOut, float& gyOut, float& gzOut) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  const uint8_t BYTES_TO_READ = 14;
  Wire.requestFrom(MPU_ADDR, BYTES_TO_READ, (uint8_t)true);
  if (Wire.available() != BYTES_TO_READ) {
    return false;
  }

  int16_t rawAx = (Wire.read() << 8) | Wire.read(); // 0x3B–0x3C
  int16_t rawAy = (Wire.read() << 8) | Wire.read(); // 0x3D–0x3E (only used to tell whether the table is steady)
  int16_t rawAz = (Wire.read() << 8) | Wire.read(); // 0x3F–0x40

  (void)Wire.read(); (void)Wire.read();              // 0x41–0x42 (Temp skipped)

  int16_t rawGx = (Wire.read() << 8) | Wire.read(); // 0x43–0x44
  int16_t rawGy = (Wire.read() << 8) | Wire.read(); // 0x45–0x46
  int16_t rawGz = (Wire.read() << 8) | Wire.read(); // 0x47–0x48

  axOut = rawAx / ACCEL_SCALE;
  ayOut = rawAy / ACCEL_SCALE;
  azOut = rawAz / ACCEL_SCALE;
  gxOut = rawGx / GYRO_SCALE;
  gyOut = rawGy / GYRO_SCALE;
  gzOut = rawGz / GYRO_SCALE;
  return true;
}

void pushSample(float ax, float az, float gx, float gy, float gz) {
  axBuf[bufIndex] = ax;
  azBuf[bufIndex] = az;
  gxBuf[bufIndex] = gx;
  gyBuf[bufIndex] = gy;
  gzBuf[bufIndex] = gz;

  bufIndex = (bufIndex + 1) % WINDOW_SIZE;
  if (sampleCount < WINDOW_SIZE) {
    sampleCount++;
  }

  avgAx = computeAverage(axBuf, sampleCount);
  avgAz = computeAverage(azBuf, sampleCount);
  avgGx = computeAverage(gxBuf, sampleCount);
  avgGy = computeAverage(gyBuf, sampleCount);
  avgGz = computeAverage(gzBuf, sampleCount);
}

void printRow(unsigned long now) {
  Serial.print(now - startTimeMs);
  Serial.print(',');
  Serial.print(avgAx, 3);
  Serial.print(',');
  Serial.print(avgAz, 3);
  Serial.print(',');
  Serial.print(avgGx, 2);
  Serial.print(',');
  Serial.print(avgGy, 2);
  Serial.print(',');
  Serial.println(avgGz, 2);
}

void setup() {
  Serial.begin(115200);
  unsigned long startWait = millis();
  while (!Serial && (millis() - startWait < 3000)) {
    ;
  }

  Wire.begin();

  // Wake MPU6050, then set the wider ranges that ACCEL_SCALE and GYRO_SCALE assume
  uint8_t error = writeRegister(REG_PWR_MGMT_1, 0x00);
  if (error == 0) error = writeRegister(REG_GYRO_CONFIG, GYRO_RANGE_500DPS);
  if (error == 0) error = writeRegister(REG_ACCEL_CONFIG, ACCEL_RANGE_4G);
  if (error == 0) error = writeRegister(REG_CONFIG, DLPF_20HZ);

  if (error != 0) {
    Serial.print("MPU6050 init failed, error: ");
    Serial.println(error);
    while (true) {
      delay(1000);
    }
  }

  Serial.println("t_ms,ax,az,gx,gy,gz");
  startCalibration(millis());
  lastSampleMs = bootMs;
}

void loop() {
  readCommands();
  unsigned long now = millis();

  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    lastSampleMs += SAMPLE_INTERVAL_MS;

    float axRaw = 0.0f, ayRaw = 0.0f, azRaw = 0.0f, gxRaw = 0.0f, gyRaw = 0.0f, gzRaw = 0.0f;
    if (!readRawSensors(axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw)) {
      return;
    }

    if (state == STATE_CALIBRATING) {
      const float v[6] = {axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw};
      for (uint8_t i = 0; i < 6; i++) {
        if (v[i] < calibMin[i]) calibMin[i] = v[i];
        if (v[i] > calibMax[i]) calibMax[i] = v[i];
      }
      calibAxSum += axRaw;
      calibAzSum += azRaw;
      calibGxSum += gxRaw;
      calibGySum += gyRaw;
      calibGzSum += gzRaw;
      calibSamples++;

      if (now - bootMs >= CALIBRATION_MS && calibSamples > 0) {
        float accelSpread = 0.0f, gyroSpread = 0.0f;
        for (uint8_t i = 0; i < 3; i++) accelSpread = max(accelSpread, calibMax[i] - calibMin[i]);
        for (uint8_t i = 3; i < 6; i++) gyroSpread = max(gyroSpread, calibMax[i] - calibMin[i]);
        if (accelSpread > CALIB_MAX_ACCEL_SPREAD_G || gyroSpread > CALIB_MAX_GYRO_SPREAD_DPS) {
          // A table that moved while calibrating would give a wrong rest angle and gyro zero.
          Serial.println("STATUS:CALIBRATION_MOVED (keep the table still)");
          startCalibration(now);
          return;
        }

        axStart = calibAxSum / calibSamples;
        azStart = calibAzSum / calibSamples;
        axHome = axStart;
        azHome = azStart;
        gxBias  = calibGxSum / calibSamples;
        gyBias  = calibGySum / calibSamples;
        gzBias  = calibGzSum / calibSamples;

        for (uint8_t i = 0; i < WINDOW_SIZE; i++) {
          axBuf[i] = axStart;
          azBuf[i] = azStart;
          gxBuf[i] = 0.0f;
          gyBuf[i] = 0.0f;
          gzBuf[i] = 0.0f;
        }
        bufIndex = 0;
        sampleCount = WINDOW_SIZE;
        avgAx = axStart;
        avgAz = azStart;
        avgGx = 0.0f;
        avgGy = 0.0f;
        avgGz = 0.0f;

        holdingAngle = false;
        holdAnnounced = false;
        settledSinceMs = now;
        settleAx = axStart;
        settleAz = azStart;
        havePrevWin = false;
        startSteadyWindow(now);
        state = STATE_SCENARIO_SELECT;
        Serial.println("*** STATE: STATE_SCENARIO_SELECT *** (TWITCH to scroll, HOLD 1s to select)");
      }
      return;
    }

    pushSample(axRaw, azRaw, gxRaw - gxBias, gyRaw - gyBias, gzRaw - gzBias);
    trackRest(now, axRaw, ayRaw, azRaw, gxRaw - gxBias, gyRaw - gyBias, gzRaw - gzBias);
    if (state == STATE_SENSING || state == STATE_FLIPPING) {
      printRow(now);
    }

    float dAx = avgAx - axStart;
    float dAz = avgAz - azStart;
    float accelDelta = sqrt(dAx * dAx + dAz * dAz);
    float peakGyroDps = maxAbsThree(avgGx, avgGy, avgGz);

    bool still = peakGyroDps <= GYRO_STILL_DPS;
    float dSx = avgAx - settleAx;
    float dSz = avgAz - settleAz;
    if (!still || sqrt(dSx * dSx + dSz * dSz) > SETTLE_DRIFT_G) {
      settledSinceMs = now;
      settleAx = avgAx;
      settleAz = avgAz;
    }
    unsigned long settledForMs = now - settledSinceMs;

    bool nearRest = (accelDelta <= REST_TOL_G) && still;
    bool nearHome = homeDelta(avgAx, avgAz) <= REST_FROM_HOME_G;
    // Set down a little off the old rest: settled for a moment below the hold angle, or anywhere near the calibrated
    // rest. It becomes the new rest, so a table that lands or is put down a few degrees off is always back at rest.
    bool setDown = (settledForMs >= SETTLE_HOLD_MS) && (accelDelta < HOLD_ACCEL_MIN_G || nearHome);

    bool holdElevated = (accelDelta >= HOLD_ACCEL_MIN_G) && (accelDelta < FLIP_ACCEL_MIN_G) && !nearHome;

    if (state != STATE_SCENARIO_SELECT && state != STATE_COOLDOWN && !nearHome && settledForMs >= REHOME_MS) {
      axHome = axStart = avgAx;
      azHome = azStart = avgAz;
      if (holdAnnounced) Serial.println("STATUS:HOLD_CANCEL");
      holdingAngle = false;
      holdAnnounced = false;
      Serial.println("STATUS:REHOMED (the sensor moved, so this angle is the new rest)");
      returnToIdle();
      return;
    }

    if (state == STATE_HOLD) {
      // Held selection stays active until the table is lowered back to rest
      if (nearRest || setDown) {
        if (setDown) adoptRest();
        returnToIdle();
      }
      return;
    }

    bool canHold = (state == STATE_SCENARIO_SELECT || state == STATE_SENSING || state == STATE_TWITCH);
    if (canHold) {
      if (!holdingAngle) {
        if (holdElevated) {
          holdingAngle = true;
          holdAnnounced = false;
          holdStartMs = now;
          holdSteadySinceMs = now;
          holdBaseAx = avgAx;
          holdBaseAz = avgAz;
        }
      } else if (!holdElevated) {
        holdingAngle = false;
        if (holdAnnounced) Serial.println("STATUS:HOLD_CANCEL");
        holdAnnounced = false;
      } else {
        float dHoldAx = avgAx - holdBaseAx;
        float dHoldAz = avgAz - holdBaseAz;
        bool inPlace = sqrt(dHoldAx * dHoldAx + dHoldAz * dHoldAz) <= HOLD_STABLE_TOL_G;

        // Moved more than HOLD_STABLE_TOL_G: the hold starts again from here, so a lift swinging back through the
        // hold angle never completes one.
        if (!inPlace) {
          holdBaseAx = avgAx;
          holdBaseAz = avgAz;
          holdStartMs = now;
          holdSteadySinceMs = now;
          if (holdAnnounced) Serial.println("STATUS:HOLD_CANCEL");
          holdAnnounced = false;
        } else if (now - holdStartMs >= HOLD_REQUIRED_MS) {
          holdingAngle = false;
          holdAnnounced = false;
          state = STATE_HOLD;
          Serial.println("*** STATE: STATE_HOLD ***");
          return;
        } else {
          if (peakGyroDps > HOLD_STEADY_DPS) holdSteadySinceMs = now;
          if (!holdAnnounced && now - holdSteadySinceMs >= HOLD_ANNOUNCE_MS) announceHoldStart(now);
        }
      }
    }

    if (state == STATE_SCENARIO_SELECT) {
      if (!nearRest) {
        state = STATE_SENSING;
        Serial.println("*** STATE: STATE_SENSING ***");
        Serial.println("t_ms,ax,az,gx,gy,gz");
        sensingStartMs = now;
        startTimeMs = now;
        sensingPeakGyro = peakGyroDps;
      }
      return;
    }

    if (state == STATE_SENSING) {
      bool withinTwitchWindow = (now - sensingStartMs < TWITCH_MAX_DURATION_MS);
      if (peakGyroDps > sensingPeakGyro) sensingPeakGyro = peakGyroDps;

      // Back at rest inside the window is a TWITCH; after it, a non-holding table is a FLIP
      if (nearRest) {
        if (withinTwitchWindow) {
          state = STATE_TWITCH;
          lastTwitchMs = now;
          Serial.println("*** STATE: STATE_TWITCH ***");
        } else {
          returnToIdle();
        }
        return;
      }

      if (setDown) {
        adoptRest();
        returnToIdle();
        return;
      }

      bool flipping = (accelDelta >= FLIP_ACCEL_MIN_G) || (sensingPeakGyro > FLIP_SPEED_DPS);
      if (!withinTwitchWindow && !holdingAngle && flipping) {
        state = STATE_FLIPPING;
        Serial.println("*** STATE: STATE_FLIPPING ***");
        startTimeMs = sensingStartMs;
        Serial.println("STARTED ROUND");
      }
      return;
    }

    if (state == STATE_TWITCH) {
      // Wait for the table to settle back to rest before accepting new input
      if ((nearRest || setDown) && (now - lastTwitchMs >= REARM_DELAY_MS)) {
        if (setDown) adoptRest();
        returnToIdle();
      }
      return;
    }

    if (state == STATE_FLIPPING) {
      if (setDown) {
        // Wherever it landed becomes the new rest, so twitch and hold are measured from where it really sits.
        adoptRest();
        Serial.println("*** STATE: STATE_COOLDOWN ***");
        state = STATE_COOLDOWN;
        endedRoundMs = now;
        Serial.println("ENDED ROUND");
      }
    } else if (state == STATE_COOLDOWN) {
      if (now - endedRoundMs >= REARM_DELAY_MS) {
        holdingAngle = false;
        holdAnnounced = false;
        state = STATE_SCENARIO_SELECT;
        announceScenarioSelect();
      }
    }
  }

}