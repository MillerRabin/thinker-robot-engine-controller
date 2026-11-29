#pragma once

#include "../../common/armPart/armPart.h"
#include "../../common/rateEstimator/rateEstimator.h"
#include "../../common/bootsel/bootsel.h"
#include "../../common/bus/bus.h"
#include "../../common/config/config.h"
#include "../../common/localBNO/localBNO.h"
#include "../../common/logQueue/logQueue.h"
#include "../../common/quaternion/quaternion.h"
#include "../../common/remoteElbow/remoteElbow.h"
#include "../../common/servo/servo.h"
#include "../../common/plannedSpeed/plannedSpeed.h"
#include "../../common/statusLed/statusLed.h"

#include "pico/stdlib.h"
#include <FreeRTOS.h>
#include <semphr.h>

class ArmShoulder : public ArmPart {
private:
  LocalBNO imu;
  PlannedSpeed basePlan;  // its own Z's waypoints, see BASE_TURN_HOLD_MS
  static void engineTask(void *instance);
  void busReceiveCallback(can2040_msg frame);
  TaskHandle_t taskHandle = NULL;
  bool calibrateYLoop();
  bool calibrateZLoop();
  bool calibrateLoop();
  void engineLoop();
  Vector3 trackTick();
  bool settled(bool withinTolerance, TickType_t &stableSince);
  bool calibrationFusionBad();
  TickType_t calibrationFusionBadSince = 0;
  int calibrationFusionAborts = 0; // in a row; an engines off clears it
  StatusLed statusLed{STATUS_LED_PIN};
  void updateStatusLed(bool calibrating, bool ready = false);
  // Edge-detected in updateStatusLed() - on the engines-on-to-off transition, proactively
  // invalidates base/pitchIntegrationValid rather than waiting for the next calibration.
  bool lastEnginesEnabled = true;
  AtomicQuaternion base;
  AtomicValue<uint8_t> useIMUMode{static_cast<uint8_t>(USE_IMU_USE), pdMS_TO_TICKS(500)};
  // PWM angle calibrateYLoop() last landed on (accelerometer-verified vertical); base is relative to this.
  float shoulderYHomeAngle = SHOULDER_Y_HOME_POSITION;
  bool pitchIntegrationValid = false;
  float accumulatedPitchX = 0.0f;
  // Last trusted angleFromGravityY() reading and when it was taken, for its own glitch filter -
  // time-aware because this function is called from both a tight ~5ms tracking loop and a slower
  // ~250ms idle-diagnostic loop, so a flat per-call jump threshold would be wrong for one of them.
  float lastGoodGravityY = NAN;
  absolute_time_t lastGoodGravityYTime = 0;
  float angleFromGravityY();
  // Shake diagnosis (2026-11-02): shoulder-z visibly shook at vertical while its command sat at
  // 135. Peak body-axis angular rate per window, from consecutive IMU samples - see monitorShake().
  Quaternion shakeLastQ;
  absolute_time_t shakeLastTime = 0;
  absolute_time_t shakeWindowStart = 0;
  Vector3 shakePeak{0.0f, 0.0f, 0.0f};
  // Shoulder-z's jitter at rest and the kick that stops it, see SHOULDER_Z_JITTER_DEG_PER_SEC: the
  // peak turn rate about the vertical this 250 ms window and how many windows in a row went past the
  // threshold (monitorShake(), the IMU's task); when Z's command last changed; the kick's phase, the
  // command it returns to, when the phase began, how many kicks in a row (a host command or
  // SHOULDER_Z_KICK_CALM_MS calm restart the count).
  // zCommandMutex: the kick's planMove() (engine task) and the host's Z commands (CAN task) one at a
  // time - and a host command cancels the kick (busReceiveCallback()).
  enum class ZKick { None, Out, Back };
  float zRatePeak = 0.0f;
  volatile int zJitterWindows = 0;
  absolute_time_t zMovedAt = 0;
  float zLastCommand = NAN;
  ZKick zKick = ZKick::None;
  float zKickTarget = NAN;
  absolute_time_t zKickPhaseAt = 0;
  int zKicksInRow = 0;
  absolute_time_t zBuzzAt = 0;  // the last window past the threshold
  SemaphoreHandle_t zCommandMutex = NULL;
  void zJitterTick();
  // Shoulder-z holds the arm's heading as the platform turns (see zHoldTick()): the platform's turn at
  // calibration (NAN: no hold); how far the hold falls short at the servo's range end - the arm's
  // heading is Z's command plus it; the turn being logged.
  float zTurnRef = NAN;
  volatile float zHoldError = 0.0f;
  bool zHoldSaturated = false;
  bool zTurning = false;
  absolute_time_t zTurnStartAt = 0;
  absolute_time_t zTurnCalmAt = 0;
  float zTurnFrom = NAN;
  float zHeadingFrom = NAN;
  float zTurnPeakRate = 0.0f;
  uint32_t zTurnFrames0 = 0;
  void zHoldTick();
  void zHoldOff();
  float armHeadingDeg();
  void monitorShake(const Quaternion &q);
  // Shoulder Y's pitch rate for the active damping, and its [DAMP] log line.
  RateEstimator pitchRate{DAMPING_RATE_TAU_SEC};
  DampingMonitor dampingMonitor{"shoulder y"};
public:
  Servo shoulderZ;
  Servo shoulderY;
  ArmShoulder(uint memsSCKPin, uint memsMISOPin, uint memsMOSIPin,
              uint memsCSPin, uint memsIntPin, uint memsRstPin, uint engineZPin,
              uint engineYPin, uint canRxPin, uint canTxPin);
  uint32_t getQuaternionMessageId() { return CAN_SHOULDER_QUATERNION; };
  uint32_t getAccelerometerMessageId() { return CAN_SHOULDER_ACCELEROMETER; };
  uint32_t getGyroscopeMessageId() { return CAN_SHOULDER_GYROSCOPE; };
  uint32_t getAccuracyMessageId() { return CAN_SHOULDER_ACCURACY; };
  uint32_t getStatusesMessageId() { return CAN_SHOULDER_STATUSES; };
  uint32_t getTunedMessageId() { return CAN_SHOULDER_TUNED; };
  uint32_t getSettleSpeedMessageId() { return CAN_SHOULDER_SETTLE_SPEED; };
  uint32_t getUpgradeConfimedMessageId() {
    return CAN_SHOULDER_FIRMWARE_UPGRADE_CONFIRMED;
  };

  Vector3 getIMUAngles();
  Vector3 getPhysicalAngles(Vector3 &imuAngles);
  int updateAccelerometer(IMUBase *position);
  int updateGyroscope(IMUBase *position);
  int updateAccuracy(IMUBase *position);
  int updateQuaternion(IMUBase *position);
  int begin();
  int updateStatuses();
  void onIMUReset();
};