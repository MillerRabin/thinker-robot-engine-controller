#include "armShoulder.h"
#include "../../common/tuning/tuning.h"
#include "../common/periodic/periodic.h"
#include "../common/quaternion/quaternion.h"
#include "../common/speedBuffer/speedBuffer.h"

bool ArmShoulder::settled(bool withinTolerance, TickType_t &stableSince) {
  if (!withinTolerance) {
    stableSince = 0;
    return false;
  }
  if (stableSince == 0) {
    stableSince = xTaskGetTickCount();
    return false;
  }
  return (xTaskGetTickCount() - stableSince) >= pdMS_TO_TICKS(CALIBRATION_STABLE_TIME_MS);
}

// Measured live (2026-11-11): the shoulder's BNO came up turning about the wrong axis (see
// LocalBNO::fusionDiverged()) and its fusion drifted 30-95deg off its accelerometer during the
// calibration. The Y passes run on the accelerometer, but they ended on a home 15deg off (72 vs the
// usual 86-89), and the final settle - on the fusion - read the shoulder flipping between -18 and
// 162deg and drove its servo across 2-23deg until the user cut the engines. So every calibration
// step checks the fusion and stops at once on a bad one: the servos hold where they are, the BNO is
// reset, and the calibration starts over.
bool ArmShoulder::calibrationFusionBad() {
  const float error = imu.getFusionErrorDeg();
  const TickType_t now = xTaskGetTickCount();
  if (error <= CALIBRATION_FUSION_MAX_DEG) {
    calibrationFusionBadSince = 0;
    return false;
  }
  if (calibrationFusionBadSince == 0) {
    calibrationFusionBadSince = now;
    return false;
  }
  if (now - calibrationFusionBadSince < pdMS_TO_TICKS(CALIBRATION_FUSION_MAX_MS)) {
    return false;
  }
  calibrationFusionBadSince = 0;
  calibrationFusionAborts++;
  LogQueue::Log("[DIAG] calibration stopped: BNO fusion %.1fdeg off its accelerometer - holding, resetting the "
                "BNO (%d of %d)\n", error, calibrationFusionAborts, CALIBRATION_MAX_FUSION_ABORTS);
  imu.requestReset();
  return true;
}

void ArmShoulder::updateStatusLed(bool calibrating, bool ready) {
  bool enginesEnabled = platform.getEnginesPowerStatus();
  if (lastEnginesEnabled && !enginesEnabled) {
    onIMUReset();
    calibrationFusionAborts = 0;
  }
  lastEnginesEnabled = enginesEnabled;
  // The one place servos go limp: everywhere else reset() keeps holding (see Servo::reset()). Not on
  // the edge above - that also fires when platform status just stops arriving (see enginesOffEdge()).
  if (platform.enginesOffEdge()) {
    zHoldOff();
    shoulderY.release();
    shoulderZ.release();
  }

  if (!enginesEnabled) {
    statusLed.setState(LedState::EnginesDisabled);
  } else if (calibrating) {
    statusLed.setState(LedState::Calibrating);
  } else if (ready) {
    statusLed.setState(LedState::Ready);
  } else {
    statusLed.setState(LedState::Off);
  }
}

bool ArmShoulder::calibrateYLoop() {
  LogQueue::Log("[DIAG] calibrateYLoop: enter\n");
  TickType_t lastWakeTime = xTaskGetTickCount();
  Periodic printer(pdMS_TO_TICKS(500));

  setYCalibrating(true);

  // Require stable readings before seeding - a transient first sample caused a jerk at calibration start.
  constexpr int seedStableSamples = 5;
  constexpr float seedStableTolerance = 5.0f; // deg
  float lastSeedSample = NAN;
  int seedStableCount = 0;
  while (seedStableCount < seedStableSamples) {
    updateStatusLed(true);
    // Confirmed live (2026-08-25): a power cut mid-seed used to go undetected here (only the settle
    // loop below checked engines status) - the arm can sag under gravity while this loop keeps
    // measuring, and an inconsistent/stale seed captured across that window fed a real incident.
    if (!platform.getEnginesPowerStatus()) {
      LogQueue::Log("[DIAG] calibrateYLoop: aborted, engines powered off during seeding\n");
      setYCalibrating(false);
      return false;
    }
    float sample = angleFromGravityY();
    if (!isnan(sample) && !isnan(lastSeedSample) &&
        fabsf(sample - lastSeedSample) <= seedStableTolerance) {
      seedStableCount++;
    } else {
      seedStableCount = isnan(sample) ? 0 : 1;
    }
    lastSeedSample = sample;
    vTaskDelayUntil(&lastWakeTime, taskInterval);
  }

  // Reuse lastSeedSample (guaranteed non-NaN and stable - that's why the loop above just exited)
  // instead of a fresh angleFromGravityY() call here. Confirmed live (2026-08-31): a fresh call can
  // race into the glitch filter's own rejection (e.g. right after a real, fast recovery move that
  // legitimately jumped far from the last accepted reading) and return NaN - std::clamp() on NaN is
  // unspecified/implementation-defined, so it silently passed the NaN through to setDegreeDirect()
  // instead of being caught, leaving physicalAngle desynced from the real position.
  // A servo still holding (recalibration after a lost IMU or platform, engines never went off) is seeded where
  // it already is - re-seeding from gravity jumped by the ~6deg backlash near vertical.
  bool holding = shoulderY.isHolding();
  float imuY = holding ? shoulderY.getPhysicalAngle() : std::clamp(lastSeedSample, 0.0f, 180.0f);
  LogQueue::Log("[DIAG] calibrateYLoop: seed physicalY=%.2f (raw gravityY=%.2f, holding=%d)\n", imuY, lastSeedSample, holding);
  if (!holding && fabsf(imuY - lastSeedSample) > 1.0f) {
    LogQueue::Log("[DIAG] calibrateYLoop: arm is outside the servo's 0-180 range, seed clamped - expect a %.1fdeg jump\n",
                  fabsf(imuY - lastSeedSample));
  }
  shoulderY.setDegreeDirect(imuY);

  // Same power check during the post-seed settle delay - a cut here left the seed just as stale.
  for (int i = 0; i < 20; i++) {
    if (!platform.getEnginesPowerStatus()) {
      LogQueue::Log("[DIAG] calibrateYLoop: aborted, engines powered off during post-seed delay\n");
      setYCalibrating(false);
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
  LogQueue::Log("[DIAG] calibrateYLoop: post-seed delay done, starting settle loop\n");

  // Recovery time scaled to the actual seed error, not a fixed constant. Confirmed live
  // (2026-08-25): recovering from a large gravity-sagged start with the fixed 4s recovery time
  // makes the speed formula (error/timeLeft) demand near-maxAngularSpeed almost immediately, which
  // looked and felt like an uncontrolled snap. Capped at 18deg/s here (vs the normal 60deg/s
  // ceiling) - deliberately conservative for a start position that hasn't been verified stable yet.
  // setTimeMS() silently ignores values over 10000ms, so this stays clamped under that.
  constexpr float SHOULDER_Y_MAX_RECOVERY_SPEED = 18.0f; // deg/s
  float seedError = fabsf(SHOULDER_Y_HOME_POSITION - lastSeedSample); // gravity-space, like the target
  uint16_t recoveryTimeMs = (uint16_t)std::clamp(
      (seedError / SHOULDER_Y_MAX_RECOVERY_SPEED) * 1000.0f,
      (float)SHOULDER_Y_RECOVERY_TIME_MS, 10000.0f);
  LogQueue::Log("[DIAG] calibrateYLoop: seedError=%.2f recoveryTimeMs=%u\n", seedError, recoveryTimeMs);
  shoulderY.forgetGravityLoad();
  shoulderY.setTargetAngle(SHOULDER_Y_HOME_POSITION, recoveryTimeMs, SHOULDER_DEAD_ZONE);
  TickType_t stableSince = 0;
  uint32_t iterations = 0;
  while (true) {
    updateStatusLed(true);
    // Without this, tick() keeps advancing physicalAngle (PWM bookkeeping) toward closing the
    // error even with no servo power - it then snaps to that stale value once power returns.
    if (!platform.getEnginesPowerStatus()) {
      LogQueue::Log("[DIAG] calibrateYLoop: aborted, engines powered off\n");
      setYCalibrating(false);
      return false;
    }
    if (calibrationFusionBad()) {
      setYCalibrating(false);
      return false;
    }
    float gravityY = angleFromGravityY();
    iterations++;
    printer.interval([&]() {
      LogQueue::Log("[DIAG] calibrateYLoop: iter=%lu gravityY=%.3f physicalY=%.3f\n", (unsigned long)iterations, gravityY, shoulderY.getPhysicalAngle());
    });
    shoulderY.setIMUAngle(gravityY);
    shoulderY.tick();
    updateStatuses();
    if (settled(fabsf(SHOULDER_Y_HOME_POSITION - gravityY) <= CALIBRATION_SETTLE_TOLERANCE, stableSince)) {
      break;
    }
    vTaskDelayUntil(&lastWakeTime, taskInterval);
  }
  shoulderYHomeAngle = shoulderY.getPhysicalAngle();
  // Calibrated vertical is where gravity stops loading the joint - see Servo::zoneOf().
  shoulderY.setGravityNeutral(shoulderYHomeAngle);
  setYCalibrating(false);
  LogQueue::Log("[DIAG] calibrateYLoop: exit after %lu iterations, shoulderYHomeAngle=%.2f\n", (unsigned long)iterations, shoulderYHomeAngle);
  return true;
}

bool ArmShoulder::calibrateZLoop() {
  LogQueue::Log("[DIAG] calibrateZLoop: enter\n");
  TickType_t lastWakeTime = xTaskGetTickCount();
  Periodic printer(pdMS_TO_TICKS(500));

  setZCalibrating(true);
  float startZ = shoulderZ.getPhysicalAngle();
  if (isnan(startZ)) {
    startZ = SHOULDER_Z_HOME_POSITION;
  }
  LogQueue::Log("[DIAG] calibrateZLoop: startZ=%.2f\n", startZ);
  shoulderZ.setDegreeDirect(startZ);
  shoulderZ.setTargetAngle(SHOULDER_Z_HOME_POSITION, 1000, SHOULDER_DEAD_ZONE);
  uint32_t iterations = 0;
  while (!shoulderZ.isPositioned()) {
    updateStatusLed(true);
    if (!platform.getEnginesPowerStatus()) {
      LogQueue::Log("[DIAG] calibrateZLoop: aborted, engines powered off\n");
      setZCalibrating(false);
      return false;
    }
    iterations++;
    printer.interval([&]() {
      LogQueue::Log("[DIAG] calibrateZLoop: iter=%lu physicalZ=%.3f imuZ=%.3f\n", (unsigned long)iterations, shoulderZ.getPhysicalAngle(), shoulderZ.getIMUAngle());
    });
    shoulderZ.setIMUAngle(shoulderZ.getPhysicalAngle());
    shoulderZ.tick();
    updateStatuses();
    vTaskDelayUntil(&lastWakeTime, taskInterval);
  }
  vTaskDelay(pdMS_TO_TICKS(2000));
  setZCalibrating(false);
  LogQueue::Log("[DIAG] calibrateZLoop: exit after %lu iterations\n", (unsigned long)iterations);
  return true;
}

// Active damping of shoulder Y (2026-11-06). Pushed at the wrist and let go, the whole arm swung in
// pitch at 1.0 Hz and lost only ~20% a swing (wrist +-14 -> +-4deg over 6 s): the servo's compliance
// and backlash under the arm's weight, far faster than the IMU hold (1.5/s) acts. The pulse leads
// the command by -gain * (the link's rate - the command's own speed), so the servo yields against
// the swing like a damper and does nothing at rest or while the link follows the command. For a mass
// on the servo's stiffness zeta ~ gain * omega / 2. Live (same pushes): 0.05 s cut the swing from 6.5
// to ~2.5 s (first rebound at the wrist +6.8 vs +14.9deg, 30-35% lost per half swing vs 13%), offset
// 2.5deg at 47deg/s, 0.15-0.4deg at rest. 0.1 s: one rebound (+2.9..4.6), done in ~1 s - but at rest
// the loop sustained a ~6 Hz tremor (offset +-0.7deg, link +-0.3, command still): there the rate
// filter, IMU and servo lag turn the damping around. Hence the slower filter and the deadband: a
// small tremor can't close the loop, a swing (10-40deg/s) still does. After a calibration or a push
// the arm can still sway +-0.25-0.5deg at ~1.7 Hz for 10-30 s with every command still - the servos
// hunting in their backlash at 2-6deg/s. With the elbow and wrist damped too (0.05 s) the whole arm
// answers a push (the user: "now the whole arm responds, not only the shoulder"), but a 1.5deg/s
// deadband didn't stop that sway (offsets 0.05-0.2deg) and made the tremor look stronger, so all
// three keep 3deg/s. Bounded, so a bad rate can only nudge the joint.
// Off since 2026-11-17: in the ~3.5 Hz shake braking a move down the shoulder swung with the elbow and
// the wrist, its damping late like theirs (see DAMPING_RATE_TAU_SEC); undamped it stayed at 0.1-0.2deg
// rms through every move. (A push at rest is the elbow's and the wrist's to answer now.)
constexpr float SHOULDER_DAMPING_GAIN_SEC = 0.0f;
// Shoulder-z's servo buzzes at rest now and then (2026-11-23): its command still, the shoulder's IMU sees
// peaks of 12-28deg/s about the vertical every 250 ms (~1 when calm) - a fast, small hunt (the
// quaternion broadcast shows nothing past +-0.03deg) of the servo's own loop in its gear backlash
// under the arm's yaw inertia. It is the servo's own: with its pulses taken away it held its position
// and went on buzzing (it keeps the last one), and the user's hand turning the base and letting go
// started it. What stopped it: a move - the shoulder's Y hold correcting once, and a 1deg turn of the
// base and back (12:53, the buzz gone in ~1.5 s and not back). So after SHOULDER_Z_IDLE_STILL_MS with
// Z's command still and nothing moving, SHOULDER_Z_JITTER_WINDOWS windows in a row between
// SHOULDER_Z_JITTER_DEG_PER_SEC and SHOULDER_Z_JITTER_MAX_DEG_PER_SEC kick it: Z planned
// SHOULDER_Z_KICK_DEG out and back to its command (zJitterTick()), the side alternating if one didn't
// do (at most SHOULDER_Z_KICK_MAX in a row). Any host command for Z cancels a kick.
// The band and the 2 s: the buzz holds at 12-20deg/s for seconds (rarely past 26); the elbow's and the
// wrist's calibration moves shook the shoulder at 4-8deg/s with short jolts (one 55) and the first
// version (past 5deg/s, 4 windows) kicked there; a hand turning the base gave 20-113 and got three
// kicks (19:50). Today's logs: every buzz caught, no calibration or hand kicked.
constexpr float SHOULDER_Z_JITTER_DEG_PER_SEC = 8.0f;
constexpr float SHOULDER_Z_JITTER_MAX_DEG_PER_SEC = 35.0f;  // faster: a hand or a jolt, not the buzz
constexpr int SHOULDER_Z_JITTER_WINDOWS = 8;
constexpr uint32_t SHOULDER_Z_IDLE_STILL_MS = 2000;
constexpr float SHOULDER_Z_KICK_DEG = 1.0f;
constexpr uint16_t SHOULDER_Z_KICK_OUT_MS = 400;
constexpr uint16_t SHOULDER_Z_KICK_BACK_MS = 800;
constexpr uint32_t SHOULDER_Z_KICK_PAUSE_MS = 150;  // after each plan's end, before the next step
constexpr int SHOULDER_Z_KICK_MAX = 3;
constexpr uint32_t SHOULDER_Z_KICK_CALM_MS = 10000;  // calm this long after a kick: it did its job
constexpr float SHOULDER_DAMPING_MAX_DEG = 5.0f;
// Dither while moving (see Servo::setDither()), like the elbow's and the wrist's. Measured 2026-11-21:
// open loop the shoulder stood still while its command went 2.2-3.8deg into a reversal, then broke
// away with a ~1.5deg jump in 0.2 s that the elbow, holding the forearm's absolute tilt, took as 2.9.
// Park <-> down x3 each way, +-0.3deg at 25 Hz: the elbow's run ahead 4.3 -> 3.0deg on average (its
// own share 3.1 -> 1.9), the shoulder's lag 0.97 -> 0.61 and its jump 1.55 -> 1.29deg, no more shake
// (peaks within the moves' own 30deg/s) and none felt holding the arm. Only while the joint moves: the
// wrist's dither once kept on at rest made shoulder Z hunt (2026-11-07).
constexpr float SHOULDER_DITHER_DEG = 0.3f;
constexpr uint16_t SHOULDER_DITHER_HALF_PERIOD_MS = 20;
// The sag feed-forward, see STREAM_SAG_TAU_SEC. Measured live (2026-11-26, park <-> down, 6 s host
// moves): without it the shoulder's correction ended at -8.1..-8.6 going down (load 0.02 -> 1.0) and
// +8.3..+9.5 coming back - 8.6deg per unit of load, the same both ways - and while it built up the
// shoulder lagged its plan 3.2deg, which the elbow, holding the forearm's absolute tilt, took for its
// own. Interleaved x2 at 0, 9 and 6 on vertical -> park -> down -> park -> vertical: at 9 the
// correction was left with 0.4-1.1deg, the lag going down 3.2 -> 1.5, but the shoulder ended
// vertical -> park 1.8deg short and settled; at 6 the lag 2.0, the elbow's and the wrist's settles over
// a cycle 19.8deg against 23.9 without (9: 20.1), no shoulder settle. Under it, the correction keeps
// headroom for what the load doesn't explain - and a swing from one side to the other (load +1 -> -1,
// ~17deg of sag) no longer runs the correction into STREAM_CORRECTION_MAX_DEG.
constexpr float SHOULDER_SAG_PER_LOAD_DEG = 6.0f;

// Shoulder-z holds the arm's heading as the platform turns under it: Z runs in a frame turned back by
// the platform's turn since calibration (Servo::setFrameOffset()), so its command - and the host's
// shoulder-z, and the wrist's - is the arm's heading in the world, the servo turning the other way by
// the turn. Off the platform's gyro (ArmPlatform), not the shoulder's IMU: that one is turned by Z
// itself, and its game rotation vector takes a slow turn into its bias (see trackTick()). Measured live
// (2026-11-29, the platform turned by hand 55 and 90deg at 13-75 deg/s, Z holding still): the gyro's
// turn 54.8 and 89.9 against the shoulder IMU's 54.7 and 90.1, and back within 0.4.
// A turn faster than this is logged (the gyro reads exactly 0 at rest), till it has been under it this
// long.
constexpr float Z_HOLD_TURN_DEG_PER_SEC = 1.0f;
constexpr uint32_t Z_HOLD_TURN_CALM_MS = 2000;

// The arm's heading since calibration off the shoulder's IMU, deg: its turn about the world's vertical
// (the log's check on the hold - not used for it).
float ArmShoulder::armHeadingDeg() {
  const Quaternion b = base.load();
  const Quaternion q = imu.quaternion.load();
  if (!b.isValid() || !q.isValid()) {
    return NAN;
  }
  const Quaternion d = q * b;  // q = d * q(calibration): the turn in the world's frame
  return 2.0f * atan2f(d.k, d.real) * RAD_TO_DEG;
}

void ArmShoulder::zHoldOff() {
  zTurnRef = NAN;
  zHoldError = 0.0f;
  zHoldSaturated = false;
  zTurning = false;
  shoulderZ.foldFrameOffset();
}

void ArmShoulder::zHoldTick() {
  if (isnan(zTurnRef)) {
    return;
  }
  const float turn = platform.getTurnDeg() - zTurnRef;
  const float offset = shoulderZ.setFrameOffset(-turn);
  zHoldError = offset + turn;
  const bool saturated = fabsf(zHoldError) > 0.5f;
  if (saturated != zHoldSaturated) {
    zHoldSaturated = saturated;
    if (saturated) {
      LogQueue::Log("[ZHOLD] shoulder-z at its range end (command %.1f, servo %.1f): the arm turns with the "
                    "platform from here\n", shoulderZ.getPhysicalAngle(), shoulderZ.getPhysicalAngle() + offset);
    } else {
      LogQueue::Log("[ZHOLD] shoulder-z back within its range (command %.1f, servo %.1f)\n",
                    shoulderZ.getPhysicalAngle(), shoulderZ.getPhysicalAngle() + offset);
    }
  }
  // Each turn of the platform logged, from its start to Z_HOLD_TURN_CALM_MS after it stops: how far the
  // arm's heading moved meanwhile.
  const absolute_time_t now = get_absolute_time();
  const float rate = platform.getTurnRate();
  const auto wrap = [](float deg) { return deg - 360.0f * roundf(deg / 360.0f); };
  if (fabsf(rate) >= Z_HOLD_TURN_DEG_PER_SEC) {
    if (!zTurning) {
      zTurning = true;
      zTurnStartAt = now;
      zTurnFrom = turn;
      zHeadingFrom = armHeadingDeg();
      zTurnPeakRate = 0.0f;
      zTurnFrames0 = platform.getGyroFrames();
    }
    zTurnCalmAt = now;
    zTurnPeakRate = std::max(zTurnPeakRate, fabsf(rate));
  } else if (zTurning && absolute_time_diff_us(zTurnCalmAt, now) >= (int64_t)Z_HOLD_TURN_CALM_MS * 1000) {
    zTurning = false;
    const float secs = std::max(absolute_time_diff_us(zTurnStartAt, now) / 1000000.0f, 0.001f);
    LogQueue::Log("[ZHOLD] the platform turned %.1fdeg (peak %.0f deg/s, %.0f gyro frames/s): the arm's heading "
                  "moved %.2fdeg, Z's servo offset %.1f%s\n", turn - zTurnFrom, zTurnPeakRate,
                  (platform.getGyroFrames() - zTurnFrames0) / secs, wrap(armHeadingDeg() - zHeadingFrom), offset,
                  saturated ? " (at its range end)" : "");
  }
  if (zTurning) {
    static Periodic turningPrinter(pdMS_TO_TICKS(500));
    turningPrinter.interval([&]() {
      LogQueue::Log("[ZHOLD] turning: the platform %.1fdeg at %.1f deg/s, the arm's heading %.2fdeg off, Z's "
                    "servo offset %.1f\n", turn - zTurnFrom, rate, wrap(armHeadingDeg() - zHeadingFrom), offset);
    });
  }
}

Vector3 ArmShoulder::trackTick() {
  Vector3 imuAngles = getIMUAngles();
  Vector3 physicalAngles = getPhysicalAngles(imuAngles);
  const float rate = pitchRate.update(imuAngles.y * RAD_TO_DEG, imu.quaternion.age());
  if (useIMUMode.load() == USE_IMU_NOT_USE) {
    // The fallback stays inert: no damping either.
    shoulderY.setIMUAngle(shoulderY.getPhysicalAngle());
  } else {
    shoulderY.setIMUAngle(physicalAngles.y);
    shoulderY.setLinkRate(rate);
    shoulderY.setFusionError(imu.getFusionDriftDeg());
    shoulderY.setBaseTurnRate(basePlan.speed());
    shoulderY.allowDither();  // see SHOULDER_DITHER_DEG
    if (!isnan(rate) && fabsf(rate) > DAMPING_TRACE_RATE_DEG_PER_SEC && shoulderY.isTraceIdle()) {
      shoulderY.requestTrace();
    }
  }
  shoulderY.setTraceAux(shoulderY.getDampingOffset());
  dampingMonitor.update(rate, shoulderY.getDampingOffset());
  // Z always runs on the servo's own position, never on yawZ: rotation about the vertical axis
  // doesn't change gravity, and the game rotation vector absorbs a slow one into its gyro-bias
  // estimate - confirmed live (2026-10-31): the arm turned ~20deg about Z while yawZ stayed at
  // 133+/-2.5, so closing the loop on it wound the command 135->177. Calibration's Z pass already
  // ran this way.
  zHoldTick();
  shoulderZ.setIMUAngle(shoulderZ.getPhysicalAngle());
  shoulderY.tick();
  shoulderZ.tick();
  setStreamWaiting(shoulderY.isStreamWaiting());
  setSettling(shoulderY.isStreamSettling());
  setBlocked(shoulderY.isBlocked());
  publishSettleSpeed(shoulderY.getStreamSettleSpeed());
  updateStatuses();
  return physicalAngles;
}

bool ArmShoulder::calibrateLoop() {
  LogQueue::Log("[DIAG] calibrateLoop: enter\n");
  zHoldOff();  // calibrated in the servo's own frame, the heading's zero from there
  setArmCalibrated(false);
  updateStatuses();
  bool ok = calibrateYLoop(); // rough pass: lift off gravity's resting position, safe for Z to move next
  if (ok) ok = calibrateZLoop();
  if (ok) ok = calibrateYLoop(); // Z is home now, so gravityY is no longer skewed by it - refine Y

  if (ok) {
    base.store(imu.quaternion.load().invert());
    pitchIntegrationValid = false; // re-anchor pitchX to 0 at the new base
    // Retarget to shoulderYHomeAngle (PWM-space) - feedback is PWM-space from here on, target must match.
    shoulderY.setTargetAngle(shoulderYHomeAngle, SHOULDER_Y_RECOVERY_TIME_MS, SHOULDER_DEAD_ZONE);
    LogQueue::Log("[DIAG] calibrateLoop: base refreshed, starting final settle wait\n");

    TickType_t lastWakeTime = xTaskGetTickCount();
    TickType_t stableSince = 0;
    Periodic printer(pdMS_TO_TICKS(500));
    uint32_t iterations = 0;
    while (true) {
      updateStatusLed(true);
      if (!platform.getEnginesPowerStatus()) {
        LogQueue::Log("[DIAG] calibrateLoop: aborted, engines powered off during settle wait\n");
        ok = false;
        break;
      }
      if (calibrationFusionBad()) {
        ok = false;
        break;
      }
      Vector3 physicalAngles = trackTick();
      iterations++;
      // Z by the servo's own position, matching trackTick() - physicalAngles.z is yaw, unobservable.
      bool withinTolerance =
          fabsf(shoulderYHomeAngle - physicalAngles.y) <= CALIBRATION_SETTLE_TOLERANCE &&
          fabsf(SHOULDER_Z_HOME_POSITION - shoulderZ.getPhysicalAngle()) <= CALIBRATION_SETTLE_TOLERANCE;
      printer.interval([&]() {
        LogQueue::Log("[DIAG] calibrateLoop: settle iter=%lu physicalY=%.2f physicalZ=%.2f withinTolerance=%d\n",
               (unsigned long)iterations, physicalAngles.y, physicalAngles.z, withinTolerance);
      });
      if (settled(withinTolerance, stableSince)) {
        break;
      }
      vTaskDelayUntil(&lastWakeTime, taskInterval);
    }
    LogQueue::Log("[DIAG] calibrateLoop: exit after %lu settle iterations\n", (unsigned long)iterations);
  }

  if (ok) {
    calibrationFusionAborts = 0;
    // The heading the arm holds from here: as calibrated (shoulder-z home, the platform as it is now).
    zTurnRef = platform.getTurnDeg();
    zHoldError = 0.0f;
    zHoldSaturated = false;
    zTurning = false;
  }
  setArmCalibrated(ok);
  updateStatuses();
  return ok;
}

void ArmShoulder::onIMUReset() {
  LogQueue::Log("onIMUReset: invalidating base\n");
  base.store(Quaternion());
  pitchIntegrationValid = false;
}

int ArmShoulder::updateStatuses() {
  setUseIMUStatus(useIMUMode.load());
  // Z's as the arm's heading (see zHoldTick()) - the host's and the wrist's shoulder-z.
  setHomeAngles(shoulderYHomeAngle, shoulderZ.getPhysicalAngle() + zHoldError);
  return ArmPart::updateStatuses();
}

void ArmShoulder::engineLoop() {
  LogQueue::Log("[DIAG] engineLoop: enter\n");
  xSemaphoreTake(zCommandMutex, portMAX_DELAY);
  zKick = ZKick::None;  // a kick cut short by the last exit isn't resumed
  zKicksInRow = 0;
  zLastCommand = NAN;
  xSemaphoreGive(zCommandMutex);
  shoulderY.setTargetAngle(shoulderYHomeAngle, SHOULDER_Y_RECOVERY_TIME_MS, SHOULDER_DEAD_ZONE);
  TickType_t lastWakeTime = xTaskGetTickCount();
  Periodic printer(pdMS_TO_TICKS(500));
  while (true) {
    updateStatusLed(false, true);
    auto sp = imu.isPositionOK();
    auto pp = platform.isPositionOK();
    auto bp = base.load().isValid();
    if (!sp || !pp || !bp) {
      LogQueue::Log("[DIAG] engineLoop: exit (sp=%d pp=%d bp=%d) physicalY=%.2f physicalZ=%.2f\n", sp, pp, bp, shoulderY.getPhysicalAngle(), shoulderZ.getPhysicalAngle());
      shoulderY.reset();
      shoulderZ.stop();
      break;
    }

    Vector3 physicalAngles = trackTick();
    zJitterTick();  // only once calibrated - never against calibration's own Z moves
    printer.interval([&]() {
      LogQueue::Log("Y: %.2f, Z: %.2f\n", physicalAngles.y, physicalAngles.z);
    });
    vTaskDelayUntil(&lastWakeTime, taskInterval);
  }
}

void ArmShoulder::engineTask(void *instance) {
  auto *shoulder = static_cast<ArmShoulder *>(instance);
  TickType_t lastWakeTime = xTaskGetTickCount();
  bool wasOK = false;

  // Window to attach a serial log reader before calibration's first seed happens.
  vTaskDelay(pdMS_TO_TICKS(3000));

  while (true) {
    // TEMP DIAG (2026-08-24): unambiguous boot identity, repeated (not one-shot) so it doesn't race
    // a log reader attaching - needed after a flashing mixup risk (bootloader mode doesn't expose
    // per-board serial, so multiple boards in BOOTSEL at once could get crossed).
    static Periodic identityPrinter(pdMS_TO_TICKS(2000));
    identityPrinter.interval([&]() {
      LogQueue::Log("=== ArmShoulder alive ===\n");
    });

    auto sp = shoulder->imu.isPositionOK();
    auto pp = shoulder->platform.isPositionOK();

    if (!sp || !pp) {
      if (wasOK) {
        LogQueue::Log("engineTask: position NOT OK (sp=%d pp=%d), stopped\n", sp, pp);
        wasOK = false;
      }
      // TEMP DIAG (2026-08-26): passively observe angleFromGravityY() while idle/engines-off, to
      // check the seed-vs-real-position mismatch hypothesis without needing an engine-enable cycle
      // to trigger a seed measurement. Matches ArmElbow's identical diagnostic call in this branch.
      shoulder->angleFromGravityY();
      shoulder->updateStatusLed(false);
      shoulder->setEngineTaskStatus(false);
      shoulder->updateStatuses();
      vTaskDelay(pdMS_TO_TICKS(250));
      continue;
    }

    auto position = shoulder->imu.quaternion.load();
    auto platformPosition = shoulder->platform.imu.quaternion.load();

    if (!position.isValid() || !platformPosition.isValid()) {
      if (wasOK) {
        LogQueue::Log("engineTask: quaternion invalid (imu=%d platform=%d), stopped\n", position.isValid(), platformPosition.isValid());
        wasOK = false;
      }
      shoulder->updateStatusLed(false);
      shoulder->setEngineTaskStatus(false);
      shoulder->updateStatuses();
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }

    if (shoulder->calibrationFusionAborts >= CALIBRATION_MAX_FUSION_ABORTS) {
      // A BNO that resets don't cure: hold where it is until the engines go off and on again.
      static Periodic giveUpPrinter(pdMS_TO_TICKS(10000));
      giveUpPrinter.interval([&]() {
        LogQueue::Log("[DIAG] engineTask: calibration stopped %d times by the BNO - holding, turn the engines "
                      "off and on to retry\n", shoulder->calibrationFusionAborts);
      });
      shoulder->updateStatusLed(false);
      shoulder->setEngineTaskStatus(false);
      shoulder->updateStatuses();
      vTaskDelay(pdMS_TO_TICKS(250));
      continue;
    }
    LogQueue::Log("[DIAG] engineTask: position OK -> entering calibrateLoop (physicalY=%.2f physicalZ=%.2f)\n", shoulder->shoulderY.getPhysicalAngle(), shoulder->shoulderZ.getPhysicalAngle());
    wasOK = true;
    shoulder->setEngineTaskStatus(true);
    // Only proceed on a successful calibration - engineLoop() would otherwise retarget to stale values.
    if (shoulder->calibrateLoop()) {
      shoulder->engineLoop();
      LogQueue::Log("[DIAG] engineTask: engineLoop returned, back to top\n");
    } else {
      // Not straight back into a calibration that fails at its first check - see ArmElbow::engineTask().
      vTaskDelay(pdMS_TO_TICKS(250));
    }
    shoulder->setEngineTaskStatus(false);
    shoulder->updateStatuses();
  }
}

ArmShoulder::ArmShoulder(uint memsSCKPin, uint memsMISOPin, uint memsMOSIPin,
                         uint memsCSPin, uint memsIntPin, uint memsRstPin,
                         uint engineZPin, uint engineYPin, uint canRxPin,
                         uint canTxPin)
    : ArmPart(canRxPin, canTxPin),
      shoulderZ(engineZPin, Range(0, 270), SHOULDER_Z_HOME_POSITION, 330),
      shoulderY(engineYPin, Range(0, 180), SHOULDER_Y_HOME_POSITION, 330,
                0.00055),
      imu(this, memsSCKPin, memsMISOPin, memsMOSIPin, memsCSPin, memsRstPin,
          memsIntPin) {
    zCommandMutex = xSemaphoreCreateMutex();
    Quaternion q_corr = {0.7071068f, 0.0f, 0.0f, 0.7071068f};
    imu.setRotate(q_corr);
    // No setMaxLead() here any more (was 8deg): PWM-space and gravity-space only coincide while the
    // platform is level. Tilting it shifts the IMU angle by the tilt with the command unchanged, and the
    // correction then moves the command away from the IMU - the clamp held it still from the first 8deg
    // of tilt on, the elbow alone kept the arm upright, and 5 s later the stall check froze the shoulder
    // into a recalibration (2026-11-03, 30deg tilt). It was anti-windup for the lagging-data era.
    // ~7deg of backlash at vertical (2026-11-02): with the default 3deg budget the command stopped
    // 1.1deg short of crossing it, and calibrateYLoop never settled (looped >50 s until engines off).
    shoulderY.setFineCorrectionBudget(8.0f);
    // Follow a tilting platform (2026-11-05): with the defaults (0.5/s, 18deg/s) the shoulder trailed
    // vertical by a median 14deg, p90 31deg, while the user tilted the platform at 10-30deg/s - the lag
    // of a ramp is speed/gain. The wrist's proven 1.5/s, 40deg/s (see ArmWrist's constructor).
    shoulderY.setHoldResponse(1.5f, 40.0f);
    // Learn the resting offset only once the joint has stopped - see Servo::setPlanSettle().
    shoulderY.setPlanSettle(3000);
    shoulderY.setDamping(SHOULDER_DAMPING_GAIN_SEC, SHOULDER_DAMPING_MAX_DEG, DAMPING_DEADBAND_DEG_PER_SEC);
    shoulderY.setDither(SHOULDER_DITHER_DEG, SHOULDER_DITHER_HALF_PERIOD_MS);
    shoulderY.setHoldHysteresis(HOLD_WAKE_DEG, HOLD_WAKE_MS, HOLD_WAKE_NOW_DEG);
    shoulderY.setBreakawayLead(SHOULDER_LEAD_LIFT_DEG, SHOULDER_LEAD_LOWER_DEG);
    // Its friction, static then kinetic (see STREAM_LEAD_KINETIC): the full lead at any load to break
    // away, 0.45 of it (~2deg) kept moving from 0.3 s after, the rest out as the link closes the last
    // 1.5deg once the setpoint has arrived; the velocity lead down to 0.08 s with the kinetic part
    // carrying what it had (0.12 ran it 1.9deg ahead at 50deg/s). Measured live (2026-11-27, host
    // moves vertical -> park -> down (6 s) -> park (6 s) -> vertical, leads 4.5, twice each, against
    // the old lead and 0.12): vertical -> park ended 0.2-0.4deg short against 1.1-1.6, the others within
    // 0.6; its correction did 0.1-0.5deg in the 6 s moves against 2.4-3.0; the elbow's settles over a
    // cycle 2.9deg against 5.0, the wrist's about the same (7.9 against 8.0: down -> park worse, 4.0-5.2
    // against 2.5-2.7, park -> vertical better, 0.9-1.4 against 3.7-3.8). The learning is off: it was
    // never tried with this model, and the leads it found (~4.5) are these.
    shoulderY.setLeadLearn(false);
    shoulderY.setLeadMinLoad(1.0f);
    shoulderY.setLeadBreakFade(0.3f);
    shoulderY.setLeadKinetic(0.45f);
    shoulderY.setLeadArrive(1.5f);
    shoulderY.setVelocityLead(0.08f);
    // Blocked (see BLOCK_DETECT_MS): above its unblocked error peaks of 2026-11-27 (p98 4.5, max 6.9).
    shoulderY.setBlockDetect(6.0f, 12.0f, 4.0f);
    shoulderY.setSagPerLoad(SHOULDER_SAG_PER_LOAD_DEG);
    // Sway diagnosis: does the command swing with the IMU, and which one lags (2026-11-02).
    shoulderY.enableTrace();
}

// Logged every 250 ms whatever the state, calibration included - the shake happened there. Fast
// rotation is what the gyro-fused quaternion does see, unlike a slow yaw drift.
void ArmShoulder::monitorShake(const Quaternion &q) {
  const absolute_time_t now = get_absolute_time();
  if (shakeLastQ.isValid()) {
    const float dt = absolute_time_diff_us(shakeLastTime, now) / 1000000.0f;
    if (dt > 0.0005f && dt < 0.05f) {
      // Body-frame rotation between samples; for a small one, rate = 2 * vector part / dt.
      const Quaternion dq = shakeLastQ.invert() * q;
      const float scale = 2.0f * RAD_TO_DEG / dt * (dq.real < 0.0f ? -1.0f : 1.0f);
      shakePeak.x = fmaxf(shakePeak.x, fabsf(dq.i * scale));
      shakePeak.y = fmaxf(shakePeak.y, fabsf(dq.j * scale));
      shakePeak.z = fmaxf(shakePeak.z, fabsf(dq.k * scale));
      // The turn rate about the vertical: the body rate taken to the game rotation vector's frame,
      // whose z is up (the shoulder's own axes turn with its pitch - pitched 80, its x is near vertical).
      const Vector3 world = q.rotate({dq.i * scale, dq.j * scale, dq.k * scale});
      zRatePeak = fmaxf(zRatePeak, fabsf(world.z));
    }
  }
  shakeLastQ = q;
  shakeLastTime = now;
  if (absolute_time_diff_us(shakeWindowStart, now) >= 250000) {
    LogQueue::Log("[SHAKE] peak deg/s x %.1f y %.1f z %.1f, about the vertical %.1f\n", shakePeak.x, shakePeak.y,
                  shakePeak.z, zRatePeak);
    const bool buzz = zRatePeak > SHOULDER_Z_JITTER_DEG_PER_SEC && zRatePeak < SHOULDER_Z_JITTER_MAX_DEG_PER_SEC;
    zJitterWindows = buzz ? zJitterWindows + 1 : 0;
    shakePeak = {0.0f, 0.0f, 0.0f};
    zRatePeak = 0.0f;
    shakeWindowStart = now;
  }
}

// Shoulder-z buzzing at rest gets a kick, see SHOULDER_Z_JITTER_DEG_PER_SEC. Engine task, calibrated.
void ArmShoulder::zJitterTick() {
  const absolute_time_t now = get_absolute_time();
  if (xSemaphoreTake(zCommandMutex, 0) != pdTRUE) {
    return;  // a host command going in - next tick
  }
  const float command = shoulderZ.getPhysicalAngle();
  const auto since = [&](absolute_time_t t) { return absolute_time_diff_us(t, now) / 1000; };
  if (zKick != ZKick::None) {
    // Each step once the last plan is over (and a short pause - the servo still catching up).
    if (!shoulderZ.isMoving() && since(zKickPhaseAt) >= SHOULDER_Z_KICK_PAUSE_MS) {
      if (zKick == ZKick::Out) {
        shoulderZ.planMove(zKickTarget, SHOULDER_Z_KICK_BACK_MS, SHOULDER_DEAD_ZONE);
        zKick = ZKick::Back;
      } else {
        zKick = ZKick::None;
        zJitterWindows = 0;  // the windows counted while kicking don't count
        LogQueue::Log("[DIAG] shoulder-z kick %d done, back at %.2f\n", zKicksInRow, command);
      }
      zKickPhaseAt = now;
    } else if (shoulderZ.isMoving()) {
      zKickPhaseAt = now;
    }
    zLastCommand = shoulderZ.getPhysicalAngle();
    zMovedAt = now;
    xSemaphoreGive(zCommandMutex);
    return;
  }
  if (isnan(command) || !shoulderZ.isHolding()) {
    xSemaphoreGive(zCommandMutex);
    return;
  }
  if (zJitterWindows > 0) {
    zBuzzAt = now;
  } else if (zKicksInRow > 0 && since(zBuzzAt) >= SHOULDER_Z_KICK_CALM_MS) {
    zKicksInRow = 0;
  }
  if (isnan(zLastCommand) || fabsf(command - zLastCommand) > 0.01f || shoulderZ.isMoving() ||
      shoulderY.isMoving()) {
    zLastCommand = command;
    zMovedAt = now;
  }
  if (since(zMovedAt) >= SHOULDER_Z_IDLE_STILL_MS && zJitterWindows >= SHOULDER_Z_JITTER_WINDOWS) {
    if (zKicksInRow < SHOULDER_Z_KICK_MAX) {
      const float side = (zKicksInRow % 2 == 0) ? 1.0f : -1.0f;
      zKicksInRow++;
      LogQueue::Log("[DIAG] shoulder-z buzzing at rest (%d windows at %.0f-%.0fdeg/s about the vertical) - kick %d, %+.1fdeg from %.2f\n",
                    (int)zJitterWindows, SHOULDER_Z_JITTER_DEG_PER_SEC, SHOULDER_Z_JITTER_MAX_DEG_PER_SEC, zKicksInRow,
                    side * SHOULDER_Z_KICK_DEG, command);
      zKickTarget = command;
      shoulderZ.planMove(command + side * SHOULDER_Z_KICK_DEG, SHOULDER_Z_KICK_OUT_MS, SHOULDER_DEAD_ZONE);
      zKick = ZKick::Out;
      zKickPhaseAt = now;
    } else if (zKicksInRow == SHOULDER_Z_KICK_MAX) {
      zKicksInRow++;  // logged once
      LogQueue::Log("[DIAG] shoulder-z still buzzing after %d kicks - left until its next command\n", SHOULDER_Z_KICK_MAX);
    }
  }
  xSemaphoreGive(zCommandMutex);
}

int ArmShoulder::updateQuaternion(IMUBase *position) {
  monitorShake(position->quaternion.load());
  Quaternion baseQ = base.load();
  if (!baseQ.isValid()) {
    return ERROR_PART_IS_NOT_CALIBRATED;
  }
  Quaternion quat = baseQ * position->quaternion.load();
  return ArmPart::updateQuaternion(quat);
}

int ArmShoulder::updateGyroscope(IMUBase *position) {
  return ArmPart::updateGyroscope(position->gyroscope);
}

int ArmShoulder::updateAccelerometer(IMUBase *position) {
  Accelerometer acc = position->accelerometer.load();
  return ArmPart::updateAccelerometer(acc);
}

int ArmShoulder::updateAccuracy(IMUBase *position) {
  return ArmPart::updateAccuracy(position->accuracy);
}

void ArmShoulder::busReceiveCallback(can2040_msg frame) {
  if (frame.id == CAN_GRAVITY_LOADS) {
    const int16_t load = (int16_t)(frame.data32[0] & 0xFFFF);
    if ((uint16_t)load != PARAMETER_IS_NAN) {
      shoulderY.setGravityLoad(load / 1000.0f);
    }
    const uint16_t flags = (frame.data32[1] >> 16) & 0xFFFF;  // PARAMETER_IS_NAN: an older host
    const bool retreat = flags != PARAMETER_IS_NAN && (flags & GRAVITY_FLAG_RETREAT) != 0;
    shoulderY.setStreamRetreat(retreat);  // Z runs on its servo's own position: nothing to let go of
    shoulderY.setStreamRetreatWay(retreat ? GRAVITY_RETREAT_WAY(flags, 0) : 0);
    return;
  }
  if (frame.id == CAN_TUNE) {
    const TuneRequest r = decodeTune(frame.data);
    if (r.joint == TUNE_JOINT_SHOULDER_Y || r.joint == TUNE_JOINT_SHOULDER_Z) {
      const bool y = r.joint == TUNE_JOINT_SHOULDER_Y;
      float value;
      if (r.param == TUNE_DAMPING_RATE_TAU) {
        value = y ? pitchRate.tune(r.set, r.value) : NAN;  // Z isn't damped
      } else {
        value = (y ? shoulderY : shoulderZ).tune(r.param, r.set, r.value);
      }
      replyTune(r.joint, r.param, r.set, value);
    }
    return;
  }

  if (frame.id == CAN_SHOULDER_SET_YZ_DEGREE) {
    uint32_t raw = frame.data32[0];
    uint16_t angleYS = raw & 0xFFFF;
    uint16_t angleZS = (raw >> 16) & 0xFFFF;
    float angleY = (angleYS == PARAMETER_IS_NAN) ? NAN : angleYS / 10.0f;
    float angleZ = (angleZS == PARAMETER_IS_NAN) ? NAN : angleZS / 10.0f;
    uint32_t raw1 = frame.data32[1];
    uint16_t timeMS = raw1 & 0xFFFF;
    timeMS = (timeMS == PARAMETER_IS_NAN) ? 0 : timeMS;
    // The host's end-of-stream shift for Y, 0.01deg signed (see Servo::setStreamEndShift()).
    const uint16_t shiftYS = (raw1 >> 16) & 0xFFFF;
    basePlan.waypoint(angleZ, timeMS);  // Z's turn, for Y's correction (see BASE_TURN_HOLD_MS)

    // A short timeMS is a waypoint of a stream (a straight-line move) - see Servo::streamTo().
    const bool stream = (timeMS > 0 && timeMS <= STREAM_MAX_MS);
    if (!isnan(angleY)) {
      shoulderY.setStreamEndShift((shiftYS == PARAMETER_IS_NAN ? NAN : (int16_t)shiftYS / 100.0f));
      stream ? shoulderY.streamTo(angleY, timeMS, SHOULDER_DEAD_ZONE)
             : shoulderY.planMove(angleY, timeMS, SHOULDER_DEAD_ZONE);
    }
    // Z on the minimum-jerk curve too (2026-11-06): the plain target jumped to the turn's speed at
    // 180deg/s^2 and dropped from it the same way at the deadline (0->13deg/s in 0.07 s and 13->~2
    // 3 s later for a 40deg turn in 3000 ms), and each step set the arm swaying sideways at ~1 Hz,
    // +-2deg at the wrist. Open-loop, so the plan's IMU offset is ~0 and it just shapes the command.
    if (!isnan(angleZ)) {
      // The host's Z is the arm's heading (see zHoldTick()): the command is that less what the hold
      // falls short by at the servo's range end, within the range the frame leaves.
      angleZ = std::clamp(angleZ - zHoldError, shoulderZ.safeMinDegree, shoulderZ.safeMaxDegree);
      // The host's command wins over a kick (see zJitterTick()) and allows the kicks again.
      xSemaphoreTake(zCommandMutex, portMAX_DELAY);
      if (zKick != ZKick::None) {
        zKick = ZKick::None;
        LogQueue::Log("[DIAG] shoulder-z kick cancelled - host command %.2f\n", angleZ);
      }
      zKicksInRow = 0;
      stream ? shoulderZ.streamTo(angleZ, timeMS, SHOULDER_DEAD_ZONE)
             : shoulderZ.planMove(angleZ, timeMS, SHOULDER_DEAD_ZONE);
      xSemaphoreGive(zCommandMutex);
    }
  }

  if (frame.id == CAN_USE_IMU) {
    uint8_t mode = frame.data32[0] & 0xFF;
    useIMUMode.store(mode);
    setUseIMUStatus(mode);
  }

  if (frame.id == CAN_SHOULDER_FIRMWARE_UPGRADE) {
    ArmPart::sendFirmwareUpgradeMessage();
    setUpgrading(true);
    updateStatuses();
    vTaskDelay(pdMS_TO_TICKS(1000));
    rebootInBootMode();
  }
}

int ArmShoulder::begin() {
  if (taskHandle == NULL) {
    if (xTaskCreateAffinitySet(ArmShoulder::engineTask,
                               "ArmShoulder::engineTask", 4096, this, 4,
                               ARM_CORE, &taskHandle) == pdFAIL) {
      printf("Failed to create ArmShoulder engine task\n");
      return ERROR_ENGINE_TASK_CREATION_FAILED;
    } else {}
  }
  return 0;
}

Vector3 ArmShoulder::getIMUAngles() {
  Quaternion qm = base.load() * imu.quaternion.load();
  float yawZ = qm.twistAngle({0.0f, 0.0f, 1.0f});

  // The rotation about the joint's own axis (body y) since calibration, straight from the
  // quaternion - gravity only seeds calibration (angleFromGravityY()). Absolute against base, so no
  // per-tick integration: integrating per-tick deltas is what ran away on 2026-08-24 (5.56 ->
  // 71.79deg until the 180 limit). The gravity projection that replaced it, atan2(-g.x, g.z), is
  // undefined once gravity lies along the joint axis: with the platform rolled sideways it flipped by
  // ~150deg and, no guards left, the shoulder chased it 0 -> 180 and back (2026-11-03, axis 83deg off
  // horizontal, twist about y -2.5deg at the moment gravity read -80). A roll the joint can't correct
  // gives no twist about its axis, so the joint just holds. On a level platform the two agree within
  // 0.05deg (replayed on the 2026-11-02 moves); a turn about the vertical leaks in only in proportion
  // to how far the joint axis is off horizontal.
  float pitchX;
  float pitchXAbs = qm.twistAngle({0.0f, 1.0f, 0.0f});
  if (!qm.isValid() || isnan(pitchXAbs)) {
    // Glitched reading - hold the last value instead of feeding NaN/garbage forward.
    pitchX = accumulatedPitchX;
  } else if (!pitchIntegrationValid) {
    pitchX = pitchXAbs;
    accumulatedPitchX = pitchXAbs;
    pitchIntegrationValid = true;
  } else {
    // Sanity clamp, not a control filter: real per-tick motion is bounded by servo speed, so a
    // implausibly large single-sample jump is treated as a glitch and capped rather than trusted
    // outright - a second line of defense against the same class of bad reading.
    constexpr float maxPlausibleDeltaRad = 10.0f * DEG_TO_RAD;
    float delta = std::clamp(pitchXAbs - accumulatedPitchX, -maxPlausibleDeltaRad, maxPlausibleDeltaRad);
    accumulatedPitchX += delta;
    pitchX = accumulatedPitchX;
  }

  static Periodic axisPrinter(pdMS_TO_TICKS(300));
  axisPrinter.interval([&]() {
    LogQueue::Log("[DIAG] pitchX=%.2f yawZ=%.2f\n", pitchX * RAD_TO_DEG, yawZ * RAD_TO_DEG);
    // Raw local sensor reading, before any base transform - to distinguish a genuine sensor
    // glitch (raw i/j/k/real jumps) from a computation issue (raw looks smooth, yawZ doesn't).
    Quaternion raw = imu.quaternion.load();
    LogQueue::Log("[DIAG] rawQuat i=%.4f j=%.4f k=%.4f real=%.4f\n", raw.i, raw.j, raw.k, raw.real);
  });

  return {0, pitchX, yawZ};
}

Vector3 ArmShoulder::getPhysicalAngles(Vector3 &imuAngles) {
  return { 0, (imuAngles.y * RAD_TO_DEG + shoulderYHomeAngle), (imuAngles.z * RAD_TO_DEG + SHOULDER_Z_HOME_POSITION) };
}

// Quaternion-based (getGravityVector()), not raw accelerometer - a raw accelerometer can't tell
// gravity apart from real linear acceleration, so it picks up any actual vibration/shake as a
// (wrong) tilt change. Calibration is exactly when the servo moves fastest/hardest (large error,
// max commanded speed), so any real mechanical vibration there would corrupt this reading and
// feed a bogus angle back into the control loop - this was the actual root cause of the repeating
// chaotic-oscillation-during-calibration incidents (confirmed live: zero jumps/chaos with this
// formula under real hand-driven motion, vs. constant chaos with the old raw-accelerometer one).
// PWM_OFFSET: unlike ArmWrist::angleFromGravityY(), this axis's raw atan2 zero-crossing does NOT
// land at PWM=SHOULDER_Y_HOME_POSITION - measured live (engines off, arm hand-positioned at true
// vertical): raw read ~-2deg where PWM-space expects 90deg. Baked in here so the function's return
// value is directly PWM-comparable everywhere else in this file, matching every other module's convention.
constexpr float SHOULDER_GRAVITY_Y_PWM_OFFSET = 92.0f;

// Revised 2026-08-31: hand-verified at three known reference points with engines off (0deg, 90deg
// vertical, 180deg - the true mechanical stops) that this formula tracks close to 1:1 across the
// FULL range (res read 0.90, ~89, 178.51 respectively) - there's no real geometric wrap or
// non-monotonic region in the static relationship. The chaotic negative/jumpy readings seen live
// during fast calibration moves were tick-to-tick glitches (matching the same class of issue
// getIMUAngles() already guards against), not a position-dependent formula breakdown - a prior
// version of this comment misdiagnosed that jump as landing in "wrapped garbage" when the jump
// destination was actually close to the correct value and the readings before it were the glitch.
// MIN/MAX now cover the true valid range with margin, not a guessed "safe middle."
// MIN widened from -15 (2026-10-31): unpowered, the arm's weight back-drives the servo past its
// commandable 0 down to the joint's real mechanical stop at ~-23 (confirmed live by the user) - with
// -15 every sample there was rejected and calibration silently never started. The seed still clamps
// to 0, so starting from there is one deliberate jump up to PWM 0 (logged in calibrateYLoop()).
// MAX widened from 195 the same way (2026-11-03): leaning over the far side, the arm rested at its
// mechanical stop there, ~212.9 (confirmed by the user), past the commandable 180, and calibration
// again never started. The seed clamps to 180 - one jump back to PWM 180 (33deg, confirmed live).
// 7deg over the stop: it read 212.91-212.96 across two boots.
constexpr float SHOULDER_GRAVITY_Y_MIN = -35.0f;
constexpr float SHOULDER_GRAVITY_Y_MAX = 220.0f;
// Tick-to-tick glitch filter, mirroring getIMUAngles()'s sanity clamp - time-aware rather than a
// flat per-call threshold, since this function is called from both a tight ~5ms tracking loop and
// a slower ~250ms idle-diagnostic loop. Rate is more generous than maxAngularSpeed (60deg/s)
// because free, unpowered motion (e.g. drooping under gravity with engines off) isn't bounded by
// the servo's own commanded speed.
constexpr float SHOULDER_GRAVITY_Y_MAX_DEG_PER_SEC = 120.0f;
constexpr float SHOULDER_GRAVITY_Y_MIN_JUMP_FLOOR = 5.0f; // deg, for back-to-back calls

float ArmShoulder::angleFromGravityY() {
  Quaternion q = imu.quaternion.load();
  if (!q.isValid()) {
    return NAN;
  }
  Vector3 g = q.getGravityVector();
  float res = atan2(-g.x, g.z) * RAD_TO_DEG + SHOULDER_GRAVITY_Y_PWM_OFFSET;

  static Periodic gravityPrinter(pdMS_TO_TICKS(300));
  gravityPrinter.interval([&]() {
    LogQueue::Log("[DIAG] shoulder angleFromGravityY: res=%.2f physical=%.2f\n", res, shoulderY.getPhysicalAngle());
  });

  if (res < SHOULDER_GRAVITY_Y_MIN || res > SHOULDER_GRAVITY_Y_MAX) {
    return NAN;
  }

  absolute_time_t now = get_absolute_time();
  if (!isnan(lastGoodGravityY)) {
    float elapsedSec = absolute_time_diff_us(lastGoodGravityYTime, now) / 1000000.0f;
    float maxPlausibleJump = std::max(SHOULDER_GRAVITY_Y_MAX_DEG_PER_SEC * elapsedSec, SHOULDER_GRAVITY_Y_MIN_JUMP_FLOOR);
    if (fabsf(res - lastGoodGravityY) > maxPlausibleJump) {
      return NAN;
    }
  }

  lastGoodGravityY = res;
  lastGoodGravityYTime = now;
  return res;
}
