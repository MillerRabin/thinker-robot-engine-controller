#pragma once

#include "../config/config.h"
#include "../periodic/periodic.h"
#include "../speedBuffer/speedBuffer.h"
#include "../logQueue/logQueue.h"
#include "hardware/clocks.h"
#include "pico/divider.h"
#include "pico/stdlib.h"
#include <FreeRTOS.h>
#include <algorithm>
#include <hardware/pwm.h>
#include <iostream>
#include <math.h>
#include <task.h>

#define SERVO_OK 0
#define SERVO_DEGREE_IS_BELOW_MINIMUM 1
#define SERVO_DEGREE_IS_ABOVE_MAXIMUM 2
#define SERVO_DEGREE_IS_NAN 3
#define SERVO_NOT_INITIALIZED 4
#define SERVO_FREQUENCY_OUT_OF_RANGE 5
#define SERVO_WRONG_PERIODS 6

class Range {
public:
  const float from;
  const float to;
  Range(const float from, const float to) : from(from), to(to) {}
};

struct PWMParameters {
  uint8_t divInt;
  uint8_t divFrac;
  uint32_t wrap;
};

class Servo {
private:
  uint pin;
  uint slice;
  uint channel;
  
  uint8_t clk_divider = 1;
  const float lowPeriod;
  const float highPeriod;
    
  uint16_t lowSlices = 0;
  uint16_t highSlices = 0;
  uint16_t delta = 0;
  float pulseStep = 0.0f;
  bool pulseStepLogged = false;
  bool initialized = false;
  TickType_t positionTime = 0;
  const TickType_t positionInterval = pdMS_TO_TICKS(1000);
  constexpr static float tickInterval = (float)ENGINE_TASK_LOOP_TIMEOUT_US;
  // =========================================================
  // Servo / movement control settings
  // =========================================================
  float deadZone = 1.0f; // допустимая ошибка по углу (deg)
  const uint64_t stabilizationTimeUs = 500000;

  // Past-deadline speed is gradient-based (proportional to absError), not flat - a flat 1deg/s felt
  // too slow recovering from a real external disturbance (someone rotating the whole arm), but
  // going back to the plain error/timeLeft formula reproduced the original sustained oscillation
  // (see tick()'s comment). stabilizationSpeed is the ceiling that gradient is clamped to - same
  // ceiling already proven safe for initial-seed-recovery scaling elsewhere.
  float stabilizationGainPerSec = 0.5f; // deg/s per deg of error, see setHoldResponse()
  float stabilizationSpeed = 18.0f; // deg/s ceiling

  const float maxAngularSpeed = 60.0f;   // deg/s
  float maxAngularAccelerationCmd = 180.0f; // deg/s^2
  float appliedSpeedDegPerSec = 0.0f; // signed, ramped toward the desired speed by maxAngularAccelerationCmd
  const float maxAngleStepPerTick = 30.0f; // deg, to prevent too large steps in case of long delays
  int64_t timeUs = 1000000; // default 1 second
  absolute_time_t moveStarted = 0;
  absolute_time_t lastTickTime;
  float velocityKp = 0.3f;  // velocity loop gain
  
  float imuAngle = NAN;      // real angle from IMU, low-pass filtered in setIMUAngle()
  const float imuFilterAlpha = 0.2f; // lower = smoother but laggier
  float lastIMUAngle = NAN;  // last angle from IMU, used for acceleration estimation
  float physicalAngle = NAN; // commanded servo angle
  float targetAngle = NAN;   // target angle

  // REMOVED (2026-11-03, the user's call): the last freeze guard - error grown by more than 2deg in
  // each of 6 consecutive 0.3 s checks. Like the stall check below, it read a tilting base as a
  // fault: on a fast platform tilt the error outgrows the hold speed. With it went the whole
  // diverging/isDiverging() freeze; a joint now always keeps correcting.


  // REMOVED (2026-08-24): a "lead clamp" + hard physicalAngle-vs-imuAngle gap guard used to live
  // here, meant to stop physicalAngle from racing ahead of imuAngle. Both versions tried (an
  // absolute-gap version, then an anchored-relative-progress version) assumed some fixed
  // correspondence between physicalAngle's scale and imuAngle's scale - offset-only, then
  // offset-plus-1:1-slope. BOTH assumptions were confirmed wrong for elbow, the second time by
  // causing a REAL, physically-observed dangerous oscillation live (elbow commanded to swing
  // between its 0 and 270deg Range limits during calibration, chasing a mathematically-predicted
  // physicalAngle that didn't correspond to reality - see project memory item 57 for the full
  // incident). Do not reintroduce a check that assumes a specific physicalAngle-vs-imuAngle
  // relationship without solid, full-range live-measured evidence it holds for every joint that
  // will use it - it doesn't for elbow, and there's no guarantee it holds for future joints either.

  // REMOVED (2026-11-03): a stall check that froze the joint when imuAngle had moved less than 2deg
  // over 5 s with the error still >= 2deg - built for windup while the data lagged ("physicalAngle
  // ran from ~91 to its 180 range limit over several seconds while imuAngle sat at ~90"). It assumed a
  // still base: a joint holding its angle while the platform or its parent tilts rocks around its
  // target, so the IMU ends where it started 5 s earlier while the command has moved 17deg - it froze
  // the elbow, then the shoulder, into recalibrations on a live platform tilt. Windup now ends at the
  // safe limit, where tick() holds.

  // Error size that counts as a real correction rather than noise or a bias - see the
  // fine-correction budget in tick().
  static constexpr float minProgressDeg = 2.0f;

  // Opt-in anti-windup limit (deg), NAN = disabled - see setMaxLead() and tick().
  float maxLeadDeg = NAN;

  // Fine-correction budget - see tick(). Reset only by a new target (setTargetAngle()/reset()), not
  // by resetCorrection(), which also runs on every dead-zone dip.
  float fineAnchorPhysical = NAN;
  float fineCorrectionBudgetDeg = 3.0f; // see setFineCorrectionBudget()
  // When absError first went >= minProgressDeg, 0 while below - the anchor is only released once
  // that lasts fineReleaseUs (see tick()).
  absolute_time_t coarseSince = 0;
  static constexpr int64_t fineReleaseUs = 1000000;
  // Opt-in, NAN = off: an error this large releases the anchor at once - see setFineReleaseError().
  float fineReleaseErrorDeg = NAN;

  // True while the PWM output carries a real commanded pulse (set by setDegreeDirect(), cleared by
  // release()) - the constructor's homePosition is bookkeeping only, nothing is output until then.
  bool outputActive = false;

  // Restarts the speed ramp and the fine-budget release timer - see tick().
  void resetCorrection();

  // Active damping, opt-in (see setDamping()): each tick the pulse leads physicalAngle by
  // -dampingGainSec * (linkRate - the rate the link should have), past the deadband and within
  // +-dampingMaxDeg. physicalAngle stays the command - the offset only goes to the output.
  float dampingGainSec = 0.0f;
  float dampingMaxDeg = 0.0f;
  float dampingDeadbandDegPerSec = 0.0f;

  // Hold hysteresis, opt-in (see setHoldHysteresis()): once the joint has settled in the dead zone,
  // tick() holds still until the error stays past holdWakeDeg for holdWakeUs. NAN = off.
  float holdWakeDeg = NAN;
  float holdWakeNowDeg = NAN;
  int64_t holdWakeUs = 0;
  bool holdSettled = false;
  bool holdWaking = false;
  absolute_time_t holdWakeSince = 0;
  float linkRate = NAN;       // deg/s, from setLinkRate(); consumed by tick()
  float dampingOffset = 0.0f; // what the last tick() added to the pulse
  float pulseOffset = 0.0f;   // damping + dither on the output after the last tick()
  void tickCommand();
  void applyDamping();

  // Dither, opt-in (see setDither()): a square wave on the output while the joint moves.
  float ditherAmpDeg = 0.0f;
  int64_t ditherHalfPeriodUs = 0;
  float ditherLevel = 0.0f;           // 0..1, ramped in and out
  float ditherSign = 1.0f;
  float ditherOffset = 0.0f;          // what the last tick() added to the pulse
  bool ditherAllowed = false;         // from allowDither(); consumed by tick()
  absolute_time_t ditherFlipAt = 0;
  absolute_time_t ditherMotionAt = 0; // the last tick the joint was moving
  absolute_time_t ditherTickAt = 0;
  void ditherTick();

  // Streaming (see streamTo()): a setpoint that runs to each waypoint in turn, and the command after it.
  bool streamActive = false;
  float streamSetpoint = NAN;       // IMU space: where the link should be now
  float streamTarget = NAN;         // the latest waypoint
  float streamSpeed = 0.0f;         // deg/s, the setpoint's speed until it reaches streamTarget
  float streamLinkSpeed = 0.0f;     // the setpoint's speed this tick - the link's expected rate
  float streamErrorLP = 0.0f;       // setpoint - IMU, low-passed over STREAM_ERROR_TAU_SEC
  float streamStartIMU = NAN;       // where the link was when the stream began
  // The gap from the link to the first waypoint, faded out (see STREAM_ENTRY_SEC).
  float streamEntryOffset = 0.0f;   // deg, at the start
  float streamEntrySec = 0.0f;      // this stream's fade
  float streamEntry = 0.0f;         // deg, what's left of it now
  absolute_time_t streamStartedAt = 0;
  // End-of-stream overshoot compensation (see streamTick()).
  float streamPeakSpeed = 0.0f;     // deg/s, the setpoint's fastest so far
  float streamEndWeight = 0.0f;     // 0 cruising .. 1 stopped, never decreasing within a stream
  float streamEndWeightLP = 0.0f;   // the same, smoothed - the shift moves the command, so no steps
  float streamShift = 0.0f;         // deg, the shift now (signed, opposite the travel)
  float streamSpeedLP = 0.0f;       // |setpoint speed| low-passed over STREAM_END_SPEED_TAU_SEC
  float streamEndShift = 0.0f;      // deg, from setStreamEndShift()
  float streamCorrection = 0.0f;    // deg, what the correction has added to the command this stream
  bool streamCorrectionCapped = false;
  // The stream's largest correction and link-behind-setpoint error (signed, the largest by size),
  // logged at its end: how much correction a real move needs, to bound it (correctionMaxDeg) by data.
  float streamCorrectionPeak = 0.0f;
  float streamErrorPeak = 0.0f;
  // The correction paused this stream while the IMU disagreed with its accelerometer (see
  // STREAM_FUSION_GATE_DEG): for how long, and how far off it got.
  float streamPausedSec = 0.0f;
  float streamBaseTurnSec = 0.0f;     // the correction held for the base's turn (see setBaseTurnGate())
  float baseTurnRate = 0.0f;
  float baseTurnGate = 0.0f;          // TUNE_BASE_TURN_GATE
  absolute_time_t baseTurnAt = 0;     // the last tick the base turned faster than baseTurnGate
  float blockLagDeg = 0.0f;           // TUNE_BLOCK_LAG, see setBlockDetect()
  float blockErrorDeg = 0.0f;         // TUNE_BLOCK_ERROR
  float blockPushDeg = 0.0f;          // TUNE_BLOCK_PUSH
  float pushedDeg = 0.0f;             // the command pushed toward the goal with the link still, so far
  float streamBlockedSec = 0.0f;      // how long this stream has looked blocked in a row
  float streamPlanSpeedLP = 0.0f;     // deg/s, the plan's speed for the block check
  bool blocked = false;
  float frameOffset = 0.0f;  // see setFrameOffset()
  // The command less the IMU while the joint rests at its target, this hold's (NAN: not known - a move
  // since): where the command rests for the link where it is (see trackRestOffset()).
  float restOffset = NAN;
  float restBlockSec = 0.0f;           // how long it has looked held at rest in a row
  // The let-go under way (see letGo()): all of it, how much is done, since when.
  float letGoSec = LET_GO_SEC;         // TUNE_LET_GO
  float letGoTotal = 0.0f;
  float letGoDone = 0.0f;
  absolute_time_t letGoStartAt = 0;
  bool letGoActive = false;
  absolute_time_t restBlockAt = 0;
  absolute_time_t streamWaypointAt = 0;  // the last waypoint (streamTo()): a blocked joint's move goes on
  // This stream is the host's back-off from a block (see setStreamRetreat()); asked by the CAN handler,
  // taken up in tick().
  bool streamRetreat = false;
  volatile bool streamRetreatAsked = false;
  // The way back from what blocked it: against the travel of the stream it was stopped or let go in
  // (+-1; 0: not known) - a retreat's settle never goes the other way (see streamSettle()).
  int8_t streamRetreatDir = 0;
  volatile int8_t streamRetreatWayAsked = 0;  // see setStreamRetreatWay()
  int8_t retreatWay() const { return streamRetreatWayAsked != 0 ? streamRetreatWayAsked : streamRetreatDir; }
  float streamPausedFusionMax = 0.0f;
  bool streamCorrectWhenStill = true; // see setStreamCorrectWhenStill()
  // Break-away lead (see setBreakawayLead(), STREAM_LEAD_*): learned [0] lifting, [1] lowering, at the
  // reference load.
  bool leadEnabled = false;
  bool leadLearn = true;              // TUNE_LEAD_LEARN
  float leadFullSpeed = STREAM_LEAD_FULL_SPEED_DEG_PER_SEC;  // TUNE_LEAD_FULL_SPEED
  float gravityLoad = NAN;            // see setGravityLoad()
  absolute_time_t gravityLoadAt = 0;
  bool gravityLoadFresh(absolute_time_t now) const {
    return !isnan(gravityLoad) && absolute_time_diff_us(gravityLoadAt, now) < (int64_t)GRAVITY_LOAD_FRESH_MS * 1000;
  }
  // The sag feed-forward (see setSagPerLoad(), STREAM_SAG_*): deg of command per unit of load, the load
  // this stream started under (NaN: none fresh - no feed-forward this stream), the load low-passed, and
  // what the feed-forward has added to the command this stream.
  float sagPerLoad = 0.0f;            // TUNE_SAG_PER_LOAD
  float streamSagLoad0 = NAN;
  float streamSagLoadLP = NAN;
  float streamSag = 0.0f;
  // The velocity lead (see setVelocityLead(), STREAM_VELOCITY_LEAD_TAU_SEC): s, the joint's own planned
  // speed low-passed, and the lead in the command now.
  float velocityLeadSec = 0.0f;       // TUNE_VELOCITY_LEAD
  float streamOwnSpeedLP = 0.0f;
  float streamVelLead = 0.0f;
  bool streamLeadLift = true;         // this stream lifts (against gravity), see setGravityLoad()
  float streamLeadLoad = 1.0f;        // this stream's load factor, 1 without the host's
  float leadDeg[2] = {0.0f, 0.0f};
  int8_t streamLeadDir = 0;           // this stream's, once its setpoint is under way; 0 before
  float streamLeadFrom = NAN;         // the setpoint at the stream's start (its first waypoint)
  float streamLeadTarget = 0.0f;      // deg, the lead this stream takes
  float streamLead = 0.0f;            // deg, taken so far
  absolute_time_t streamLeadAt = 0;
  float streamLeadMissing = NAN;      // deg, what the lead fell short by when the link broke away
  absolute_time_t streamBrokeAt = 0;
  float streamLeadAhead = 0.0f;       // deg, the link's run past the setpoint right after that
  float streamLeadSpeedLP = 0.0f;     // deg/s, the setpoint's own speed, low-passed (the lead's scale)
  float streamLeadScale = 0.0f;       // the share of the lead that speed gives, last tick
  float streamLeadScaleBroke = 1.0f;  // ... when the link broke away
  float streamLeadScalePeak = 0.0f;   // ... at most, while the lead was armed (for the log)
  float leadCrossLoad = 0.0f;         // TUNE_LEAD_CROSS_LOAD, see setLeadCrossLoad()
  float streamLeadCross = 1.0f;       // the share of the lead the load's side leaves it, last tick
  float streamLeadCrossBroke = 1.0f;  // ... when the link broke away
  float streamLeadCrossMin = 1.0f;    // ... at least, while the lead was armed (for the log)
  float leadMinLoad = 0.0f;           // TUNE_LEAD_MIN_LOAD, see setLeadMinLoad()
  float leadBreakFadeSec = 0.0f;      // TUNE_LEAD_BREAK_FADE, see setLeadBreakFade()
  float leadKineticShare = 0.0f;      // TUNE_LEAD_KINETIC, see setLeadKinetic()
  float leadArriveDeg = 0.0f;         // TUNE_LEAD_ARRIVE, see setLeadArrive()
  float streamLeadEnding = 1.0f;      // the share of the lead the link's arrival leaves (only ever down)
  // After a stream the hold corrects at no more than STREAM_SETTLE_SPEED_DEG_PER_SEC until it settles.
  bool gentleHold = false;
  absolute_time_t streamReachAt = 0;
  float parentPlannedSpeed = 0.0f;  // deg/s, see setParentPlannedSpeed()
  bool streamTick(absolute_time_t now, int64_t dtUs);
  // After a stream: the command held while the link calms, the error averaged in blocks of
  // STREAM_CALM_BLOCK_MS (see streamWaitTick()).
  // Tunable at runtime (see tune()), the compiled defaults to start with.
  float streamGain = STREAM_GAIN;
  float streamErrorTauSec = STREAM_ERROR_TAU_SEC;
  float settleToleranceDeg = STREAM_SETTLE_TOLERANCE_DEG;
  float settlePlanSpeed = STREAM_SETTLE_PLAN_SPEED_DEG_PER_SEC;
  float calmSpanDeg = STREAM_CALM_SPAN_DEG;
  uint32_t calmBlockMs = STREAM_CALM_BLOCK_MS;
  uint32_t calmWaitMaxMs = STREAM_CALM_WAIT_MAX_MS;
  bool parentWait = true;
  bool parentFollow = true;
  float entrySec = STREAM_ENTRY_SEC;
  float correctionMaxDeg = STREAM_CORRECTION_MAX_DEG;
  float fusionGateDeg = STREAM_FUSION_GATE_DEG;
  float fusionErrorDeg = 0.0f;          // deg, from setFusionError()
  float parentSettleSpeed = 0.0f;       // deg/s, from setParentSettleSpeed()
  bool streamWaiting = false;
  absolute_time_t streamEndedAt = 0;    // the stream's end - the parent wait's bound counts from it
  absolute_time_t streamWaitStart = 0;  // the calm wait's own start - again once the parents are done
  bool streamParentWaitLogged = false;
  bool streamBlockParentBusy = false;   // a parent was settling at some point of this block
  bool streamSettlePlan = false;        // the plan running is a stream's settle (see isStreamSettling())
  volatile bool ancestorsSettling = false; // from setAncestorsSettling()
  absolute_time_t streamBlockStart = 0;
  float streamBlockMin = NAN;       // IMU, this block
  float streamBlockMax = NAN;
  float streamBlockSum = 0.0f;      // target - IMU, summed over this block
  uint32_t streamBlockCount = 0;
  float streamBlockMeans[STREAM_CALM_MEAN_BLOCKS] = {};
  uint8_t streamBlocksDone = 0;
  bool streamWaitTick(absolute_time_t now, int64_t dtUs);
  // What's left after a stream, `error` (target - IMU): left to the hold's hysteresis, or taken out in
  // one planned move.
  void streamSettle(absolute_time_t now, float error);
  // The PWM pulse for `degree`, clamped to the safe range - physicalAngle untouched.
  void writePulse(float degree);

  // Planned move (see planMove()): the command follows a minimum-jerk curve from planStart to
  // planEnd over planDurationUs, by time rather than by IMU error; tick() then falls back to its
  // slow IMU trim. planActive is written last by planMove() (CAN task) and read first by tick().
  volatile bool planActive = false;
  float planStart = NAN;
  float planEnd = NAN;
  absolute_time_t planStarted = 0;
  int64_t planDurationUs = 0;
  bool planTick(absolute_time_t now, int64_t dtUs);
  // Opt-in settle wait after a plan (see setPlanSettle()): the IMU trim holds off while the joint
  // is still moving toward the plan's end, up to planSettleMaxUs. 0 = trim right away.
  int64_t planSettleMaxUs = 0;
  bool planSettling = false;
  absolute_time_t planEndedAt = 0;
  float settleRefIMU = NAN;
  absolute_time_t settleRefTime = 0;
  static constexpr int64_t settleCheckUs = 100000;
  static constexpr float settleMotionDeg = 0.3f; // per settleCheckUs, i.e. 3deg/s
  bool settleTick(absolute_time_t now);
  // Backlash/sag compensation for planned moves (see planMove()): where a loaded joint settles
  // relative to its command depends on which way gravity loads it, so the link-minus-command
  // offset it last settled at is remembered per zone and reused as the next plan's end offset.
  // Zones: 0 below gravityNeutral, 1/2 within neutralBandDeg of it approached from below/above
  // (unloaded, the side depends on momentum), 3 above. NAN = nothing learned yet.
  float gravityNeutral = NAN;
  static constexpr float neutralBandDeg = 3.0f;
  static constexpr float learnToleranceDeg = 0.5f;
  float zoneOffset[4] = {NAN, NAN, NAN, NAN};
  int8_t planZone = -1; // zone the running planned target learns into, -1 = none or done
  int8_t zoneOf(float target, float from) const;

  // Diagnostic trace, opt-in (see enableTrace()): every traceEvery-th tick() for traceCapacity
  // samples after a target change of at least traceMinMoveDeg or a stream's start, then dumped to the
  // log a few samples per tick so the printing doesn't disturb the 5 ms loop while recording. Shows
  // whether the command itself swings with the IMU, and with what lag.
  struct TraceSample {
    uint32_t tUs;
    float target;
    float rawIMU;
    float imu;
    float physical;
    float aux; // see setTraceAux()
  };
  enum class TraceState : uint8_t { Idle, Recording, Dumping };
  static constexpr uint16_t traceCapacity = 800;
  // Every traceEvery-th tick is recorded: 800 x 2 x 5 ms = 8 s, a whole host move and the hold after it.
  static constexpr uint8_t traceEvery = 2;
  uint8_t traceSkip = 0;
  static constexpr float traceMinMoveDeg = 1.0f;
  TraceSample *trace = nullptr;
  TraceState traceState = TraceState::Idle;
  // Set by setTargetAngle(), which runs on the CAN task - tick() starts the recording itself.
  volatile bool traceRequested = false;
  uint16_t traceCount = 0;
  uint16_t traceDumped = 0;
  absolute_time_t traceStart = 0;
  float traceFrom = NAN;
  float traceTo = NAN;
  uint16_t traceTimeMS = 0;
  float rawIMUAngle = NAN; // setIMUAngle()'s input before the low-pass filter, for the trace
  float traceAux = NAN;
  void traceTick(absolute_time_t now);

  int getWrapAndDivider(const uint freq, PWMParameters& params) const;
  uint16_t getSlices(const float targetPeriod, const float period, const uint32_t wrap) const;
  Periodic printer;

public:
  const float maxDegree;
  const float minDegree;
  // Software-enforced safety limits, separate from minDegree/maxDegree: those two calibrate the
  // degree-to-PWM-pulse-width scale (pulseStep) and must stay equal to the servo's true full
  // mechanical span, or the whole degree scale silently distorts. Pass safeRange to the constructor
  // instead to keep commands away from a physical stop found empirically - it clamps without
  // touching pulseStep. Defaults to the full degreeRange (no extra restriction) when omitted.
  // rangeSafe*: the servo's own; safe*: the joint's frame's, the servo's less the frame offset (see
  // setFrameOffset()) - what every command is checked and clamped against.
  const float rangeSafeMinDegree;
  const float rangeSafeMaxDegree;
  float safeMinDegree;
  float safeMaxDegree;
  int setDegreeDirect(const float degree);
  // Runs the joint in a frame turned by offset from the servo's own: every angle it's given, holds and
  // reports stays where it is, and the servo turns to angle + offset - shoulder-z keeps the arm's
  // heading as the platform turns under it (ArmShoulder::zHoldTick()). Kept so the command stays in
  // the servo's safe range: returns the offset taken.
  float setFrameOffset(float offset);
  float getFrameOffset() const { return frameOffset; }
  // Back to the servo's own frame, the command where the servo is (before a calibration, on a release).
  void foldFrameOffset();
  int setFrequency(const uint freq);

  Servo(const uint pin, Range degreeRange, const float homePosition,
        const float freq = 50, const float lowPeriod = 0.0005f,
        const float highPeriod = 0.0025f, Range safeRange = Range(NAN, NAN));
  bool setTargetAngle(const float angle, uint16_t timeMS, float deadZone);
  // setTargetAngle() for a commanded move: the command travels the IMU distance to the target on a
  // smooth, time-based curve instead of chasing the IMU error - see tick() and planTick().
  bool planMove(const float angle, uint16_t timeMS, float deadZone);
  // For a joint slower than its plans: after a plan, wait (up to maxMS) for the joint to stop
  // before the IMU trim starts, so the trim doesn't push the command on while the joint catches up.
  void setPlanSettle(uint32_t maxMS) { planSettleMaxUs = (int64_t)maxMS * 1000; }
  // IMU-space angle where gravity doesn't load the joint (vertical) - enables the per-zone
  // backlash compensation of planMove(). Set after each calibration.
  void setGravityNeutral(float angle) { gravityNeutral = angle; }
  float getTargetAngle() const { return targetAngle; }

  void setIMUAngle(float value);
  
  float getPhysicalAngle() const { return physicalAngle; }
  float getIMUAngle() const { return imuAngle; }

  // =========================================================
  // Config setters
  // =========================================================
  void setTimeMS(uint16_t timeMS);
  void setDeadZone(float dz);
  // Only for a joint whose physicalAngle and imuAngle are verified to share one scale (offset ~0,
  // slope ~1) - elbow's didn't when a relationship-assuming check was last tried (see the removed
  // lead-clamp comment above). Unlike that check, this one only ever holds physicalAngle back.
  void setMaxLead(float deg) { maxLeadDeg = deg; }
  // A joint whose backlash is wider than the default 3deg needs a wider budget, or the command can't
  // cross the backlash once the error is small and the joint never settles (see tick()).
  void setFineCorrectionBudget(float deg) { fineCorrectionBudgetDeg = deg; }
  // For a joint holding its own angle against a parent's motion: the budget's 1 s release made it
  // ride along with the parent for that whole second (the wrist tilted 17.7deg on a 15deg elbow move,
  // 2026-11-03). An error this large is a real disturbance - beyond the noise and the sub-degree
  // bias the budget exists for - so it releases the anchor at once.
  void setFineReleaseError(float deg) { fineReleaseErrorDeg = deg; }
  // Holding gain and speed ceiling once past a move's deadline (see tick()). The defaults (0.5/s,
  // 18deg/s) date from 2026-08-26, when data lagged and faster recovery oscillated; a joint that
  // must follow a parent's motion needs more.
  void setHoldResponse(float gainPerSec, float maxSpeed) {
    stabilizationGainPerSec = gainPerSec;
    stabilizationSpeed = std::min(maxSpeed, maxAngularSpeed);
  }
  // An extra value recorded with every trace sample, e.g. an independent angle estimate to check
  // the IMU angle against. Set it before tick().
  void setTraceAux(float value) { traceAux = value; }
  // Starts a trace now if none is running - for a disturbance from outside, when the joint's own
  // target doesn't change (see enableTrace()).
  void requestTrace() {
    if (trace != nullptr && traceState == TraceState::Idle) {
      traceFrom = targetAngle;
      traceTo = targetAngle;
      traceTimeMS = 0;
      traceRequested = true;
    }
  }
  // Allocates the trace buffer (~19 KB) - see TraceSample. False if the heap can't spare it.
  bool enableTrace();
  bool isTraceIdle() const { return traceState == TraceState::Idle && !traceRequested; }
  // Active damping: the servo yields against the link's own swing. gainSec = degrees of pulse per
  // deg/s of the link moving faster than the command does, past deadbandDegPerSec; maxDeg bounds the
  // offset. 0 = off.
  void setDamping(float gainSec, float maxDeg, float deadbandDegPerSec) {
    dampingGainSec = gainSec;
    dampingMaxDeg = maxDeg;
    dampingDeadbandDegPerSec = deadbandDegPerSec;
  }
  // The link's angular rate about this joint's axis (deg/s, IMU-measured, positive the way a growing
  // command turns it), for this tick only: tick() consumes it, so a joint that stops feeding it - or
  // feeds NaN - gets no damping.
  void setLinkRate(float degPerSec) { linkRate = degPerSec; }
  // A waypoint of a stream (a straight-line move, one every ~100 ms, see STREAM_MAX_MS): not a move of
  // its own - a plan would start from rest at every one and the joint would stutter. The setpoint runs
  // to `angle` (IMU space) in timeMS at a constant speed, picking up from where it is; the command moves
  // at that speed less the parent's planned speed, plus STREAM_GAIN times the IMU's distance to the
  // setpoint low-passed over STREAM_ERROR_TAU_SEC. The first waypoint starts the setpoint where the
  // link is. STREAM_END_MS after reaching the
  // last one the joint holds it like any target. Any other target ends the stream.
  bool streamTo(const float angle, uint16_t timeMS, float deadZone);
  // The planned speed (deg/s) of the link this one rides on, about a parallel axis, while that one
  // streams: the command turns against it as planned - no measured rate in the loop (that fed back
  // through the arm's compliance and swung the whole arm, 2026-11-06). 0 when the parent isn't moving.
  void setParentPlannedSpeed(float degPerSec) { parentPlannedSpeed = degPerSec; }
  // Hold hysteresis: once the IMU error has come inside the dead zone, the joint isn't corrected
  // again until the error stays above wakeDeg for sustainMS, or at once past wakeNowDeg. A knock's
  // tremor flips sign faster and leaves it alone; a platform tilt, a real slip or a parent's move
  // wakes it. A new target ends the wait.
  void setHoldHysteresis(float wakeDeg, uint32_t sustainMS, float wakeNowDeg) {
    holdWakeDeg = wakeDeg;
    holdWakeUs = (int64_t)sustainMS * 1000;
    holdWakeNowDeg = wakeNowDeg;
  }
  float getDampingOffset() const { return dampingOffset; }
  // How far this joint's link overruns the end of a stream, deg, signed (+ = past the end toward
  // growing angles): the setpoint ends that much short, blended in as it slows (see streamTick()).
  // The host learns it per joint and direction - in joint angles, so a child doesn't take its parent's
  // overrun for its own - and sends it with each waypoint. NaN = 0.
  void setStreamEndShift(float deg) { streamEndShift = isnan(deg) ? 0.0f : deg; }
  // The stream setpoint's speed this tick, deg/s (0 when not streaming) - see streamTo().
  float getStreamLinkSpeed() const { return streamActive ? streamLinkSpeed : 0.0f; }
  // After a stream, waiting for the link to calm before it settles (see streamWaitTick()).
  bool isStreamWaiting() const { return streamWaiting; }
  // Still putting the last stream right: waiting to calm, or settling (ARM_SETTLING for the children).
  bool isStreamSettling() const { return streamWaiting || (planActive && streamSettlePlan); }
  // Whether a parent joint (any up the chain) is still settling its last stream, set every tick before
  // tick(): this joint then waits for it, its command held, and settles after it - in one move, what
  // the parent's settle left it too (see STREAM_PARENT_WAIT_MAX_MS).
  void setAncestorsSettling(bool value) { ancestorsSettling = value; }
  // The parent joint's command speed while it settles its last stream (its getStreamSettleSpeed(), off
  // the bus; 0 otherwise), set every tick before tick(): waiting for the parent, this joint's command
  // turns against it so its link holds its absolute angle (see SETTLE_SPEED_STALE_MS).
  void setParentSettleSpeed(float degPerSec) { parentSettleSpeed = degPerSec; }
  // How far the IMU's quaternion is from its own accelerometer (LocalBNO::getFusionErrorDeg()), every
  // tick: past the gate the stream correction pauses (see STREAM_FUSION_GATE_DEG).
  void setFusionError(float deg) { fusionErrorDeg = deg; }
  void setFusionGate(float deg) { fusionGateDeg = deg; }
  // This joint's command speed while it settles its last stream, else 0 - for its child.
  float getStreamSettleSpeed() const { return (planActive && streamSettlePlan) ? appliedSpeedDegPerSec : 0.0f; }
  // Sets (set, value not NaN) and/or reads one of the TUNE_* parameters (common/tuning/tuning.h),
  // clamped to a safe range; returns the value in effect, NaN for one a Servo doesn't have.
  float tune(uint8_t param, bool set, float value);
  // Everything the last tick() added to the pulse on top of the command: damping and dither.
  float getPulseOffset() const { return pulseOffset; }
  // Dither: a square wave of +-ampDeg flipping every halfPeriodMS, added to the output while the joint
  // moves - a stream's setpoint or a planned move's curve travelling, never a hold or a settle (see
  // ditherTick()) - and ramped out DITHER_HOLD_MS after it stops. Measured live (2026-11-07, servo trace): at the slow end of a host
  // move the elbow stood still while its command crept on at 2-7deg/s, then jumped ~1deg at 18-20deg/s
  // every ~250 ms - the servo doesn't move its output for a small command change (its dead band and
  // the gear's static friction). A dither keeps the servo working so the link follows the command.
  // The joint has to allowDither() each tick too (the module's normal tracking only - never during a
  // calibration). 0 = off.
  void setDither(float ampDeg, uint16_t halfPeriodMS) {
    ditherAmpDeg = ampDeg;
    ditherHalfPeriodUs = (int64_t)halfPeriodMS * 1000;
  }
  // This tick may dither (see setDither()); tick() consumes it.
  void allowDither() { ditherAllowed = true; }
  // false: while a stream's own setpoint stays within STREAM_STILL_DEG of where the link started (the
  // plan doesn't move this joint) the command just holds - no IMU correction until the hold after the
  // stream. For wrist Z: measured live (2026-11-10), its twist reading wandered ~1deg while the wrist
  // pitched 108deg, and the correction wound its command 8deg off before the bound stopped it.
  void setStreamCorrectWhenStill(bool on) { streamCorrectWhenStill = on; }
  // 1/s, see STREAM_GAIN (TUNE_STREAM_GAIN at runtime).
  void setStreamGain(float perSec) { streamGain = perSec; }
  // Lead the plan at a stream's start by what the link needs to break away from its gear's friction
  // that way, learned stream by stream from these (deg, lifting / lowering, at the reference load).
  void setBreakawayLead(float lift, float lower) {
    leadEnabled = true;
    leadDeg[0] = lift;
    leadDeg[1] = lower;
  }
  // Move a stream's command by the sag's change as the gravity load changes along it: degPerLoad deg
  // lower (toward smaller commands) per unit of load more - see STREAM_SAG_TAU_SEC. 0: off.
  void setSagPerLoad(float degPerLoad) { sagPerLoad = degPerLoad; }
  // Lead a stream's plan by the joint's own planned speed times sec - the servo's lag behind its
  // command (see STREAM_VELOCITY_LEAD_TAU_SEC). 0: off.
  void setVelocityLead(float sec) { velocityLeadSec = sec; }
  // Take a stream's break-away lead out as the gravity load turns over to the other side of the joint
  // (see STREAM_LEAD_CROSS_LOAD): all of it while the load it was taken for is still this far that way
  // (in units of the reference load), none once it's gone. 0: off - the lead stays till the braking.
  void setLeadCrossLoad(float load) { leadCrossLoad = load; }
  // Learn the break-away leads from each stream (TUNE_LEAD_LEARN) - on unless a module turns it off.
  void setLeadLearn(bool on) { leadLearn = on; }
  // A break-away lead of at least this share of the reference one whatever the load (see
  // STREAM_LEAD_MIN_LOAD): a joint whose start sticks by friction more than by gravity. 0: off.
  void setLeadMinLoad(float load) { leadMinLoad = load; }
  // Take the break-away lead out over sec once the link has broken away (see STREAM_LEAD_MIN_LOAD):
  // moving, friction drops and a lead left in is a run ahead. 0: off - it stays till the braking.
  void setLeadBreakFade(float sec) { leadBreakFadeSec = sec; }
  // What that fade leaves of the lead while the link moves: kinetic friction, less than the static
  // that held it at the start (see STREAM_LEAD_KINETIC). 0: all of it goes.
  void setLeadKinetic(float share) { leadKineticShare = share; }
  // Keep the lead till the link is within deg of the stream's target, and out on a smoothstep over
  // that last stretch - instead of out as the plan brakes (see STREAM_LEAD_KINETIC). 0: off.
  void setLeadArrive(float deg) { leadArriveDeg = deg; }
  // The base's (shoulder-z's) planned turn rate, deg/s, off its waypoints - every tick.
  void setBaseTurnRate(float degPerSec) { baseTurnRate = degPerSec; }
  // Hold the stream correction while the base turns faster than this, and BASE_TURN_HOLD_MS after.
  // 0: off.
  void setBaseTurnGate(float degPerSec) { baseTurnGate = degPerSec; }
  // Stop a stream as blocked (see BLOCK_DETECT_MS): lagging the moving plan by over lagDeg with the
  // link nearly still, or off the setpoint by over errorDeg. 0: that check off.
  // And after the setpoint has arrived, or holding, the command pushed toward the goal by over pushDeg
  // with the link standing still (see BLOCK_PUSH_STILL_DEG_PER_SEC).
  void setBlockDetect(float lagDeg, float errorDeg, float pushDeg) {
    blockLagDeg = lagDeg;
    blockErrorDeg = errorDeg;
    blockPushDeg = pushDeg;
  }
  // Its last stream stopped as blocked - until the next stream starts.
  bool isBlocked() const { return blocked; }
  // The gravity torque on this joint now, from the host (CAN_GRAVITY_LOADS): a share of its reference
  // load, positive pulling it toward growing commands. A stream against it lifts, with it lowers, and
  // takes that lead times |load| (see ELBOW_LEAD_LIFT_DEG).
  void setGravityLoad(float load) {
    gravityLoad = load;
    gravityLoadAt = get_absolute_time();
  }
  // A calibration: the last load was for a pose the arm has left (REST_BLOCK_FREE_PLAY_DEG).
  void forgetGravityLoad() { gravityLoad = NAN; }
  // The host's back-off from a block (GRAVITY_FLAG_RETREAT, with each waypoint's load): from its first
  // waypoint the command lets go of what pushed - the lag behind the setpoint, the correction, the
  // leads - the stream starts over from where the link is, and runs with no correction and no leads.
  // Measured live (2026-11-28, the retreat as the same stream): the shoulder reversed with its
  // break-away lead still in (4.5deg the old way, let go of on the way back), its correction wound up
  // to -7.7 behind the backlash as it turned, the command ended ~12deg under the link - friction held
  // it near balance at park until the settle, then the shoulder fell 8deg, the elbow 13 and the wrist 21
  // with it, the tip 8 cm down, and the settles took 9 s to bring it back.
  void setStreamRetreat(bool on) { streamRetreatAsked = on; }
  // The back-off's way for this joint, the host's (GRAVITY_FLAG_RETREAT_GROW): +1 growing angles, -1
  // shrinking, 0 not known (then the way against its last stream's travel). Off the obstacle - the
  // way the block pushed it (the host's yield) or back along the path: the back-off never settles the
  // other way after it ends. Not its waypoints: one behind the link taken as where the link is made the
  // joint limp that way - measured live (2026-11-29, held from below on the way down to park), the
  // command followed the link as the hand and then gravity took it, the elbow unbent 74deg and the wrist
  // 58, and the arm went over the top to the other side.
  void setStreamRetreatWay(int8_t way) { streamRetreatWayAsked = way; }
  void tick();
  void pushTick(float before);
  void restBlockTick();
  void letGo(float pushed);
  void letGoTick();
  void trackRestOffset(int64_t dtUs, float absError);
  void declareBlocked(const char *why, float error, float planSpeed);
  void beginStream(float angle, uint16_t newTimeMS);
  void retreatTick();

  void stop() {
    targetAngle = NAN;
  }

  // Stops control but keeps holding: the PWM output stays at the last commanded position, and
  // physicalAngle keeps describing it, so the next calibration can seed from it with no jump (see
  // isHolding()). For a lost parent while engines stay on - the previous version
  // also cut the output (release()), so every shoulder recalibration dropped a limp elbow and wrist
  // under gravity (confirmed live 2026-10-31: the wrist "lost vertical" in one such cascade).
  void reset() {
    planActive = false;
    planSettling = false;
    planZone = -1;
    targetAngle = NAN;
    fineAnchorPhysical = NAN;
    coarseSince = 0;
    // Must also clear here - setIMUAngle() low-pass filters against a stale imuAngle otherwise.
    imuAngle = NAN;
  }

  // reset() plus cutting the output - only for engines going off, see each module's updateStatusLed().
  void release() {
    reset();
    physicalAngle = NAN;
    outputActive = false;
    // Clearing the software state alone leaves the PWM peripheral outputting whatever duty cycle it
    // was last set to - RP2040 PWM slices hold their last level indefinitely with no software
    // refresh needed, and that keeps driving the servo even through an engines-off period (only the
    // servo's own power rail is cut, not RP2040 logic). Confirmed live (2026-08-26): the servo
    // mechanically snaps to that stale leftover signal the instant power returns - before any
    // calibration/seeding logic even runs - which looked like an uncontrolled jerk toward the old
    // target. Level 0 removes the pulses entirely so there's nothing to snap to; setDegreeDirect()
    // writes a real level again the moment a real, intentional position is next commanded.
    // Not pwm_set_enabled(false) (the first version of this fix): disabling a slice halts its
    // counter with the pin frozen high or low depending on exactly when it stopped (pico-sdk
    // pwm_set_enabled() docs) - at a ~50% duty pulse that's a coin flip on leaving a constant-high
    // line on the servo input. Level 0 is a clean constant low, and only touches this channel.
    pwm_set_chan_level(slice, channel, 0);
  }

  bool isPositioned() const;
  // Actively outputting physicalAngle - the servo is physically there (within backlash/sag).
  bool isHolding() const { return outputActive && !isnan(physicalAngle); }
  // A stream or a planned move running (a settle plan too).
  bool isMoving() const { return streamActive || planActive; }
};