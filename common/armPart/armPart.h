#pragma once

#include "../armPlatform/armPlatform.h"
#include "../bus/bus.h"
#include "../config/config.h"
#include "../flashSettings/flashSettings.h"
#include "../imuBase/imuBase.h"
#include "../servo/servo.h"
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"

struct __attribute__((packed, aligned(4))) EEPROMPositionData
    : public FlashSettingsData {
  uint64_t homeData;

  EEPROMPositionData()
      : FlashSettingsData(sizeof(homeData), HOME_POSITIONS_EEPROM_OFFSET) {}

  void set(const Quaternion &q) { homeData = q.serialize(); }

  uint8_t *getBuffer() override {
    return reinterpret_cast<uint8_t *>(&homeData);
  }

  const uint8_t *getBuffer() const override {
    return reinterpret_cast<const uint8_t *>(&homeData);
  }
};

class ArmPart {
private:
  Bus bus;
  static void canCallback(void *pArmPart, can2040_msg frame);
  volatile uint64_t statuses = 0;
  bool settleSpeedSent = false;

protected:
  constexpr static TickType_t taskInterval =
      pdMS_TO_TICKS(ENGINE_TASK_LOOP_TIMEOUT_US / 1000);
  virtual void busReceiveCallback(can2040_msg frame) {};
  int updateQuaternion(Quaternion quat);
  int updateAccelerometer(Accelerometer acc);
  int updateGyroscope(Gyroscope gyro);
  int updateAccuracy(Accuracy acc);
  int updateHeight(uint32_t height, uint16_t temperature);  
  Quaternion offset;

public:
  ArmPlatform platform;
  void setPositionStatus(bool value);
  bool getPositionStatus();
  void setEngineTaskStatus(bool value);
  void setBusReceivingTaskStatus(bool value);
  void setYCalibrating(bool value);
  void setZCalibrating(bool value);
  void setXCalibrating(bool value);
  void setArmCalibrated(bool value);
  void setStreamWaiting(bool value);
  // Answers a CAN_TUNE request (see common/tuning/tuning.h): value NaN = no such parameter here.
  void replyTune(uint8_t joint, uint8_t param, bool set, float value);
  // The settling joint's command speed for its child (see SETTLE_SPEED_STALE_MS): every call while
  // it's not 0, then one 0. Every engine tick.
  void publishSettleSpeed(float degPerSec);
  // Two floats in one frame on the bus.
  void publishPair(uint32_t id, float a, float b);
  void setSettling(bool value);
  void setIMURecovering(bool value);
  void setBlocked(bool value);
  void setUpgrading(bool value);
  void setUseIMUStatus(uint8_t mode);
  void setOffsetZYX(const float angleX, const float angleY, const float angleZ,
                    const Quaternion &imu);
  void setOffsetYZX(const float angleX, const float angleY, const float angleZ,
                    const Quaternion &imu);
  virtual uint32_t getQuaternionMessageId() { return 0; };
  virtual uint32_t getAccelerometerMessageId() { return 0; };
  virtual uint32_t getGyroscopeMessageId() { return 0; };
  virtual uint32_t getAccuracyMessageId() { return 0; };
  virtual uint32_t getHeightMessageId() { return 0; };
  virtual uint32_t getRangeMessageId() { return 0; };
  virtual uint32_t getStatusesMessageId() { return 0; };
  virtual uint32_t getTunedMessageId() { return 0; };
  virtual uint32_t getSettleSpeedMessageId() { return 0; };
  virtual uint32_t getFirmwareUpgradeMessageId() { return 0; };
  virtual int updateQuaternion(IMUBase *position) { return 0; };
  virtual int updateAccelerometer(IMUBase *position) { return 0; };
  virtual int updateGyroscope(IMUBase *position) { return 0; };
  virtual int updateAccuracy(IMUBase *position) { return 0; };
  virtual int updateHeight(IMUBase *position) { return 0; };
  virtual int updateRange(float longRange, float shortRange);
  virtual int sendFirmwareUpgradeMessage();
  virtual int updateStatuses();
  // Publishes the joint's calibrated home commands with the statuses - see STATUS_HOME_SHIFT_FIRST.
  void setHomeAngles(float first, float second);
  virtual Vector3 getIMUAngles(float physicalX, float physicalY, float physicalZ) { return Vector3{0, 0, 0}; };
  virtual Vector3 getIMUAngles() { return Vector3{0, 0, 0}; };
  virtual Vector3 getPhysicalAngles( Vector3& imuAngles) { return Vector3{0, 0, 0}; };
  virtual void onIMUReset() {};
  static float NormalizeAngle(float angle);
  static bool Equals(float a, float b, float threshold);
  ArmPart(const uint canRxPin, const uint canTxPin);
};