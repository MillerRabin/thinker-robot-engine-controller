#include "armPart.h"
#include "../tuning/tuning.h"

ArmPart::ArmPart(const uint canRxPin, const uint canTxPin)
    : bus(canRxPin, canTxPin, this, canCallback) {
  auto status = bus.begin();
  if (status != CAN_SUCCESS) {
    printf("Can error %d\n", status);
  }
}

int ArmPart::updateQuaternion(Quaternion quat) {
  uint64_t data = quat.serialize();
  uint8_t id = getQuaternionMessageId();
  if (id == 0)
    return -1;
  bus.send(id, data);
  return 0;
}

int ArmPart::updateGyroscope(Gyroscope gyro) {
  uint64_t data = gyro.serialize();
  uint8_t id = getGyroscopeMessageId();
  if (id == 0)
    return -1;
  bus.send(id, data);
  return 0;
}

int ArmPart::updateAccelerometer(Accelerometer acc) {
  uint64_t data = acc.serialize();
  uint8_t id = getAccelerometerMessageId();
  if (id == 0)
    return -1;
  bus.send(id, data);
  return 0;
}

int ArmPart::updateAccuracy(Accuracy acc) {
  uint64_t data = acc.serialize();
  uint8_t id = getAccuracyMessageId();
  if (id == 0)
    return -1;
  bus.send(id, data);
  return 0;
}

int ArmPart::updateHeight(uint32_t height, uint16_t temperature) {
  uint64_t data = (uint64_t)temperature << 32 | (uint64_t)height;
  uint8_t id = getHeightMessageId();
  if (id == 0)
    return -1;
  bus.send(id, data);
  return 0;
}

static uint64_t packHomeAngle(float degrees) {
  if (isnan(degrees)) {
    return STATUS_HOME_NONE;
  }
  long centi = lroundf(degrees * 100.0f);
  return (uint64_t)(centi < 0 ? 0 : (centi > STATUS_HOME_NONE - 1 ? STATUS_HOME_NONE - 1 : centi));
}

void ArmPart::setHomeAngles(float first, float second) {
  statuses = (statuses & 0xFFFFFFFFull) | packHomeAngle(first) << STATUS_HOME_SHIFT_FIRST |
             packHomeAngle(second) << STATUS_HOME_SHIFT_SECOND;
}

int ArmPart::updateStatuses() {
  uint8_t id = getStatusesMessageId();
  if (id == 0)
    return -1;
  bus.send(id, statuses);
  return 0;
}

int ArmPart::updateRange(float longRange, float shortRange) {
  MeasureRange mRange;
  mRange.set(longRange, shortRange);
  uint64_t data = mRange.serialize();
  uint8_t id = getRangeMessageId();
  if (id == 0)
    return -1;
  bus.send(id, data);
  return 0;
}

void ArmPart::canCallback(void *pArmPart, can2040_msg frame) {
  uint32_t ident = frame.id;
  ArmPart *armPart = (ArmPart *)pArmPart;
  armPart->platform.dispatchMessage(frame);
  armPart->busReceiveCallback(frame);
}

void ArmPart::setPositionStatus(bool value) {
  if (value) {
    statuses |= ARM_POSITION_OK;
  } else {
    statuses &= ~ARM_POSITION_OK;
  }
}

bool ArmPart::getPositionStatus() { return (statuses & ARM_POSITION_OK) != 0; }

void ArmPart::setEngineTaskStatus(bool value) {
  if (value) {
    statuses |= ARM_ENGINE_OK;
  } else {
    statuses &= ~ARM_ENGINE_OK;
  }
}

void ArmPart::setBusReceivingTaskStatus(bool value) {
  if (value) {
    statuses |= BUS_RECEIVING_OK;
  } else {
    statuses &= ~BUS_RECEIVING_OK;
  }
}

void ArmPart::setYCalibrating(bool value) {
  if (value) {
    statuses |= ARM_Y_CALIBRATING;
  } else {
    statuses &= ~ARM_Y_CALIBRATING;
  }
}

void ArmPart::setZCalibrating(bool value) {
  if (value) {
    statuses |= ARM_Z_CALIBRATING;
  } else {
    statuses &= ~ARM_Z_CALIBRATING;
  }
}

void ArmPart::setXCalibrating(bool value) {
  if (value) {
    statuses |= ARM_X_CALIBRATING;
  } else {
    statuses &= ~ARM_X_CALIBRATING;
  }
}

void ArmPart::replyTune(uint8_t joint, uint8_t param, bool set, float value) {
  if (set) {
    LogQueue::Log("tune: joint %u parameter %u set to %.4f\n", joint, param, value);
  }
  const uint32_t id = getTunedMessageId();
  if (id != 0) {
    bus.send(id, encodeTuned(joint, param, value));
  }
}

void ArmPart::publishPair(uint32_t id, float a, float b) {
  uint8_t data[8];
  memcpy(data, &a, sizeof(float));
  memcpy(data + 4, &b, sizeof(float));
  uint64_t out;
  memcpy(&out, data, sizeof(out));
  bus.send(id, out);
}

void ArmPart::publishSettleSpeed(float degPerSec) {
  const uint32_t id = getSettleSpeedMessageId();
  const bool moving = degPerSec != 0.0f && !isnan(degPerSec);
  if (id == 0 || (!moving && !settleSpeedSent)) {
    return;
  }
  const float value = moving ? degPerSec : 0.0f;
  uint64_t data = 0;
  memcpy(&data, &value, sizeof(float));
  bus.send(id, data);
  settleSpeedSent = moving;
}

void ArmPart::setStreamWaiting(bool value) {
  if (value) {
    statuses |= ARM_STREAM_WAITING;
  } else {
    statuses &= ~ARM_STREAM_WAITING;
  }
}

void ArmPart::setIMURecovering(bool value) {
  if (value) {
    statuses |= ARM_IMU_RECOVERING;
  } else {
    statuses &= ~ARM_IMU_RECOVERING;
  }
}

void ArmPart::setBlocked(bool value) {
  if (value) {
    statuses |= ARM_BLOCKED;
  } else {
    statuses &= ~ARM_BLOCKED;
  }
}

void ArmPart::setSettling(bool value) {
  if (value) {
    statuses |= ARM_SETTLING;
  } else {
    statuses &= ~ARM_SETTLING;
  }
}

void ArmPart::setArmCalibrated(bool value) {
  if (value) {
    statuses |= ARM_CALIBRATED;
  } else {
    statuses &= ~ARM_CALIBRATED;
  }
}

void ArmPart::setUseIMUStatus(uint8_t mode) {
  statuses &= ~(uint64_t)(ARM_USE_IMU_ENABLED | ARM_USE_IMU_AUTO);
  if (mode == USE_IMU_USE || mode == USE_IMU_AUTO) {
    statuses |= ARM_USE_IMU_ENABLED;
  }
  if (mode == USE_IMU_AUTO) {
    statuses |= ARM_USE_IMU_AUTO;
  }
}

void ArmPart::setUpgrading(bool value) {
  if (value) {
    statuses |= ARM_UPGRADING;
  } else {
    statuses &= ~ARM_UPGRADING;
  }
}

int ArmPart::sendFirmwareUpgradeMessage() {
  uint8_t id = getFirmwareUpgradeMessageId();
  if (id == 0)
    return -1;
  bus.send(id, 0);
  return 0;
}

float ArmPart::NormalizeAngle(float angle) {
  if (angle <= 0 && angle >= -90) {
    return angle;
  }
  angle = fmodf(angle, 360.0f);
  if (angle < 0)
    angle += 360.0f;
  return angle;
}

bool ArmPart::Equals(float a, float b, float threshold) {
  return (fabs(a - b) < threshold);
}

void ArmPart::setOffsetZYX(const float angleX, const float angleY,
                           const float angleZ, const Quaternion &imu) {
  
  Vector3 la = getIMUAngles(angleX, angleY, angleZ);
  Quaternion qx = Quaternion::AngleAxis(la.x * DEG_TO_RAD, 1.0f, 0.0f, 0.0f);
  Quaternion qy = Quaternion::AngleAxis(la.y * DEG_TO_RAD, 0.0f, 1.0f, 0.0f);
  Quaternion qz = Quaternion::AngleAxis(la.z * DEG_TO_RAD, 0.0f, 0.0f, 1.0f);
  Quaternion qm = qz * qy * qx;
  this->offset = qm * imu.invert(); 
}

void ArmPart::setOffsetYZX(const float angleX, const float angleY,
                           const float angleZ, const Quaternion &imu) {
  Vector3 la = getIMUAngles(angleX, angleY, angleZ);
  Quaternion qx = Quaternion::AngleAxis(la.x * DEG_TO_RAD, 1.0f, 0.0f, 0.0f);
  Quaternion qy = Quaternion::AngleAxis(la.y * DEG_TO_RAD, 0.0f, 1.0f, 0.0f);
  Quaternion qz = Quaternion::AngleAxis(la.z * DEG_TO_RAD, 0.0f, 0.0f, 1.0f);
  Quaternion qm = qy * qz * qx;
  this->offset = qm * imu.invert();
}