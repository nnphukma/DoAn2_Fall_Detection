#pragma once

#include "mpu6050.h"

enum class SensorState : uint8_t
{
    NOT_INITIALIZED,
    CALIBRATING,
    READY,
    CALIBRATION_FAILED
};

class SensorManager
{
public:
    bool begin();

    bool enableDataReadyInterrupt();

    bool update(Mpu6050Data &data);

    bool isReady() const;
    bool isHardwareInitialized() const;
    SensorState state() const;

    void startCalibration();
    void serviceCalibration(bool dataReady);

private:
    MPU6050 _mpu;
    bool _hardwareInitialized = false;
    SensorState _state = SensorState::NOT_INITIALIZED;
    uint32_t _retryAtMs = 0;
};
