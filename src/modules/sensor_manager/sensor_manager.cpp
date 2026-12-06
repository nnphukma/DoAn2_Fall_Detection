#include "sensor_manager.h"
#include "config.h"

#include <Wire.h>

bool SensorManager::begin()
{
    // Configure MPU6050 INT pin.
    pinMode(Config::MPU_INT_PIN, INPUT);

    // Initialize I2C.
    Wire.begin(
        Config::MPU_SDA_PIN,
        Config::MPU_SCL_PIN
    );

    Wire.setClock(Config::I2C_CLOCK_HZ);

    // Register setup and WHO_AM_I validation only. Calibration belongs to
    // SensorTask, after BLE and the other services are available.
    _hardwareInitialized = _mpu.begin();
    _state = SensorState::NOT_INITIALIZED;
    return _hardwareInitialized;
}

bool SensorManager::enableDataReadyInterrupt()
{
    if (!_hardwareInitialized)
        return false;

    return _mpu.enableDataReadyInterrupt();
}

bool SensorManager::update(Mpu6050Data &data)
{
    if (_state != SensorState::READY)
        return false;

    return _mpu.readSensor(data);
}

bool SensorManager::isReady() const
{
    return _state == SensorState::READY;
}

bool SensorManager::isHardwareInitialized() const
{
    return _hardwareInitialized;
}

SensorState SensorManager::state() const
{
    return _state;
}

void SensorManager::startCalibration()
{
    if (!_hardwareInitialized)
        return;

    _mpu.startGyroscopeCalibration();
    _state = SensorState::CALIBRATING;
}

void SensorManager::serviceCalibration(bool dataReady)
{
    if (!_hardwareInitialized)
        return;

    const uint32_t now = millis();
    if (_state == SensorState::NOT_INITIALIZED ||
        (_state == SensorState::CALIBRATION_FAILED &&
         static_cast<int32_t>(now - _retryAtMs) >= 0))
    {
        startCalibration();
    }

    if (_state != SensorState::CALIBRATING || !dataReady)
        return;

    bool complete = false;
    const bool valid = _mpu.calibrateGyroscopeStep(complete);
    if (!complete)
        return;

    if (valid)
    {
        _state = SensorState::READY;
    }
    else
    {
        _state = SensorState::CALIBRATION_FAILED;
        _retryAtMs = now + 1000;
    }
}
