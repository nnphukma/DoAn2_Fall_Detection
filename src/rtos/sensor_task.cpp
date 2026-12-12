#include "task_manager.h"
#include "sensor_manager.h"
#include "ble_data_service.h"
#include "config.h"

extern SensorManager sensorManager;

void sensorTask(void *parameter)
{
    Mpu6050Data sample{};
    FallDetector fallDetector;

    fallDetector.begin();

    for (;;)
    {
        // The finite timeout preserves 100 Hz button debounce/calibration
        // supervision even if the MPU interrupt is temporarily absent.
        const bool dataReady = ulTaskNotifyTake(
            pdTRUE,
            pdMS_TO_TICKS(Config::SENSOR_PERIOD_MS)) > 0;

        // Read buttons: active LOW.
        const bool sosPressed = digitalRead(Config::BTN_SOS_PIN) == LOW;
        const bool cancelPressed = digitalRead(Config::BTN_CANCEL_PIN) == LOW;

        const bool wasSensorReady = sensorManager.isReady();
        sensorManager.serviceCalibration(dataReady);

        if (!wasSensorReady)
        {
            // Do not run the fall-detection algorithm until gyro bias is
            // valid. Button debounce, SOS, and cancellation stay active.
            const FallDetectorResult result = fallDetector.updateButtons(
                sosPressed, cancelPressed, millis());

            digitalWrite(Config::BUZZER_PIN, result.buzzerOn ? HIGH : LOW);
            digitalWrite(Config::FALL_LED_PIN, result.fallLedOn ? HIGH : LOW);

            if (result.event != FallEventType::NONE)
                xQueueSend(getFallEventQueue(), &result, 0);

            continue;
        }

        // The normal sampling pipeline remains interrupt paced at 100 Hz.
        if (!dataReady)
            continue;

        if (!sensorManager.update(sample))
            continue;

        // Run fall detection and button debounce.
        FallDetectorResult result = fallDetector.update(
            sample,
            sosPressed,
            cancelPressed
        );

        // Control local alarm.
        digitalWrite(
            Config::BUZZER_PIN,
            result.buzzerOn ? HIGH : LOW
        );

        digitalWrite(
            Config::FALL_LED_PIN,
            result.fallLedOn ? HIGH : LOW
        );

        // Send events to ProcessingTask.
        if (result.event != FallEventType::NONE)
        {
            xQueueSend(
                getFallEventQueue(),
                &result,
                0
            );
        }

        // Preserve Serial CSV logging when no BLE client is connected.
        if (!Config::SUPPRESS_SERIAL_CSV_DURING_BLE || !bleClientSubscribed())
        {
            xQueueSend(
                getSensorQueue(),
                &sample,
                0
            );
        }

        // Copy telemetry only; never wait for BLE from SensorTask.
        queueBleLogSample(sample, result);
    }
}
