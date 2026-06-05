#include <stdint.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"

constexpr gpio_num_t ENCODER_S1_PIN = GPIO_NUM_16;
constexpr gpio_num_t ENCODER_S2_PIN = GPIO_NUM_17;
constexpr gpio_num_t ENCODER_KEY_PIN = GPIO_NUM_18;

constexpr gpio_num_t BUZZER_PIN = GPIO_NUM_19;
constexpr gpio_num_t SERVO_PIN = GPIO_NUM_20;

constexpr ledc_mode_t LEDC_MODE = LEDC_LOW_SPEED_MODE;

// Servo
constexpr ledc_timer_t SERVO_TIMER = LEDC_TIMER_0;
constexpr ledc_channel_t SERVO_CHANNEL = LEDC_CHANNEL_0;
constexpr ledc_timer_bit_t SERVO_RESOLUTION = LEDC_TIMER_14_BIT;
constexpr uint32_t SERVO_DUTY_MAX = (1UL << 14) - 1;
constexpr uint32_t SERVO_FREQ_HZ = 50;
constexpr uint32_t SERVO_PERIOD_US = 20000;
constexpr uint32_t SERVO_MIN_US = 500;
constexpr uint32_t SERVO_MAX_US = 2500;

// Buzzer
constexpr ledc_timer_t BUZZER_TIMER = LEDC_TIMER_1;
constexpr ledc_channel_t BUZZER_CHANNEL = LEDC_CHANNEL_1;
constexpr ledc_timer_bit_t BUZZER_RESOLUTION = LEDC_TIMER_10_BIT;
constexpr uint32_t BUZZER_DEFAULT_FREQ_HZ = 1000;
constexpr uint32_t BUZZER_DUTY = 512;

constexpr uint32_t BUTTON_DEBOUNCE_MS = 50;
constexpr TickType_t MAIN_DELAY_TICKS = 1;

constexpr uint8_t PIN_CODE[] = {1, 2, 3, 4};
constexpr uint8_t PIN_LENGTH = sizeof(PIN_CODE) / sizeof(PIN_CODE[0]);

constexpr uint8_t MAX_CODE_LENGTH = 8;
constexpr uint8_t MAX_ATTEMPTS = 3;

static const char* TAG = "EncoderSafeLock";

QueueHandle_t encoderRawQueue = nullptr;

uint8_t decoderLastState = 0b11;
int8_t decoderAccumulator = 0;

uint8_t enteredCode[MAX_CODE_LENGTH] = {};
uint8_t enteredLength = 0;
uint8_t currentDigit = 0;

int8_t lastDirection = 0;
uint8_t attemptsUsed = 0;

bool locked = false;
bool unlocked = false;

bool lastButtonReading = true;
bool stableButtonState = true;
uint32_t lastButtonChangeTime = 0;

uint32_t millis()
{
    return xTaskGetTickCount() * portTICK_PERIOD_MS;
}

uint8_t IRAM_ATTR readEncoderState()
{
    const uint8_t s1 = gpio_get_level(ENCODER_S1_PIN);
    const uint8_t s2 = gpio_get_level(ENCODER_S2_PIN);

    return (s1 << 1) | s2;
}

void IRAM_ATTR encoderIsrHandler(void* arg)
{
    const uint8_t state = readEncoderState();

    BaseType_t higherPriorityTaskWoken = pdFALSE;
    xQueueSendFromISR(encoderRawQueue, &state, &higherPriorityTaskWoken);

    if (higherPriorityTaskWoken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

int8_t decodeEncoderState(uint8_t currentState)
{
    static constexpr uint8_t STABLE_STATE = 0b11;

    if (currentState == decoderLastState) {
        return 0;
    }

    if (decoderLastState == 0b11 && currentState == 0b10) {
        decoderAccumulator += 1;
    } else if (decoderLastState == 0b10 && currentState == 0b00) {
        decoderAccumulator += 1;
    } else if (decoderLastState == 0b00 && currentState == 0b01) {
        decoderAccumulator += 1;
    } else if (decoderLastState == 0b01 && currentState == 0b11) {
        decoderAccumulator += 1;
    } else if (decoderLastState == 0b11 && currentState == 0b01) {
        decoderAccumulator -= 1;
    } else if (decoderLastState == 0b01 && currentState == 0b00) {
        decoderAccumulator -= 1;
    } else if (decoderLastState == 0b00 && currentState == 0b10) {
        decoderAccumulator -= 1;
    } else if (decoderLastState == 0b10 && currentState == 0b11) {
        decoderAccumulator -= 1;
    } else {
        decoderAccumulator = 0;
    }

    decoderLastState = currentState;

    if (currentState != STABLE_STATE) {
        return 0;
    }

    int8_t direction = 0;

    if (decoderAccumulator >= 4) {
        direction = 1;
    } else if (decoderAccumulator <= -4) {
        direction = -1;
    }

    decoderAccumulator = 0;
    return direction;
}

uint32_t servoAngleToDuty(uint8_t angle)
{
    const uint32_t pulseUs = SERVO_MIN_US +
        ((SERVO_MAX_US - SERVO_MIN_US) * angle) / 180;

    return (pulseUs * SERVO_DUTY_MAX) / SERVO_PERIOD_US;
}

void setServoAngle(uint8_t angle)
{
    const uint32_t duty = servoAngleToDuty(angle);

    ledc_set_duty(LEDC_MODE, SERVO_CHANNEL, duty);
    ledc_update_duty(LEDC_MODE, SERVO_CHANNEL);
}

void playTone(uint32_t frequency, uint32_t durationMs)
{
    ledc_set_freq(LEDC_MODE, BUZZER_TIMER, frequency);
    ledc_set_duty(LEDC_MODE, BUZZER_CHANNEL, BUZZER_DUTY);
    ledc_update_duty(LEDC_MODE, BUZZER_CHANNEL);

    vTaskDelay(pdMS_TO_TICKS(durationMs));

    ledc_set_duty(LEDC_MODE, BUZZER_CHANNEL, 0);
    ledc_update_duty(LEDC_MODE, BUZZER_CHANNEL);

    vTaskDelay(pdMS_TO_TICKS(50));
}

void playSuccessMelody()
{
    playTone(523, 120);
    playTone(659, 120);
    playTone(784, 200);
}

void playErrorMelody()
{
    playTone(220, 150);
    playTone(196, 150);
}

void playAlarmMelody()
{
    while (true) {
        playTone(880, 150);
        playTone(440, 150);
    }
}

void resetCurrentInput()
{
    enteredLength = 0;
    currentDigit = 0;
    lastDirection = 0;

    printf("\nRESET. New attempt: 0");
    fflush(stdout);
}

bool isCodeCorrect()
{
    if (enteredLength != PIN_LENGTH) {
        return false;
    }

    for (uint8_t i = 0; i < PIN_LENGTH; i++) {
        if (enteredCode[i] != PIN_CODE[i]) {
            return false;
        }
    }

    return true;
}

void lockSystem()
{
    locked = true;

    printf("\nAttempts exhausted. ALARM!\n");
    fflush(stdout);

    playAlarmMelody();
}

void registerFailedAttempt()
{
    attemptsUsed++;

    printf("\nWrong attempt %u/%u\n", attemptsUsed, MAX_ATTEMPTS);
    fflush(stdout);

    playErrorMelody();

    if (attemptsUsed >= MAX_ATTEMPTS) {
        lockSystem();
    }

    resetCurrentInput();
}

void unlockSafe()
{
    unlocked = true;

    printf("\nCorrect code. Safe unlocked!\n");
    fflush(stdout);

    playSuccessMelody();
    setServoAngle(90);
}

void checkEnteredCode()
{
    if (isCodeCorrect()) {
        unlockSafe();
    } else {
        registerFailedAttempt();
    }
}

void confirmCurrentDigit()
{
    if (enteredLength >= MAX_CODE_LENGTH) {
        registerFailedAttempt();
        return;
    }

    enteredCode[enteredLength] = currentDigit;
    enteredLength++;

    printf(" ");

    if (enteredLength >= PIN_LENGTH) {
        checkEnteredCode();
        return;
    }

    currentDigit = 0;
    printf("%u", currentDigit);
    fflush(stdout);
}

void handleEncoderStep(int8_t direction)
{
    if (locked || unlocked || direction == 0) {
        return;
    }

    if (lastDirection == 0) {
        lastDirection = direction;
        currentDigit = (currentDigit + 1) % 10;

        printf("\b%u", currentDigit);
        fflush(stdout);
        return;
    }

    if (direction == lastDirection) {
        currentDigit = (currentDigit + 1) % 10;

        printf("\b%u", currentDigit);
        fflush(stdout);
        return;
    }

    lastDirection = direction;
    confirmCurrentDigit();
}

void handleButton()
{
    if (locked || unlocked) {
        return;
    }

    const bool reading = gpio_get_level(ENCODER_KEY_PIN);

    if (reading != lastButtonReading) {
        lastButtonChangeTime = millis();
        lastButtonReading = reading;
    }

    if ((millis() - lastButtonChangeTime) < BUTTON_DEBOUNCE_MS) {
        return;
    }

    if (reading != stableButtonState) {
        stableButtonState = reading;

        if (stableButtonState == false) {
            attemptsUsed++;

            printf("\nReset attempt %u/%u\n", attemptsUsed, MAX_ATTEMPTS);
            fflush(stdout);

            if (attemptsUsed >= MAX_ATTEMPTS) {
                lockSystem();
            }

            resetCurrentInput();
        }
    }
}

void processEncoderQueue()
{
    uint8_t rawState = 0;

    while (xQueueReceive(encoderRawQueue, &rawState, 0) == pdTRUE) {
        const int8_t direction = decodeEncoderState(rawState);

        if (direction != 0) {
            handleEncoderStep(direction);
        }
    }
}

void initGpio()
{
    gpio_config_t inputConfig = {};
    inputConfig.pin_bit_mask =
        (1ULL << ENCODER_S1_PIN) |
        (1ULL << ENCODER_S2_PIN) |
        (1ULL << ENCODER_KEY_PIN);
    inputConfig.mode = GPIO_MODE_INPUT;
    inputConfig.pull_up_en = GPIO_PULLUP_ENABLE;
    inputConfig.pull_down_en = GPIO_PULLDOWN_DISABLE;
    inputConfig.intr_type = GPIO_INTR_DISABLE;

    gpio_config(&inputConfig);

    decoderLastState = readEncoderState();

    gpio_set_intr_type(ENCODER_S1_PIN, GPIO_INTR_ANYEDGE);
    gpio_set_intr_type(ENCODER_S2_PIN, GPIO_INTR_ANYEDGE);

    gpio_install_isr_service(0);

    gpio_isr_handler_add(ENCODER_S1_PIN, encoderIsrHandler, nullptr);
    gpio_isr_handler_add(ENCODER_S2_PIN, encoderIsrHandler, nullptr);
}

void initServo()
{
    ledc_timer_config_t timerConfig = {};
    timerConfig.speed_mode = LEDC_MODE;
    timerConfig.timer_num = SERVO_TIMER;
    timerConfig.duty_resolution = SERVO_RESOLUTION;
    timerConfig.freq_hz = SERVO_FREQ_HZ;
    timerConfig.clk_cfg = LEDC_AUTO_CLK;
    timerConfig.deconfigure = false;

    ledc_timer_config(&timerConfig);

    ledc_channel_config_t channelConfig = {};
    channelConfig.gpio_num = SERVO_PIN;
    channelConfig.speed_mode = LEDC_MODE;
    channelConfig.channel = SERVO_CHANNEL;
    channelConfig.intr_type = LEDC_INTR_DISABLE;
    channelConfig.timer_sel = SERVO_TIMER;
    channelConfig.duty = 0;
    channelConfig.hpoint = 0;
    channelConfig.sleep_mode = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD;
    channelConfig.flags.output_invert = 0;

    ledc_channel_config(&channelConfig);

    setServoAngle(0);
}

void initBuzzer()
{
    ledc_timer_config_t timerConfig = {};
    timerConfig.speed_mode = LEDC_MODE;
    timerConfig.timer_num = BUZZER_TIMER;
    timerConfig.duty_resolution = BUZZER_RESOLUTION;
    timerConfig.freq_hz = BUZZER_DEFAULT_FREQ_HZ;
    timerConfig.clk_cfg = LEDC_AUTO_CLK;
    timerConfig.deconfigure = false;

    ledc_timer_config(&timerConfig);

    ledc_channel_config_t channelConfig = {};
    channelConfig.gpio_num = BUZZER_PIN;
    channelConfig.speed_mode = LEDC_MODE;
    channelConfig.channel = BUZZER_CHANNEL;
    channelConfig.intr_type = LEDC_INTR_DISABLE;
    channelConfig.timer_sel = BUZZER_TIMER;
    channelConfig.duty = 0;
    channelConfig.hpoint = 0;
    channelConfig.sleep_mode = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD;
    channelConfig.flags.output_invert = 0;

    ledc_channel_config(&channelConfig);
}

extern "C" void app_main()
{
    encoderRawQueue = xQueueCreate(32, sizeof(uint8_t));

    if (encoderRawQueue == nullptr) {
        ESP_LOGE(TAG, "Failed to create encoder queue");
        return;
    }

    initGpio();
    initServo();
    initBuzzer();

    ESP_LOGI(TAG, "EncoderSafeLock started");
    ESP_LOGI(TAG, "PIN length: %u digits", PIN_LENGTH);
    ESP_LOGI(TAG, "Max attempts: %u", MAX_ATTEMPTS);

    printf("\nEnter code: 0");
    fflush(stdout);

    while (true) {
        processEncoderQueue();
        handleButton();

        vTaskDelay(MAIN_DELAY_TICKS);
    }
}