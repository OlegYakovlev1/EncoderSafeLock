#include <stdint.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/pulse_cnt.h"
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

// This encoder yields 1 PCNT count per mechanical detent (measured).
// Tune this if one detent != one digit step.
constexpr int ENCODER_COUNTS_PER_DETENT = 1;

constexpr uint8_t PIN_CODE[] = {1, 2, 3, 4};
constexpr uint8_t PIN_LENGTH = sizeof(PIN_CODE) / sizeof(PIN_CODE[0]);

constexpr uint8_t MAX_CODE_LENGTH = 8;
constexpr uint8_t MAX_ATTEMPTS = 3;

static const char* TAG = "EncoderSafeLock";

pcnt_unit_handle_t pcnt_unit = NULL;
pcnt_channel_handle_t pcnt_channel_0 = NULL;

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
int last_position = 0;

uint32_t millis()
{
    return xTaskGetTickCount() * portTICK_PERIOD_MS;
}

void setup_encoder_pcnt() {
    pcnt_unit_config_t unit_config = {};
    unit_config.high_limit = 10000;
    unit_config.low_limit = -10000;
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &pcnt_unit));

    // X1 decoding: one pulse on S1 per detent, direction from the S2 level.
    pcnt_chan_config_t chan_config_0 = {
        .edge_gpio_num = ENCODER_S1_PIN,
        .level_gpio_num = ENCODER_S2_PIN,
        .flags = {},
    };
    ESP_ERROR_CHECK(pcnt_new_channel(pcnt_unit, &chan_config_0, &pcnt_channel_0));

    // Count only the rising edge of S1 (HOLD on the falling edge) so the two
    // edges of one pulse do not cancel out to zero.
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(pcnt_channel_0,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE,   // rising edge
        PCNT_CHANNEL_EDGE_ACTION_HOLD        // falling edge: ignore
    ));

    // S2 level decides the sign: high -> keep (+), low -> invert (-).
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(pcnt_channel_0,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
        PCNT_CHANNEL_LEVEL_ACTION_INVERSE
    ));

    // PCNT does not enable internal pull-ups; keep the old GPIO_PULLUP behaviour.
    gpio_set_pull_mode(ENCODER_S1_PIN, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(ENCODER_S2_PIN, GPIO_PULLUP_ONLY);

    pcnt_glitch_filter_config_t filter_config = {
        .max_glitch_ns = 1000,
    };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(pcnt_unit, &filter_config));
    ESP_ERROR_CHECK(pcnt_unit_enable(pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_start(pcnt_unit));
    ESP_LOGI("ENCODER", "PCNT X1 Mode Initialized");
}

// Forward declaration — defined further below.
void handleEncoderStep(int8_t direction);

void processEncoder()
{
    int position = 0;
    ESP_ERROR_CHECK(pcnt_unit_get_count(pcnt_unit, &position));

    const int delta = position - last_position;
    const int detents = delta / ENCODER_COUNTS_PER_DETENT;

    if (detents == 0) {
        // Less than a full detent so far — keep the remainder in last_position.
        return;
    }

    // Consume whole detents, leave the sub-detent remainder for next time.
    last_position += detents * ENCODER_COUNTS_PER_DETENT;

    const int8_t direction = (detents > 0) ? 1 : -1;
    const int steps = (detents > 0) ? detents : -detents;

    for (int i = 0; i < steps; i++) {
        handleEncoderStep(direction);
    }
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

void initButton()
{
    gpio_config_t inputConfig = {};
    inputConfig.pin_bit_mask = (1ULL << ENCODER_KEY_PIN);
    inputConfig.mode = GPIO_MODE_INPUT;
    inputConfig.pull_up_en = GPIO_PULLUP_ENABLE;
    inputConfig.pull_down_en = GPIO_PULLDOWN_DISABLE;
    inputConfig.intr_type = GPIO_INTR_DISABLE;

    gpio_config(&inputConfig);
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
    initButton();
    setup_encoder_pcnt();
    initServo();
    initBuzzer();

    ESP_LOGI(TAG, "EncoderSafeLock started");
    ESP_LOGI(TAG, "PIN length: %u digits", PIN_LENGTH);
    ESP_LOGI(TAG, "Max attempts: %u", MAX_ATTEMPTS);

    printf("\nEnter code: 0");
    fflush(stdout);

    while (true) {
        processEncoder();
        handleButton();

        vTaskDelay(MAIN_DELAY_TICKS);
    }
}