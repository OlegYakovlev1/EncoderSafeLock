# EncoderSafeLock

ESP32-S3 safe lock simulation controlled by a rotary encoder.

The user enters a PIN code by rotating the encoder. Each digit is incremented by rotating in one direction. Changing the rotation direction confirms the current digit and starts entering the next one.

The system limits the number of attempts, supports reset via the encoder push button, plays sound notifications through a buzzer, and unlocks a servo-operated lock when the correct code is entered.

## Features

- Rotary encoder PIN entry
- Up to 8 PIN digits supported
- Direction change confirms current digit
- Encoder button resets the current attempt
- Maximum of 3 attempts
- Success melody on correct PIN
- Error melody on incorrect PIN
- Alarm melody after all attempts are exhausted
- Servo lock control
- Interrupt-driven encoder handling
- Queue-based communication between ISR and application logic
- Console logging with backspace (`\b`) formatting

## Hardware

### Controller

- ESP32-S3

### Input

- Rotary Encoder
- S1 (CLK)
- S2 (DT)
- KEY (Push Button)

### Output

- Servo Motor (SG90)
- Passive Buzzer

## PIN Entry Logic

### Entering a Digit

Rotating the encoder in one direction increments the current digit:

```text
0 → 1 → 2 → 3 → ... → 9 → 0
```

### Confirming a Digit

Changing the rotation direction confirms the current digit and starts entering the next digit.

Example:

```text
Rotate CW 3 steps
Current digit = 3

Rotate CCW
Digit 3 confirmed
Next digit starts at 0
```

### Reset

Pressing the encoder button:

- Clears the current code
- Starts a new attempt
- Counts as one attempt

### Attempts

Maximum attempts:

```text
3
```

After the third failed attempt:

- Alarm melody is played
- System becomes permanently locked until reboot

## Correct PIN

The default PIN is:

```cpp
constexpr uint8_t PIN_CODE[] = {1, 2, 3, 4};
```

When entered correctly:

- Success melody is played
- Servo rotates to unlock position
- Safe is unlocked

## Software Architecture

### Interrupt Service Routine (ISR)

The encoder ISR is intentionally minimal:

- Reads current encoder state
- Pushes state into a FreeRTOS queue
- Returns immediately

```text
Encoder ISR
    ↓
Queue
    ↓
Decoder
    ↓
Safe Lock Logic
```

### Encoder Decoding

The rotary encoder is decoded outside the ISR using:

- State transitions
- Direction detection
- Full detent validation

This approach:

- Avoids missing steps
- Minimizes ISR execution time
- Improves system responsiveness

### FreeRTOS Queue

Encoder state changes are transferred using:

```cpp
xQueueSendFromISR()
```

and processed in the main application loop.

## Console Output Example

```text
Enter code: 0
1
2
3
4

Correct code. Safe unlocked!
```

### Failed Attempt

```text
Wrong attempt 1/3
RESET. New attempt: 0
```

### Lockout

```text
Wrong attempt 3/3
Attempts exhausted. ALARM!
```

## Learning Objectives

This project demonstrates:

- Rotary encoder handling
- GPIO interrupts
- FreeRTOS queues
- PWM generation with LEDC
- Servo motor control
- Buzzer sound generation
- State machine design
- Embedded application architecture
- Safe communication between ISR and tasks
