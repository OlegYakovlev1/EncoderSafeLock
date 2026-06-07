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
- Hardware quadrature decoding via the PCNT peripheral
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

### Encoder Decoding (PCNT)

The rotary encoder is decoded entirely in hardware using the ESP32-S3
**PCNT** (Pulse Counter) peripheral:

```text
Encoder pulses (S1/S2)
    ↓
PCNT hardware counter
    ↓
processEncoder() (polled in main loop)
    ↓
Safe Lock Logic
```

A glitch filter suppresses contact bounce, and the hardware counter tracks
position without any interrupts or CPU involvement.

### X1 Decoding Mode

This encoder produces a single pulse on S1 per mechanical detent, so the
PCNT channel is configured for **X1 decoding**:

- Count only the rising edge of S1 (`HOLD` on the falling edge), so the two
  edges of one pulse do not cancel out to zero
- The S2 level selects the direction: high keeps the sign, low inverts it

`ENCODER_COUNTS_PER_DETENT` maps raw counts to digit steps (1 for this
encoder). The main loop reads the counter, derives whole detents from the
delta, and keeps the sub-detent remainder for the next iteration.

### Polling

The counter is read in the main loop with:

```cpp
pcnt_unit_get_count()
```

No ISR or FreeRTOS queue is involved in encoder handling.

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
- Hardware pulse counting with the PCNT peripheral
- Quadrature/X1 decoding and glitch filtering
- PWM generation with LEDC
- Servo motor control
- Buzzer sound generation
- Embedded application architecture
