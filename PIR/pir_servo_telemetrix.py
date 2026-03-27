#!/usr/bin/env python3
“””
PIR + Servo on Single Arduino via Telemetrix
SeamlessTrack-PX4.2

Hardware (1台のArduino Uno):
D2  <- PIR SB612B OUT
D9  <- Pan servo signal
D10 <- Tilt servo signal
GND, 5V as usual

Telemetrix4Arduino.ino をそのまま使用 (無改造)

Usage (standalone test):
python3 pir_servo_telemetrix.py
“””

import time
from telemetrix import telemetrix

# ———————————————————————–

# Pin assignments

# ———————————————————————–

PIR_PIN  = 2    # PIR OUT -> D2 (digital input)
PAN_PIN  = 9    # Pan  servo -> D9
TILT_PIN = 10   # Tilt servo -> D10

# ———————————————————————–

# Debounce & timing  (replaces Arduino-side debounce of pir_sensor_px.ino)

# ———————————————————————–

DEBOUNCE_S = 0.05       # 50ms debounce (same as ino)

# ———————————————————————–

# State (shared between callback and main loop)

# ———————————————————————–

class PIRState:
def **init**(self):
self.detected        = False
self.last_change_t   = 0.0
self.detect_start_t  = 0.0
self.detection_count = 0
self.total_dur_s     = 0.0

```
def on_change(self, value: int):
    """Called from Telemetrix callback. value: 1=HIGH, 0=LOW"""
    now = time.monotonic()
    if (now - self.last_change_t) < DEBOUNCE_S:
        return  # debounce: ignore rapid transitions
    self.last_change_t = now

    if value == 1 and not self.detected:
        self.detected = True
        self.detect_start_t = now
        self.detection_count += 1
        ts = time.strftime('%H:%M:%S')
        print(f'[{ts}] \U0001F534 DETECTED  (#{self.detection_count})')

    elif value == 0 and self.detected:
        self.detected = False
        duration = now - self.detect_start_t
        self.total_dur_s += duration
        ts = time.strftime('%H:%M:%S')
        print(f'[{ts}] \u26AA CLEARED   (duration: {duration:.2f}s)')
```

pir = PIRState()

# ———————————————————————–

# Telemetrix callback for digital input

# Signature: callback(data)

# data[0] = pin_mode (cb_type: digital=2)

# data[1] = pin number

# data[2] = value (0 or 1)

# data[3] = timestamp (raw)

# ———————————————————————–

def pir_callback(data):
pin   = data[1]
value = data[2]
pir.on_change(value)

# ———————————————————————–

# Main

# ———————————————————————–

def main():
print(‘Connecting to Arduino (Telemetrix)…’)
board = telemetrix.Telemetrix()
print(‘Connected.\n’)

```
# ---- Setup PIR pin as digital input with callback ----
# INPUT_PULLUP is safer for most boards; PIR OUT is active-HIGH so
# use INPUT (no pull-up) to avoid masking the HIGH signal
board.set_pin_mode_digital_input(PIR_PIN, pir_callback)
print(f'PIR sensor registered on D{PIR_PIN}')

# ---- Setup servos ----
board.set_pin_mode_servo(PAN_PIN,  min_pulse=500, max_pulse=2500)
board.set_pin_mode_servo(TILT_PIN, min_pulse=500, max_pulse=2500)
print(f'Servos registered: pan=D{PAN_PIN}, tilt=D{TILT_PIN}')

# Move servos to neutral position
board.servo_write(PAN_PIN,  90)
board.servo_write(TILT_PIN, 90)
print('Servos at neutral (90 deg)\n')

# SB612B warm-up notice
print('Waiting for PIR warm-up (~30s recommended for SB612B)...')
print('=' * 60)
print('PIR + Servo unified test — Press Ctrl+C to stop')
print('=' * 60)
print()

# ---- Demo loop: sweep servo when PIR is active ----
pan_angle = 90
direction = 1

try:
    while True:
        if pir.detected:
            # Sweep pan servo while detection is active
            pan_angle += direction * 2
            if pan_angle >= 130:
                direction = -1
            elif pan_angle <= 50:
                direction = 1
            board.servo_write(PAN_PIN, pan_angle)

        else:
            # Return to neutral when cleared
            if pan_angle != 90:
                board.servo_write(PAN_PIN, 90)
                pan_angle = 90
                direction = 1

        time.sleep(0.05)   # 20Hz update

except KeyboardInterrupt:
    print('\n')
    print('=' * 60)
    print('SUMMARY')
    print('=' * 60)
    print(f'  Detection count:   {pir.detection_count}')
    print(f'  Total detect time: {pir.total_dur_s:.2f} seconds')
    print('=' * 60)

finally:
    board.servo_write(PAN_PIN,  90)
    board.servo_write(TILT_PIN, 90)
    board.shutdown()
    print('Board disconnected.')
```

if **name** == ‘**main**’:
main()
