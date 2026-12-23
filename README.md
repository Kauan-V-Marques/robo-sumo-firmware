# Mini sumo robot firmware

[![CI](https://github.com/Kauan-V-Marques/robo-sumo-firmware/actions/workflows/ci.yml/badge.svg)](https://github.com/Kauan-V-Marques/robo-sumo-firmware/actions/workflows/ci.yml)

C++ firmware for an autonomous mini sumo robot, for Arduino Uno and ESP32 (PlatformIO).
The strategy is a state machine with no Arduino dependency, so it is tested on a PC, including
in a simulated ring.

```mermaid
stateDiagram-v2
    [*] --> Stopped
    Stopped --> Countdown: start signal
    Countdown --> Search: 5 s
    Search --> Attack: opponent seen
    Attack --> Search: opponent lost
    Search --> Reverse: white line
    Attack --> Reverse: white line
    Reverse --> Turn: 180 ms
    Turn --> Search: 130 ms
```

A low start signal stops the motors from any state.

## What the simulator taught

The first version searched with a spin of fixed length. In 200 simulated rounds it reached a still
opponent only 169 times: the spin was close to a whole turn, so the robot kept driving over the same
path. Two changes fixed it:

1. The spin time is pseudo-random (16-bit xorshift), so the path never closes into a loop.
2. After escaping the edge, the robot crosses the ring instead of spinning beside the line.

It then reached the opponent in at least 195 of 200 rounds at each of nine top speeds from 0.6 to
1.0 m/s, standing in for a low or full battery. CI checks three of them.

The model is simple: differential drive with motor lag, no slipping and an opponent that does not
push back. It validates the logic, not a real fight. **This firmware has not been tuned on a physical
robot**, so the times and speeds in `Config` are starting points.

## Safety

- Motors stay off if the robot is switched on with the start signal already high.
- The start input uses an external pull-down, so a disconnected module means "stop".
- The white line outranks everything else, including an attack in progress.

## Run it

```bash
pip install platformio
pio test -e native            # tests on the PC (needs g++)
pio run -e uno -t upload      # or -e esp32dev
```

## Wiring

| Signal | Uno | ESP32 |
|---|---|---|
| Start module | 2 | 34 |
| Line sensors, left / right (analog) | A0 / A1 | 32 / 33 |
| Opponent, left / centre / right (active low) | 4 / 7 / 8 | 25 / 26 / 27 |
| Left motor PWM / IN1 / IN2 | 5 / 9 / 10 | 18 / 19 / 21 |
| Right motor PWM / IN1 / IN2 | 6 / 11 / 12 | 5 / 22 / 23 |

Drivers with a PWM pin and two direction pins (TB6612FNG style) fit this pinout. ESP32 inputs take
3.3 V at most. Calibrate `LINE_THRESHOLD` in `src/main.cpp` for your ring.

License: MIT.
