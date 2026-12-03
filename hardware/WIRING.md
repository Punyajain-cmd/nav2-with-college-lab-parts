# Wiring

Pins match `firmware/uno_nav2/uno_nav2.ino`. If you move a wire, change the constants at the top of the sketch and this table in the same commit.

| Uno pin | Connects to | Note |
|---|---|---|
| D5 PWM | L298N ENA | Jumper removed |
| D7, D8 | L298N IN1, IN2 | Left motor direction |
| D6 PWM | L298N ENB | Jumper removed |
| D9, D10 | L298N IN3, IN4 | Right motor direction |
| D2 INT0 | Left encoder output | 5 V and GND to the sensor; rising edge, 1.5 ms debounce |
| D3 INT1 | Right encoder output | Same |
| D11 | HC-SR04 TRIG | 10 µs pulse, about every 60 ms |
| D12 | HC-SR04 ECHO | Pin-change interrupt. 25 ms timeout (~4.3 m) |
| GND | L298N GND and battery negative | **Common ground is mandatory** |
| USB | Laptop | Powers the Uno and carries the V/E lines at 115200 |

Motor power comes from the battery into the L298N screw terminals (typically 6–7.4 V for TT motors). Do not tie the module's onboard 5 V regulator back to the Uno 5 V pin while USB is connected.

Positive PWM is "forward" after `INVERT_L` / `INVERT_R`. Smoke-test with the wheels off the ground: send `V,1,120,120` from a serial monitor. Both wheels should spin forward for at most 300 ms (command watchdog) and the Uno should answer:

```
E,<seq>,<ticksL>,<ticksR>,<sonar_mm>,<ms>
```

`sonar_mm` of 0 means no echo, not a contact at the bumper. Turning a wheel by hand must increase that wheel's tick count, in either direction — the sensor cannot see the sign. Sign is inferred on the laptop; see `docs/TECHNICAL.md`.

```
  laptop USB                         battery
     |                                  |
   [Uno] --PWM/IN--> [L298N] <--VMOT----+
     |  D2/D3            |  |
     |  D11/D12          M1 M2
     +---- [encoders]    |  |
     +---- [HC-SR04]    wheels
     |
     GND --------------- L298N GND ------ battery −
```
