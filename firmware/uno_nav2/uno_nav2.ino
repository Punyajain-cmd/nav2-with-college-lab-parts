// uno_nav2.ino -- Arduino Uno firmware for the Uno Nav2 robot (L298N, 2 DC motors, 20-slot optical encoders, HC-SR04)
// SPDX-License-Identifier: Apache-2.0
//
// Line protocol @115200 baud, one exchange per ros2_control cycle (50 Hz):
//   PC -> Uno : V,<seq>,<pwmL>,<pwmR>\n      pwm in [-255,255]; sign = direction
//   Uno -> PC : E,<seq>,<ticksL>,<ticksR>,<sonar_mm>,<ms>\n
//               ticks are CUMULATIVE and UNSIGNED (single-channel slot sensors cannot see direction);
//               sonar_mm = 0 means "no echo"; ms = millis() on the Uno.
//   Watchdog  : no valid V line for 300 ms -> motors stop. AVR hardware watchdog (1 s) guards against lock-ups.
#include <avr/wdt.h>

// ---- Pins (MEASURE-ME / check your wiring) ----
const uint8_t ENA = 5, IN1 = 7, IN2 = 8;    // left motor  (ENA must be PWM)
const uint8_t ENB = 6, IN3 = 9, IN4 = 10;   // right motor (ENB must be PWM)
const uint8_t ENC_L = 2, ENC_R = 3;         // encoder D0 outputs -> INT0 / INT1
const uint8_t TRIG = 11, ECHO = 12;         // HC-SR04 (ECHO via pin-change interrupt PCINT4)
const bool INVERT_L = false, INVERT_R = false;  // flip if a wheel spins backwards for positive PWM

const unsigned long CMD_TIMEOUT_MS = 300, PING_PERIOD_MS = 60, ENC_DEBOUNCE_US = 1500;
const unsigned long ECHO_TIMEOUT_US = 25000;  // ~4.3 m

volatile unsigned long ticksL = 0, ticksR = 0, lastL = 0, lastR = 0;
volatile unsigned long echoStart = 0, echoWidth = 0; volatile bool echoDone = false;
unsigned long lastCmd = 0, lastPing = 0; uint16_t sonarMm = 0; bool pingOpen = false;
char buf[40]; uint8_t len = 0;

void isrL() { unsigned long t = micros(); if (t - lastL > ENC_DEBOUNCE_US) { ticksL++; lastL = t; } }
void isrR() { unsigned long t = micros(); if (t - lastR > ENC_DEBOUNCE_US) { ticksR++; lastR = t; } }
ISR(PCINT0_vect) {                       // D12 = PB4
  if (PINB & _BV(PB4)) echoStart = micros();
  else { echoWidth = micros() - echoStart; echoDone = true; }
}

void motor(uint8_t en, uint8_t a, uint8_t b, int pwm, bool inv) {
  if (inv) pwm = -pwm;
  pwm = constrain(pwm, -255, 255);
  digitalWrite(a, pwm > 0); digitalWrite(b, pwm < 0);   // both LOW = coast at 0
  analogWrite(en, abs(pwm));
}
void stopAll() { motor(ENA, IN1, IN2, 0, false); motor(ENB, IN3, IN4, 0, false); }

void setup() {
  MCUSR = 0; wdt_disable();
  Serial.begin(115200);
  uint8_t outs[] = {ENA, IN1, IN2, ENB, IN3, IN4, TRIG};
  for (uint8_t p : outs) pinMode(p, OUTPUT);
  stopAll();
  pinMode(ENC_L, INPUT_PULLUP); pinMode(ENC_R, INPUT_PULLUP); pinMode(ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isrL, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrR, RISING);
  PCICR |= _BV(PCIE0); PCMSK0 |= _BV(PCINT4);
  wdt_enable(WDTO_1S);
}

void sonarTask(unsigned long now) {
  if (echoDone) {
    noInterrupts(); unsigned long w = echoWidth; echoDone = false; interrupts();
    sonarMm = (w > 100 && w < ECHO_TIMEOUT_US) ? (uint16_t)(w * 0.1715) : 0;   // 343 m/s, round trip
    pingOpen = false;
  }
  if (now - lastPing >= PING_PERIOD_MS) {
    if (pingOpen) sonarMm = 0;          // previous ping never returned
    digitalWrite(TRIG, HIGH); delayMicroseconds(10); digitalWrite(TRIG, LOW);
    lastPing = now; pingOpen = true;
  }
}

void handleLine() {
  buf[len] = 0;
  if (buf[0] != 'V' || buf[1] != ',') return;
  long seq; int l, r;
  char *p = buf + 2, *e;
  seq = strtol(p, &e, 10); if (*e != ',') return; p = e + 1;
  l = strtol(p, &e, 10);   if (*e != ',') return; p = e + 1;
  r = strtol(p, &e, 10);
  motor(ENA, IN1, IN2, l, INVERT_L); motor(ENB, IN3, IN4, r, INVERT_R);
  lastCmd = millis();
  noInterrupts(); unsigned long tl = ticksL, tr = ticksR; interrupts();
  Serial.print('E'); Serial.print(','); Serial.print(seq); Serial.print(',');
  Serial.print(tl); Serial.print(','); Serial.print(tr); Serial.print(',');
  Serial.print(sonarMm); Serial.print(','); Serial.println(lastCmd);
}

void loop() {
  wdt_reset();
  unsigned long now = millis();
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (len) handleLine(); len = 0; }
    else if (len < sizeof(buf) - 1) buf[len++] = c; else len = 0;   // overflow: drop line
  }
  if (now - lastCmd > CMD_TIMEOUT_MS) stopAll();
  sonarTask(now);
}
