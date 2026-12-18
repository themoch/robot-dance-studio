/*
  Robot Dance Studio  -  Arduino Uno + PCA9685 (12 servos, 2 robots with 6 motors each)

  Install once: Arduino IDE > Tools > Manage Libraries > "Adafruit PWM Servo Driver Library"
  Board: Arduino Uno.  Upload, then close the Serial Monitor before using the app.

  WIRING
    PCA9685 VCC -> Uno 5V      PCA9685 GND -> Uno GND
    PCA9685 SDA -> Uno A4      PCA9685 SCL -> Uno A5
    5V 10A supply + -> PCA9685 V+ screw terminal, supply - -> PCA9685 GND terminal
    1000uF capacitor across the V+ / GND terminal (long leg / stripe side: stripe = minus!)
    Never power the servos from the Uno's 5V pin.

  CHANNELS (same as the app)
    Robot A: 0 head turn, 1 left shoulder, 2 left elbow, 3 right shoulder, 4 right elbow,
             5 waist turn (MG996R)
    Robot B: 6..11, same order.  Channels 12-15 are not used.

  COMMANDS (115200 baud, one per line)
    P a0 a1 ... a11   move every joint toward these angles (0-180, -1 = leave it alone)
    S ch angle        move one joint
    H                 go to home pose
    R                 relax: turn every servo off
    ?                 answers READY
*/
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pca(0x40);

const uint8_t N = 12;

// true = big MG996R servo. Change these if you wire the big servos somewhere else.
const bool BIG[N]     = {0, 0, 0, 0, 0, 1,    0, 0, 0, 0, 0, 1};
const uint8_t HOME[N] = {90, 30, 90, 30, 90, 90,   90, 30, 90, 30, 90, 90};
// Safety limits so a joint can never be told to crash into the robot's body.
const uint8_t LO[N]   = {40, 0, 30, 0, 30, 50,     40, 0, 30, 0, 30, 50};
const uint8_t HI[N]   = {140, 180, 170, 180, 170, 130,  140, 180, 170, 180, 170, 130};

const int US_MIN = 500;    // pulse for 0 degrees. If a servo buzzes at an end, try 600 / 2400.
const int US_MAX = 2500;   // pulse for 180 degrees

const uint8_t MAX_BIG_MOVING = 2;  // power safety: at most 2 MG996R move at the same moment
const float STEP_SMALL = 6.0;      // degrees per 20 ms tick for MG90S (300 deg/s)
const float STEP_BIG   = 4.0;      // degrees per 20 ms tick for MG996R (200 deg/s)

float cur[N];
int16_t tgt[N];
bool on[N];

char buf[128];
uint8_t len = 0;

void writeServo(uint8_t i, float deg) {
  int us = US_MIN + (int)((US_MAX - US_MIN) * deg / 180.0);
  pca.writeMicroseconds(i, us);
}

void setTarget(uint8_t i, int a) {
  if (i >= N) return;
  tgt[i] = constrain(a, LO[i], HI[i]);
  on[i] = true;
}

void relaxAll() {
  for (uint8_t i = 0; i < N; i++) {
    on[i] = false;
    pca.setPWM(i, 0, 4096);  // full off: the servo goes limp
  }
}

void handle(char *s) {
  char *tok = strtok(s, " ,");
  if (!tok) return;
  char cmd = toupper(tok[0]);
  if (cmd == 'P') {
    for (uint8_t i = 0; i < N; i++) {
      tok = strtok(NULL, " ,");
      if (!tok) break;
      int a = atoi(tok);
      if (a >= 0) setTarget(i, a);
    }
  } else if (cmd == 'S') {
    char *c = strtok(NULL, " ,");
    char *a = strtok(NULL, " ,");
    if (c && a) setTarget(atoi(c), atoi(a));
  } else if (cmd == 'H') {
    for (uint8_t i = 0; i < N; i++) setTarget(i, HOME[i]);
  } else if (cmd == 'R') {
    relaxAll();
  } else if (cmd == '?') {
    Serial.println(F("READY"));
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (len) { buf[len] = 0; handle(buf); len = 0; }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
}

// Every 20 ms: slide each joint a little toward its target.
// Big servos take turns when too many want to move, so the power supply is never overloaded.
void update() {
  static uint8_t startAt = 0;
  uint8_t bigMoving = 0;
  for (uint8_t k = 0; k < N; k++) {
    uint8_t i = (startAt + k) % N;
    readSerial();  // keep the small Uno input buffer from overflowing
    if (!on[i]) continue;
    float d = tgt[i] - cur[i];
    if (fabs(d) < 0.5) {
      if (cur[i] != tgt[i]) { cur[i] = tgt[i]; writeServo(i, cur[i]); }
      continue;
    }
    if (BIG[i]) {
      if (bigMoving >= MAX_BIG_MOVING) continue;  // wait for a turn
      bigMoving++;
    }
    float st = BIG[i] ? STEP_BIG : STEP_SMALL;
    cur[i] += constrain(d, -st, st);
    writeServo(i, cur[i]);
  }
  startAt = (startAt + 1) % N;
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(50);
  Wire.setClock(400000);
  delay(10);
  // Wake servos one at a time: switching all 16 on at once causes a big power spike.
  for (uint8_t i = 0; i < N; i++) {
    cur[i] = HOME[i];
    tgt[i] = HOME[i];
    on[i] = true;
    writeServo(i, HOME[i]);
    delay(BIG[i] ? 150 : 60);
  }
  Serial.println(F("READY"));
}

void loop() {
  static unsigned long last = 0;
  readSerial();
  if (millis() - last >= 20) {
    last = millis();
    update();
  }
}
