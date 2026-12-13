// Line follower: Arduino Nano + TB6612FNG (Robo Junkies LF-2 carrier board) + 5 analog IR array
// IR sensors, physical left to right: A0 A1 A2 A3 A4
// D11 = calibrate (3 s spin at 70 PWM)
// D12 = run (base speed 150 PWM)
// Buttons wired between pin and GND (internal pull-up used).
// Kp, Ki, Kd are all 0, so tune them before real use.

// ---------- Pins (LF-2 carrier board) ----------
const int AIN1 = 4, AIN2 = 3, PWMA = 9;     // motor A
const int BIN1 = 6, BIN2 = 7, PWMB = 10;    // motor B
const int STBY = 5;

const int BTN_CAL = 11;
const int BTN_RUN = 12;

const int NUM = 5;
const int sensorPins[NUM] = {A0, A1, A2, A3, A4};   // left to right

// ---------- Settings ----------
const bool LEFT_INVERT      = false;   // flip if a wheel spins the wrong way
const bool RIGHT_INVERT     = false;
const bool SWAP_MOTORS      = false;   // true if motor A is on the RIGHT side of your bot
const bool BLACK_READS_HIGH = true;    // false if black gives a LOWER number

const int CAL_SPEED = 70;              // PWM during calibration
const unsigned long CAL_TIME = 3000;   // ms
const int BASE_SPEED = 150;            // PWM during run
const int LOST_SPEED = 90;             // PWM when searching for a lost line

float Kp = 0.0;
float Ki = 0.0;
float Kd = 0.0;

// ---------- Variables ----------
int minV[NUM], maxV[NUM];
bool calibrated = false;
bool running = false;
float lastError = 0, integral = 0;
int lastDir = 0;                       // -1 line was left, 1 line was right

// ---------- Motors ----------
void motor(int pwm, int in1, int in2, int spd) {
  spd = constrain(spd, -255, 255);
  if (spd > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  }
  else if (spd < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else              { digitalWrite(in1, LOW);  digitalWrite(in2, LOW);  }
  analogWrite(pwm, abs(spd));
}
void motorA(int s) { motor(PWMA, AIN1, AIN2, s); }
void motorB(int s) { motor(PWMB, BIN1, BIN2, s); }

void left(int s) {
  s = LEFT_INVERT ? -s : s;
  if (SWAP_MOTORS) motorB(s); else motorA(s);
}
void right(int s) {
  s = RIGHT_INVERT ? -s : s;
  if (SWAP_MOTORS) motorA(s); else motorB(s);
}
void stopBot() { left(0); right(0); }

// ---------- Calibration ----------
void calibrate() {
  for (int i = 0; i < NUM; i++) { minV[i] = 1023; maxV[i] = 0; }
  unsigned long t = millis();
  left(CAL_SPEED); right(-CAL_SPEED);          // spin in place over the line
  while (millis() - t < CAL_TIME) {
    for (int i = 0; i < NUM; i++) {
      int v = analogRead(sensorPins[i]);
      if (v < minV[i]) minV[i] = v;
      if (v > maxV[i]) maxV[i] = v;
    }
  }
  stopBot();
  calibrated = true;

  Serial.println("Calibration done (min / max):");
  for (int i = 0; i < NUM; i++) {
    Serial.print("A"); Serial.print(i); Serial.print(": ");
    Serial.print(minV[i]); Serial.print(" / "); Serial.println(maxV[i]);
  }
}

// ---------- Line position ----------
// returns -2000..2000 (negative = line on left), or 9999 if line lost
int readLine() {
  long sum = 0, weighted = 0;
  for (int i = 0; i < NUM; i++) {
    int range = maxV[i] - minV[i];
    if (range < 20) range = 20;                // avoid divide by zero
    long v = (long)(analogRead(sensorPins[i]) - minV[i]) * 1000 / range;
    v = constrain(v, 0, 1000);
    if (!BLACK_READS_HIGH) v = 1000 - v;
    sum += v;
    weighted += v * (i - 2) * 1000L;           // weights -2000..2000
  }
  if (sum < 300) return 9999;                  // no sensor sees the line
  return weighted / sum;
}

// ---------- Run ----------
void runStep() {
  int pos = readLine();

  if (pos == 9999) {                           // line lost: spin toward last side
    if (lastDir < 0)      { left(-LOST_SPEED); right(LOST_SPEED); }
    else if (lastDir > 0) { left(LOST_SPEED);  right(-LOST_SPEED); }
    else                  { left(BASE_SPEED);  right(BASE_SPEED); }
    return;
  }

  if (pos < -500)     lastDir = -1;
  else if (pos > 500) lastDir = 1;

  float error = pos;
  integral = constrain(integral + error, -5000, 5000);
  float correction = Kp * error + Ki * integral + Kd * (error - lastError);
  lastError = error;

  // line on the right (positive error) -> left wheel faster
  left(BASE_SPEED + correction);
  right(BASE_SPEED - correction);
}

// ---------- Setup / Loop ----------
void setup() {
  int outs[] = {AIN1, AIN2, PWMA, BIN1, BIN2, PWMB, STBY};
  for (int i = 0; i < 7; i++) pinMode(outs[i], OUTPUT);
  digitalWrite(STBY, HIGH);                    // enable TB6612

  pinMode(BTN_CAL, INPUT_PULLUP);
  pinMode(BTN_RUN, INPUT_PULLUP);

  Serial.begin(9600);
  Serial.println("D11 = calibrate, D12 = run");
}

void loop() {
  if (!running) {
    stopBot();

    if (digitalRead(BTN_CAL) == LOW) {         // calibrate
      delay(300);                              // debounce / hands off
      calibrate();
      while (digitalRead(BTN_CAL) == LOW);
    }

    if (digitalRead(BTN_RUN) == LOW) {         // run
      if (!calibrated) {
        Serial.println("Calibrate first (D11)");
        delay(500);
      } else {
        delay(300);
        lastError = 0; integral = 0; lastDir = 0;
        running = true;
      }
    }
    return;
  }

  // while running, pressing D11 stops the bot
  if (digitalRead(BTN_CAL) == LOW) {
    stopBot();
    running = false;
    delay(300);
    return;
  }

  runStep();
}
