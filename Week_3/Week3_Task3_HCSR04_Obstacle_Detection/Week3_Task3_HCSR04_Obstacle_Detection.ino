#include <LiquidCrystal.h>
#include <avr/interrupt.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// =====================================
// ULTRASONIC SENSOR HC-SR04
// =====================================
const int TRIG = 0;
const int ECHO = 1;

const float OBSTACLE_DISTANCE_CM = 15.0;
const float CLEAR_DISTANCE_CM = 20.0;

const unsigned long PING_INTERVAL_MS = 65;
const unsigned long ECHO_TIMEOUT_US = 30000UL;

float obstacleDistance = 0;

bool obstacleBlocked = false;
bool ultrasonicValid = false;

unsigned long lastPing = 0;
unsigned long pingStartUS = 0;

volatile bool waitingEcho = false;
volatile bool echoStarted = false;
volatile bool echoReady = false;

volatile unsigned long echoRiseUS = 0;
volatile unsigned long echoDuration = 0;

// =====================================
// ORIGINAL MOTOR CONNECTIONS
// =====================================
const int ENA = 2;
const int ENB = 11;

const int IN1 = A1;
const int IN2 = A2;
const int IN3 = A3;
const int IN4 = A4;

// =====================================
// IR SENSORS
// =====================================
const int SENSOR_1 = 12;
const int SENSOR_2 = 3;

// LEFT VEROBOARD
const int SENSOR_1_BLACK = LOW;

// RIGHT COMMERCIAL
const int SENSOR_2_BLACK = HIGH;

const bool SENSOR_1_IS_LEFT = true;
const bool MOTOR_A_IS_LEFT = false;

const bool MOTOR_TEST = false;

// =====================================
// ORIGINAL MOTOR SPEEDS
// =====================================
const int STRAIGHT_SPEED = 170;
const int TURN_SPEED = 230;
const int RECOVERY_SPEED = 210;

const unsigned long PWM_PERIOD_US = 4000UL;

// =====================================
// GROUP E40 TIMED STOP
// =====================================
const float STOP_DISTANCE_M = 4.0;
const unsigned long STOP_DURATION_MS = 3000UL;

bool timedStopDone = false;
bool timedStopActive = false;
bool timedResumePending = false;

unsigned long pauseStart = 0;
unsigned long resumeTime = 0;

// Preserve recovery timing during stops
bool holdActive = false;
unsigned long holdSince = 0;

// =====================================
// WHEEL ENCODERS
// =====================================
const int ENCODER_1 = 13;
const int ENCODER_2 = A5;

const float WHEEL_DIAMETER_CM = 6.5;
const float PULSES_PER_REV = 20.0;

volatile unsigned long pulses1 = 0;
volatile unsigned long pulses2 = 0;

volatile uint8_t previousEnc1 = 0;
volatile uint8_t previousEnc2 = 0;

// D13 ENCODER INTERRUPT
ISR(PCINT0_vect) {

  uint8_t current = (PINB & _BV(PB5)) != 0;

  if (current && !previousEnc1) {
    pulses1++;
  }

  previousEnc1 = current;
}

// A5 ENCODER INTERRUPT
ISR(PCINT1_vect) {

  uint8_t current = (PINC & _BV(PC5)) != 0;

  if (current && !previousEnc2) {
    pulses2++;
  }

  previousEnc2 = current;
}

// =====================================
// ULTRASONIC ECHO INTERRUPT
// =====================================
ISR(PCINT2_vect) {

  if (!waitingEcho) {
    return;
  }

  unsigned long now = micros();

  if (digitalRead(ECHO) == HIGH) {

    echoRiseUS = now;
    echoStarted = true;
  }
  else if (echoStarted) {

    echoDuration = now - echoRiseUS;

    echoReady = true;
    waitingEcho = false;
    echoStarted = false;
  }
}

// =====================================
// SETUP ULTRASONIC SENSOR
// =====================================
void setupUltrasonic() {

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  digitalWrite(TRIG, LOW);

  noInterrupts();

  // Enable pin change interrupt on ECHO
  PCMSK2 |= _BV(ECHO);

  PCIFR = _BV(PCIF2);

  PCICR |= _BV(PCIE2);

  interrupts();
}

// =====================================
// NON-BLOCKING ULTRASONIC MEASUREMENT
// =====================================
void updateUltrasonic() {

  unsigned long now = millis();
  unsigned long nowUS = micros();

  unsigned long duration = 0;

  bool received = false;
  bool timedOut = false;
  bool busy = false;

  noInterrupts();

  if (echoReady) {

    duration = echoDuration;

    echoReady = false;
    received = true;
  }
  else if (waitingEcho &&
           nowUS - pingStartUS >= ECHO_TIMEOUT_US) {

    waitingEcho = false;
    echoStarted = false;

    timedOut = true;
  }

  busy = waitingEcho;

  interrupts();

  // Process valid measurement
  if (received) {

    if (duration >= 100 &&
        duration <= 25000UL) {

      obstacleDistance =
        duration * 0.0343 / 2.0;

      ultrasonicValid = true;

      // Stop at 15 cm or closer
      if (obstacleDistance <= OBSTACLE_DISTANCE_CM) {

        obstacleBlocked = true;
      }

      // Resume at 20 cm or further
      else if (obstacleDistance >= CLEAR_DISTANCE_CM) {

        obstacleBlocked = false;
      }
    }
    else {

      ultrasonicValid = false;
    }
  }

  // No echo received
  if (timedOut) {

    ultrasonicValid = false;

    // Retain previous obstacle state
  }

  // Send another ultrasonic pulse
  if (!busy &&
      now - lastPing >= PING_INTERVAL_MS) {

    lastPing = now;

    digitalWrite(TRIG, LOW);
    delayMicroseconds(2);

    noInterrupts();

    echoStarted = false;
    echoReady = false;
    waitingEcho = true;

    pingStartUS = micros();

    interrupts();

    digitalWrite(TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG, LOW);
  }
}

// =====================================
// SETUP ENCODERS
// =====================================
void setupEncoders() {

  pinMode(ENCODER_1, INPUT_PULLUP);
  pinMode(ENCODER_2, INPUT_PULLUP);

  noInterrupts();

  previousEnc1 = (PINB & _BV(PB5)) != 0;
  previousEnc2 = (PINC & _BV(PC5)) != 0;

  PCMSK0 |= _BV(PCINT5);
  PCMSK1 |= _BV(PCINT13);

  PCICR |= _BV(PCIE0) | _BV(PCIE1);

  interrupts();
}

// =====================================
// DISTANCE IN METRES
// =====================================
float getDistanceMetres() {

  unsigned long count1;
  unsigned long count2;

  noInterrupts();

  count1 = pulses1;
  count2 = pulses2;

  interrupts();

  float averagePulses =
    (count1 + (float)count2) / 2.0;

  float circumference =
    PI * WHEEL_DIAMETER_CM;

  float distanceCM =
    (averagePulses / PULSES_PER_REV)
    * circumference;

  return distanceCM / 100.0;
}

// =====================================
// FINISH SETTINGS
// =====================================
const unsigned long FINISH_ARM_MS = 20000;
const unsigned long TEST_TIME_MS = 60000UL;

const unsigned long FINISH_GRACE_MS = 500;

// =====================================
// VARIABLES
// =====================================
unsigned long startTime = 0;
unsigned long lastLCD = 0;
unsigned long lostSince = 0;

int lastSeenSide = 1;

// =====================================
// ORIGINAL WORKING MOTOR CONTROL
// =====================================
void driveMotors(int leftSpeed, int rightSpeed) {

  int speedA = MOTOR_A_IS_LEFT
               ? leftSpeed : rightSpeed;

  int speedB = MOTOR_A_IS_LEFT
               ? rightSpeed : leftSpeed;

  speedA = constrain(speedA, -255, 255);
  speedB = constrain(speedB, -255, 255);

  digitalWrite(IN1, speedA > 0 ? HIGH : LOW);
  digitalWrite(IN2, speedA < 0 ? HIGH : LOW);

  digitalWrite(IN3, speedB < 0 ? HIGH : LOW);
  digitalWrite(IN4, speedB > 0 ? HIGH : LOW);

  // ENA D2 SOFTWARE PWM
  unsigned long phase =
    micros() % PWM_PERIOD_US;

  unsigned long dutyA =
    (unsigned long)abs(speedA)
    * PWM_PERIOD_US / 255UL;

  digitalWrite(
    ENA,
    (speedA != 0 && phase < dutyA)
      ? HIGH : LOW
  );

  // ENB D11 HARDWARE PWM
  analogWrite(ENB, abs(speedB));
}

void stopMotors() {

  digitalWrite(ENA, LOW);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// =====================================
// ORIGINAL MOVEMENT FUNCTIONS
// =====================================
void forward() {
  driveMotors(STRAIGHT_SPEED, STRAIGHT_SPEED);
}

void turnLeft() {
  driveMotors(0, TURN_SPEED);
}

void turnRight() {
  driveMotors(TURN_SPEED, 0);
}

void searchLeft() {
  driveMotors(-RECOVERY_SPEED, RECOVERY_SPEED);
}

void searchRight() {
  driveMotors(RECOVERY_SPEED, -RECOVERY_SPEED);
}

// =====================================
// LCD TIME AND DISTANCE
// =====================================
void printTimeDistance(unsigned long elapsedMS) {

  float distanceM = getDistanceMetres();
  float timeS = elapsedMS / 1000.0;

  lcd.setCursor(0, 1);
  lcd.print("                ");
  lcd.setCursor(0, 1);

  lcd.print("D:");
  lcd.print(distanceM, 2);

  lcd.print("m T:");
  lcd.print(timeS, 1);
  lcd.print("s");
}

// =====================================
// LCD NORMAL STATUS
// =====================================
void displayStatus(
  bool leftBlack,
  bool rightBlack,
  const char* action
) {

  if (millis() - lastLCD < 300) {
    return;
  }

  lastLCD = millis();

  lcd.setCursor(0, 0);
  lcd.print("                ");
  lcd.setCursor(0, 0);

  lcd.print(leftBlack ? "B" : "W");
  lcd.print(rightBlack ? "B" : "W");

  lcd.print(" ");
  lcd.print(action);

  lcd.print(" U:");

  if (ultrasonicValid) {

    lcd.print(obstacleDistance, 0);
    lcd.print("cm");
  }
  else {

    lcd.print("--");
  }

  printTimeDistance(millis() - startTime);
}

// =====================================
// LCD DURING STOPS
// =====================================
void displayStop() {

  if (millis() - lastLCD < 200) {
    return;
  }

  lastLCD = millis();

  lcd.setCursor(0, 0);
  lcd.print("                ");
  lcd.setCursor(0, 0);

  if (obstacleBlocked) {

    lcd.print("OBSTACLE ");

    if (ultrasonicValid) {

      lcd.print(obstacleDistance, 0);
      lcd.print("cm");
    }
    else {

      lcd.print("--");
    }
  }
  else if (timedStopActive) {

    lcd.print("STOPPED 3 SEC");
  }

  printTimeDistance(millis() - startTime);
}

// =====================================
// STOP PERMANENTLY
// =====================================
void finishRun(const char* message) {

  stopMotors();

  unsigned long finalTime =
    millis() - startTime;

  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print(message);

  printTimeDistance(finalTime);

  while (true) {
    delay(1000);
  }
}

// =====================================
// SETUP
// =====================================
void setup() {

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(SENSOR_1, INPUT);
  pinMode(SENSOR_2, INPUT);

  stopMotors();

  setupEncoders();

  setupUltrasonic();

  // LCD BACKLIGHT
  pinMode(10, OUTPUT);
  digitalWrite(10, HIGH);

  lcd.begin(16, 2);
  lcd.clear();

  lcd.print("GROUP E40");

  lcd.setCursor(0, 1);
  lcd.print("ULTRASONIC READY");

  delay(2000);

  noInterrupts();

  pulses1 = 0;
  pulses2 = 0;

  interrupts();

  lcd.clear();

  startTime = millis();

  lastPing = millis() - PING_INTERVAL_MS;
}

// =====================================
// MAIN LOOP
// =====================================
void loop() {

  unsigned long now = millis();
  unsigned long elapsed = now - startTime;

  // ORIGINAL MOTOR TEST
  if (MOTOR_TEST) {

    if (elapsed < 1500) {

      turnLeft();
      displayStatus(false, false, "TESTL");
    }
    else if (elapsed < 3000) {

      turnRight();
      displayStatus(false, false, "TESTR");
    }
    else {

      finishRun("MOTOR TEST DONE");
    }

    return;
  }

  // ORIGINAL 60 SECOND SAFETY LIMIT
  if (elapsed >= TEST_TIME_MS) {

    finishRun("TIME LIMIT");
    return;
  }

  // =====================================
  // UPDATE ULTRASONIC SENSOR
  // =====================================
  updateUltrasonic();

  now = millis();

  // =====================================
  // GROUP E40: STOP AT 400 CM
  // =====================================
  if (!timedStopDone &&
      !timedStopActive &&
      getDistanceMetres() >= STOP_DISTANCE_M) {

    stopMotors();

    timedStopActive = true;
    pauseStart = now;
  }

  // Finish the 3-second timed stop
  if (timedStopActive &&
      now - pauseStart >= STOP_DURATION_MS) {

    timedStopActive = false;
    timedStopDone = true;
    timedResumePending = true;
  }

  // =====================================
  // STOP FOR OBSTACLE OR TIMED STOP
  // =====================================
  if (obstacleBlocked || timedStopActive) {

    stopMotors();

    if (!holdActive) {

      holdActive = true;
      holdSince = now;

      lastLCD = now - 300;
    }

    displayStop();

    return;
  }

  // =====================================
  // RESUME ORIGINAL LINE FOLLOWING
  // =====================================
  if (holdActive) {

    if (lostSince != 0) {

      lostSince += now - holdSince;
    }

    holdActive = false;

    lastLCD = now - 300;
  }

  if (timedResumePending) {

    resumeTime = now;
    timedResumePending = false;
  }

  // =====================================
  // ORIGINAL IR SENSOR READINGS
  // =====================================
  bool sensor1Black =
    digitalRead(SENSOR_1) == SENSOR_1_BLACK;

  bool sensor2Black =
    digitalRead(SENSOR_2) == SENSOR_2_BLACK;

  bool leftBlack = SENSOR_1_IS_LEFT
                   ? sensor1Black : sensor2Black;

  bool rightBlack = SENSOR_1_IS_LEFT
                    ? sensor2Black : sensor1Black;

  // =====================================
  // ORIGINAL FINISH DETECTION
  // =====================================
  if (timedStopDone &&
      now - resumeTime >= FINISH_GRACE_MS &&
      leftBlack && rightBlack &&
      elapsed >= FINISH_ARM_MS) {

    finishRun("TRACK FINISHED!");

    return;
  }

  // =====================================
  // ORIGINAL LINE FOLLOWING
  // =====================================
  const char* action = "";

  // BOTH BLACK - FORWARD
  if (leftBlack && rightBlack) {

    lostSince = 0;

    forward();

    action = "FWD";
  }

  // LEFT BLACK - TURN LEFT
  else if (leftBlack && !rightBlack) {

    lostSince = 0;

    lastSeenSide = -1;

    turnLeft();

    action = "LEFT";
  }

  // RIGHT BLACK - TURN RIGHT
  else if (!leftBlack && rightBlack) {

    lostSince = 0;

    lastSeenSide = 1;

    turnRight();

    action = "RGHT";
  }

  // BOTH WHITE - ORIGINAL RECOVERY
  else {

    if (lostSince == 0) {

      lostSince = now;
    }

    unsigned long lostTime =
      now - lostSince;

    if (lostTime < 150) {

      forward();

      action = "CHK";
    }
    else {

      int searchDirection;

      if (lostTime < 1000) {

        searchDirection = lastSeenSide;
      }
      else if (lostTime < 2800) {

        searchDirection = -lastSeenSide;
      }
      else {

        unsigned long phase =
          (lostTime - 2800) % 3600UL;

        searchDirection =
          (phase < 1800)
          ? lastSeenSide
          : -lastSeenSide;
      }

      if (searchDirection < 0) {

        searchLeft();

        action = "SR-L";
      }
      else {

        searchRight();

        action = "SR-R";
      }
    }
  }

  displayStatus(leftBlack, rightBlack, action);
}