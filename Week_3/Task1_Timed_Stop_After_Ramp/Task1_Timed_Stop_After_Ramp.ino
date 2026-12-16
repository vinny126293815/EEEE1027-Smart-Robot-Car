#include <LiquidCrystal.h>
#include <avr/interrupt.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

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
// BLACK = LOW, WHITE = HIGH
const int SENSOR_1_BLACK = LOW;

// RIGHT COMMERCIAL
// BLACK = HIGH, WHITE = LOW
const int SENSOR_2_BLACK = HIGH;

const bool SENSOR_1_IS_LEFT = true;
const bool MOTOR_A_IS_LEFT = false;

const bool MOTOR_TEST = false;

// =====================================
// MOTOR SPEEDS
// =====================================
const int STRAIGHT_SPEED = 170;
const int TURN_SPEED = 230;
const int RECOVERY_SPEED = 210;

const unsigned long PWM_PERIOD_US = 4000UL;

// =====================================
// GROUP E40 TIMED STOP SETTINGS
// =====================================
// WEEK 3 TASK 1: Place the robot ON THE TRACK AFTER THE RAMP
// before powering/resetting it. The encoder count resets in
// setup(), so the 400 cm measurement starts from that location.
// This sketch does not detect the ramp using an MPU-6050.

// 400 CM = 4 METRES, TRAVELLED AFTER THE RAMP
const float STOP_DISTANCE_M = 4.0;

// EVEN GROUP = 3 SECONDS
const unsigned long STOP_DURATION_MS = 3000UL;

bool timedStopDone = false;
bool timedStopActive = false;

unsigned long pauseStart = 0;
unsigned long resumeTime = 0;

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
// DISTANCE CALCULATION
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

// Brief grace period after timed stop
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

  // MOTOR A DIRECTIONS
  digitalWrite(IN1, speedA > 0 ? HIGH : LOW);
  digitalWrite(IN2, speedA < 0 ? HIGH : LOW);

  // MOTOR B DIRECTIONS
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
// ORIGINAL LCD STATUS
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

  lcd.print("L:");
  lcd.print(leftBlack ? "B" : "W");

  lcd.print(" R:");
  lcd.print(rightBlack ? "B" : "W");

  lcd.print(" ");
  lcd.print(action);

  printTimeDistance(millis() - startTime);
}

// =====================================
// NEW: GROUP E40 TIMED STOP
// =====================================
void beginTimedStop() {

  // Immediately stop both motors
  stopMotors();

  timedStopActive = true;

  pauseStart = millis();

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("STOPPED 3 SEC");

  printTimeDistance(millis() - startTime);

  lastLCD = millis();
}

void updateTimedStop() {

  // Keep motors stopped
  stopMotors();

  unsigned long now = millis();

  unsigned long pauseElapsed =
    now - pauseStart;

  // Update LCD during the stop
  if (now - lastLCD >= 200) {

    lastLCD = now;

    printTimeDistance(now - startTime);
  }

  // Resume after exactly 3 seconds
  if (pauseElapsed >= STOP_DURATION_MS) {

    timedStopActive = false;

    // Prevent another timed stop
    timedStopDone = true;

    resumeTime = now;

    // Preserve original recovery timing
    if (lostSince != 0) {
      lostSince += pauseElapsed;
    }

    lcd.clear();

    lastLCD = now - 300;
  }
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

  // Never restart until reset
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

  // LCD BACKLIGHT
  pinMode(10, OUTPUT);
  digitalWrite(10, HIGH);

  lcd.begin(16, 2);
  lcd.clear();

  lcd.print("E40: AFTER RAMP");

  lcd.setCursor(0, 1);
  lcd.print("400CM STOP 3S");

  delay(2000);

  // ZERO DISTANCE AT START POSITION AFTER THE RAMP
  // (Robot must already be placed after the ramp.)
  noInterrupts();

  pulses1 = 0;
  pulses2 = 0;

  interrupts();

  timedStopDone = false;
  timedStopActive = false;

  lcd.clear();

  startTime = millis();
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

      displayStatus(false, false, "TEST L");
    }
    else if (elapsed < 3000) {

      turnRight();

      displayStatus(false, false, "TEST R");
    }
    else {

      finishRun("MOTOR TEST DONE");
    }

    return;
  }

  // =====================================
  // ORIGINAL 60 SECOND SAFETY LIMIT
  // =====================================
  if (elapsed >= TEST_TIME_MS) {

    finishRun("TIME LIMIT");

    return;
  }

  // =====================================
  // KEEP STOPPED FOR 3 SECONDS
  // =====================================
  if (timedStopActive) {

    updateTimedStop();

    return;
  }

  // =====================================
  // STOP ONCE AFTER TRAVELLING 400 CM FROM POST-RAMP START
  // =====================================
  if (!timedStopDone &&
      getDistanceMetres() >= STOP_DISTANCE_M) {

    beginTimedStop();

    return;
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
  // FINISH LINE DETECTION
  // =====================================
  // Only detect finish after the timed stop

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

    action = "FORWARD";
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

    action = "RIGHT";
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

      action = "CHECK";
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

        action = "SEARCH L";
      }
      else {

        searchRight();

        action = "SEARCH R";
      }
    }
  }

  displayStatus(leftBlack, rightBlack, action);
}