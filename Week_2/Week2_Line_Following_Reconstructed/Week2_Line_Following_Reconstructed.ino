// RECONSTRUCTED AFTER THE LAB: based on the saved mixed-sensor sketch
// and the group member's confirmed Week 2 demonstration behaviour.
// Not the original unsaved file; physical re-test required.
#include <LiquidCrystal.h>
#include <avr/interrupt.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// =====================================
// MOTOR CONNECTIONS - UNCHANGED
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
const int SENSOR_1 = 12;  // LEFT - VEROBOARD
const int SENSOR_2 = 3;   // RIGHT - VEROBOARD

// INDIVIDUAL SENSOR POLARITIES
const int SENSOR_1_BLACK = LOW;
const int SENSOR_2_BLACK = LOW;

// YOUR WORKING SETTINGS
const bool SENSOR_1_IS_LEFT = true;
const bool MOTOR_A_IS_LEFT = false;

const bool MOTOR_TEST = false;

// ORIGINAL WORKING SPEEDS
const int STRAIGHT_SPEED = 185;
const int TURN_SPEED = 230;
const int RECOVERY_SPEED = 210;

// D2 SOFTWARE PWM
const unsigned long PWM_PERIOD_US = 4000UL;

// =====================================
// WHEEL ENCODERS
// =====================================
const int ENCODER_1 = 13;
const int ENCODER_2 = A5;

// ESTIMATES - CALIBRATE THESE
const float WHEEL_DIAMETER_CM = 6.5;
const float PULSES_PER_REV = 20.0;

volatile unsigned long pulses1 = 0;
volatile unsigned long pulses2 = 0;

volatile uint8_t previousEnc1 = 0;
volatile uint8_t previousEnc2 = 0;

// D13 encoder interrupt
ISR(PCINT0_vect) {
  uint8_t current = (PINB & _BV(PB5)) != 0;

  if (current && !previousEnc1) {
    pulses1++;
  }

  previousEnc1 = current;
}

// A5 encoder interrupt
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

// DISTANCE IN METRES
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

// Do not detect finish during first 20s
const unsigned long FINISH_ARM_MS = 20000;
const unsigned long FINISH_CONFIRM_MS = 250UL;

// Maximum running time
const unsigned long TEST_TIME_MS = 60000UL;

// =====================================
// VARIABLES
// =====================================
unsigned long startTime = 0;
unsigned long lastLCD = 0;
unsigned long lostSince = 0;
unsigned long finishBlackSince = 0;
bool finishBlackActive = false;

// Last detected line direction
// -1 = LEFT, +1 = RIGHT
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

// ORIGINAL MOVEMENT FUNCTIONS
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
// STOP PERMANENTLY
// =====================================
void finishRun(const char* message) {

  // STOP MOTOR POWER IMMEDIATELY
  stopMotors();

  unsigned long finalTime =
    millis() - startTime;

  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print(message);

  printTimeDistance(finalTime);

  // NEVER RESTART UNTIL RESET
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

  // SET UP BOTH ENCODERS
  setupEncoders();

  // LCD BACKLIGHT
  pinMode(10, OUTPUT);
  digitalWrite(10, HIGH);

  lcd.begin(16, 2);
  lcd.clear();

  lcd.print("LINE FOLLOWER");
  lcd.setCursor(0, 1);
  lcd.print("FINISH READY");

  delay(2000);

  // RESET ENCODER COUNTS
  noInterrupts();
  pulses1 = 0;
  pulses2 = 0;
  interrupts();

  lcd.clear();

  startTime = millis();
}

// =====================================
// MAIN LOOP
// =====================================
void loop() {

  unsigned long now = millis();
  unsigned long elapsed = now - startTime;

  // OPTIONAL MOTOR TEST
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

  // 60 SECOND SAFETY LIMIT
  if (elapsed >= TEST_TIME_MS) {
    finishRun("TIME LIMIT");
    return;
  }

  // =====================================
  // UPDATED SENSOR POLARITIES
  // =====================================

  // LEFT VEROBOARD:
  // BLACK = LOW, WHITE = HIGH
  bool sensor1Black =
    digitalRead(SENSOR_1) == SENSOR_1_BLACK;

  // RIGHT VEROBOARD:
  // BLACK = LOW, WHITE = HIGH
  bool sensor2Black =
    digitalRead(SENSOR_2) == SENSOR_2_BLACK;

  bool leftBlack = SENSOR_1_IS_LEFT
                   ? sensor1Black : sensor2Black;

  bool rightBlack = SENSOR_1_IS_LEFT
                    ? sensor2Black : sensor1Black;

  // =====================================
  // FINISH DETECTION: 250 ms of continuous both-black readings
  // after the first 20 seconds. A non-black reading resets the timer.
  if (elapsed >= FINISH_ARM_MS && leftBlack && rightBlack) {
    if (!finishBlackActive) {
      finishBlackSince = now;
      finishBlackActive = true;
    }
    if (now - finishBlackSince >= FINISH_CONFIRM_MS) {
      finishRun("TRACK FINISHED!");
      return;
    }
  } else {
    finishBlackActive = false;
  }

  // =====================================
  // ORIGINAL LINE FOLLOWING
  // =====================================
  const char* action = "";

  // BOTH BLACK - ORIGINAL FORWARD
  if (leftBlack && rightBlack) {

    lostSince = 0;

    forward();
    action = "FORWARD";
  }

  // LEFT BLACK - ORIGINAL LEFT TURN
  else if (leftBlack && !rightBlack) {

    lostSince = 0;
    lastSeenSide = -1;

    turnLeft();
    action = "LEFT";
  }

  // RIGHT BLACK - ORIGINAL RIGHT TURN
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