#include <LiquidCrystal.h>
#include <avr/interrupt.h>

// EEEE1027 - Project Week 1
// Drive straight for 10 seconds and display elapsed time on the LCD.
// Motor wiring and PWM method retained from the supplied sketch.

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// L298N connections (unchanged)
const int ENA = 2;     // Motor A: software PWM on D2
const int ENB = 11;    // Motor B: hardware PWM on D11
const int IN1 = A1;
const int IN2 = A2;
const int IN3 = A3;
const int IN4 = A4;

// Motor A is connected to the right wheels; B to the left.
const bool MOTOR_A_IS_LEFT = false;

// Week 1 parameters
const int STRAIGHT_SPEED = 180;
const unsigned long DRIVE_TIME_MS = 10000UL;

// Keep the original smooth speed changes.
const int RAMP_STEP = 30;
const unsigned long RAMP_INTERVAL = 10;

// Timer1 software PWM on D2: 250 Hz with 32 duty steps.
volatile uint8_t dutyA = 0;

ISR(TIMER1_COMPA_vect) {
  static uint8_t phase = 0;
  phase = (phase + 1) & 31;

  if (phase < dutyA) {
    PORTD |= _BV(PD2);
  } else {
    PORTD &= ~_BV(PD2);
  }
}

void setupPWM() {
  noInterrupts();

  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  OCR1A = 249;
  TCCR1B |= (1 << WGM12);
  TCCR1B |= (1 << CS11);
  TIMSK1 |= (1 << OCIE1A);

  interrupts();
}

unsigned long startTime = 0;
unsigned long lastRamp = 0;
unsigned long lastLCD = 0;
bool finished = false;

int targetLeft = 0;
int targetRight = 0;
int currentLeft = 0;
int currentRight = 0;

int approach(int current, int target) {
  if (current < target) return min(current + RAMP_STEP, target);
  if (current > target) return max(current - RAMP_STEP, target);
  return current;
}

void setTargets(int left, int right) {
  targetLeft = constrain(left, -255, 255);
  targetRight = constrain(right, -255, 255);
}

void updateMotors() {
  unsigned long now = millis();
  if (now - lastRamp < RAMP_INTERVAL) return;
  lastRamp = now;

  currentLeft = approach(currentLeft, targetLeft);
  currentRight = approach(currentRight, targetRight);

  int speedA = MOTOR_A_IS_LEFT ? currentLeft : currentRight;
  int speedB = MOTOR_A_IS_LEFT ? currentRight : currentLeft;

  // Retain the original forward-direction wiring for each side.
  digitalWrite(IN1, speedA > 0 ? HIGH : LOW);
  digitalWrite(IN2, speedA < 0 ? HIGH : LOW);
  digitalWrite(IN3, speedB < 0 ? HIGH : LOW);
  digitalWrite(IN4, speedB > 0 ? HIGH : LOW);

  dutyA = (uint8_t)((abs(speedA) * 32L + 127) / 255);
  analogWrite(ENB, abs(speedB));
}

void stopMotors() {
  dutyA = 0;
  digitalWrite(ENA, LOW);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  currentLeft = 0;
  currentRight = 0;
  targetLeft = 0;
  targetRight = 0;
}

void showTime(unsigned long elapsedMs) {
  lcd.setCursor(0, 0);
  lcd.print("WEEK 1 STRAIGHT ");
  lcd.setCursor(0, 1);
  lcd.print("Time: ");
  lcd.print(elapsedMs / 1000UL);
  lcd.print('.');
  lcd.print((elapsedMs % 1000UL) / 100UL);
  lcd.print(" s    ");
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotors();
  setupPWM();

  // Retain LCD shield setup from the original sketch.
  pinMode(10, OUTPUT);
  digitalWrite(10, HIGH);
  lcd.begin(16, 2);
  lcd.clear();
  lcd.print("WEEK 1: 10 SEC");
  lcd.setCursor(0, 1);
  lcd.print("STARTING IN 2s");
  delay(2000); // Not included in the 10-second drive.

  lcd.clear();
  showTime(0);
  startTime = millis();
  setTargets(STRAIGHT_SPEED, STRAIGHT_SPEED);
}

void loop() {
  if (finished) return;

  unsigned long elapsed = millis() - startTime;
  if (elapsed >= DRIVE_TIME_MS) {
    stopMotors();
    finished = true;
    lcd.clear();
    lcd.print("WEEK 1 COMPLETE");
    lcd.setCursor(0, 1);
    lcd.print("Time: 10.0 s");
    return;
  }

  updateMotors();

  if (millis() - lastLCD >= 100UL) {
    lastLCD = millis();
    showTime(elapsed);
  }
}
