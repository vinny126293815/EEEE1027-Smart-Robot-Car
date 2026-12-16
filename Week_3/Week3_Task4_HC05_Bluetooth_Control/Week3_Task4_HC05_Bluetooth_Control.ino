#include <LiquidCrystal.h>
#include <SoftwareSerial.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// =====================================
// BLUETOOTH CONNECTIONS
// =====================================
// HC-05 TXD -> Arduino D3
// Arduino D12 TX is unused for now

SoftwareSerial bluetooth(3, 12);

// =====================================
// ORIGINAL MOTOR CONNECTIONS
// =====================================
const int ENA = 2;
const int ENB = 11;

const int IN1 = A1;
const int IN2 = A2;
const int IN3 = A3;
const int IN4 = A4;

const bool MOTOR_A_IS_LEFT = false;

// =====================================
// MOTOR SPEEDS
// =====================================
const int FORWARD_SPEED = 170;
const int REVERSE_SPEED = 170;
const int TURN_SPEED = 185;

// D2 SOFTWARE PWM
const unsigned long PWM_PERIOD_US = 4000UL;

// =====================================
// BLUETOOTH SAFETY SETTINGS
// =====================================
const unsigned long COMMAND_TIMEOUT_MS = 600;

unsigned long lastCommandTime = 0;

char currentCommand = 'S';
char displayedCommand = '?';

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

  // MOTOR A
  digitalWrite(IN1, speedA > 0 ? HIGH : LOW);
  digitalWrite(IN2, speedA < 0 ? HIGH : LOW);

  // MOTOR B
  digitalWrite(IN3, speedB < 0 ? HIGH : LOW);
  digitalWrite(IN4, speedB > 0 ? HIGH : LOW);

  // D2 SOFTWARE PWM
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

  // D11 HARDWARE PWM
  analogWrite(ENB, abs(speedB));
}

// =====================================
// STOP BOTH MOTORS
// =====================================
void stopMotors() {

  digitalWrite(ENA, LOW);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// =====================================
// MOVEMENT FUNCTIONS
// =====================================
void forward() {

  driveMotors(FORWARD_SPEED, FORWARD_SPEED);
}

void backward() {

  driveMotors(-REVERSE_SPEED, -REVERSE_SPEED);
}

void turnLeft() {

  driveMotors(-TURN_SPEED, TURN_SPEED);
}

void turnRight() {

  driveMotors(TURN_SPEED, -TURN_SPEED);
}

// =====================================
// LCD STATUS
// =====================================
void displayStatus() {

  // Only update when direction changes
  if (currentCommand == displayedCommand) {
    return;
  }

  displayedCommand = currentCommand;

  lcd.setCursor(0, 1);
  lcd.print("                ");
  lcd.setCursor(0, 1);

  switch (currentCommand) {

    case 'F':
      lcd.print("FORWARD");
      break;

    case 'B':
      lcd.print("REVERSE");
      break;

    case 'L':
      lcd.print("TURNING LEFT");
      break;

    case 'R':
      lcd.print("TURNING RIGHT");
      break;

    default:
      lcd.print("STOPPED");
      break;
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

  stopMotors();

  // HC-05 DEFAULT BAUD RATE
  bluetooth.begin(9600);

  // LCD BACKLIGHT
  pinMode(10, OUTPUT);
  digitalWrite(10, HIGH);

  lcd.begin(16, 2);
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("BLUETOOTH E40");

  lcd.setCursor(0, 1);
  lcd.print("WAITING COMMAND");

  lastCommandTime = millis();
}

// =====================================
// MAIN LOOP
// =====================================
void loop() {

  // RECEIVE BLUETOOTH COMMANDS
  while (bluetooth.available() > 0) {

    char command = bluetooth.read();

    // Accept lowercase commands too
    if (command >= 'a' && command <= 'z') {

      command = command - 'a' + 'A';
    }

    // Only accept valid movement commands
    switch (command) {

      case 'F':
      case 'B':
      case 'L':
      case 'R':
      case 'S':

        currentCommand = command;
        lastCommandTime = millis();

        break;
    }
  }

  // =====================================
  // SAFETY STOP IF COMMANDS ARE LOST
  // =====================================
  if (currentCommand != 'S' &&
      millis() - lastCommandTime >=
      COMMAND_TIMEOUT_MS) {

    currentCommand = 'S';
  }

  // =====================================
  // EXECUTE MOVEMENT
  // =====================================
  switch (currentCommand) {

    case 'F':

      forward();
      break;

    case 'B':

      backward();
      break;

    case 'L':

      turnLeft();
      break;

    case 'R':

      turnRight();
      break;

    case 'S':

      stopMotors();
      break;

    default:

      stopMotors();
      break;
  }

  displayStatus();
}