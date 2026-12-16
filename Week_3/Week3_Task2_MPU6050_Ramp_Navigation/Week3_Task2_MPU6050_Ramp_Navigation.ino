#include <LiquidCrystal.h>
#include <avr/interrupt.h>
#include <SoftwareWire.h>
#include <math.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// =====================================
// MPU6050
// =====================================
// SDA = D1, SCL = D0
SoftwareWire mpu(1, 0, false);
const uint8_t MPU_ADDR = 0x68;

// =====================================
// MOTOR CONNECTIONS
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

const int SENSOR_1_BLACK = LOW;
const int SENSOR_2_BLACK = HIGH;

const bool SENSOR_1_IS_LEFT = true;
const bool MOTOR_A_IS_LEFT = false;

// =====================================
// MOTOR SPEEDS - UNCHANGED
// =====================================
const int STRAIGHT_SPEED = 170;
const int TURN_SPEED = 230;
const int RECOVERY_SPEED = 210;

const int RAMP_SPEED = 255;
const int RAMP_INNER_SPEED = 220;
const int RAMP_OUTER_SPEED = 255;

const int CREST_SPEED = 185;

const float BOOST_ANGLE = 6.0;

const unsigned long PWM_PERIOD_US = 4000UL;

// =====================================
// RAMP SETTINGS
// =====================================
const float RAMP_ANGLE = 15.0;
const float FLAT_ANGLE = 5.0;

const unsigned long RAMP_CONFIRM_MS = 150;
const unsigned long FLAT_CONFIRM_MS = 100;

// NEW: STOP FOR 4 SECONDS
const unsigned long TOP_STOP_MS = 4000UL;

// =====================================
// ROTATION SETTINGS
// =====================================
const float TARGET_ROTATION = 360.0;

const int SPIN_SPEED = 185;
const int SLOW_SPIN_SPEED = 160;

const unsigned long SPIN_TIMEOUT_MS = 15000;
const unsigned long SPIN_SETTLE_MS = 500;

const unsigned long MPU_INTERVAL_MS = 20;

const float ANGLE_FILTER = 0.30;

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

ISR(PCINT0_vect) {

  uint8_t current = (PINB & _BV(PB5)) != 0;

  if (current && !previousEnc1) {
    pulses1++;
  }

  previousEnc1 = current;
}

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

  return
    (averagePulses / PULSES_PER_REV)
    * circumference / 100.0;
}

// =====================================
// SAFETY LIMIT
// =====================================
const unsigned long TEST_TIME_MS = 60000UL;

// =====================================
// VARIABLES
// =====================================
unsigned long startTime = 0;
unsigned long lastLCD = 0;
unsigned long lostSince = 0;

int lastSeenSide = 1;

// =====================================
// MPU VARIABLES
// =====================================
float refX = 0;
float refY = 0;
float refZ = 1;

float filteredX = 0;
float filteredY = 0;
float filteredZ = 1;

float gyroBiasX = 0;
float gyroBiasY = 0;
float gyroBiasZ = 0;

float rampAngle = 0;
float maximumRampAngle = 0;

float yawRate = 0;
float previousYawRate = 0;
float rotationAngle = 0;

unsigned long lastMPU = 0;
unsigned long sampleTimeUS = 0;
unsigned long previousSpinUS = 0;

unsigned long rampSince = 0;
unsigned long flatSince = 0;
unsigned long stateStart = 0;

// =====================================
// RAMP STATES
// =====================================
enum RampState {

  WAIT_RAMP,
  CLIMBING,
  TOP_STOP,
  SPINNING,
  SPIN_SETTLE,
  FINISHED

};

RampState rampState = WAIT_RAMP;

// =====================================
// ORIGINAL MOTOR CONTROL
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

  analogWrite(ENB, abs(speedB));
}

// =====================================
// STOP MOTORS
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
// UPHILL POWER DETECTION
// =====================================
bool uphillMode() {

  return
    rampState == CLIMBING ||
    (rampState == WAIT_RAMP &&
     rampAngle >= BOOST_ANGLE);
}

bool nearCrest() {

  return
    rampState == CLIMBING &&
    rampAngle < 10.0;
}

// =====================================
// FORWARD MOVEMENT
// =====================================
void forward() {

  if (nearCrest()) {

    driveMotors(CREST_SPEED, CREST_SPEED);
  }
  else if (uphillMode()) {

    driveMotors(RAMP_SPEED, RAMP_SPEED);
  }
  else {

    driveMotors(STRAIGHT_SPEED, STRAIGHT_SPEED);
  }
}

// =====================================
// UPHILL TURNING
// =====================================
void turnLeft() {

  if (nearCrest()) {

    driveMotors(170, 200);
  }
  else if (uphillMode()) {

    driveMotors(RAMP_INNER_SPEED,
                RAMP_OUTER_SPEED);
  }
  else {

    driveMotors(0, TURN_SPEED);
  }
}

void turnRight() {

  if (nearCrest()) {

    driveMotors(200, 170);
  }
  else if (uphillMode()) {

    driveMotors(RAMP_OUTER_SPEED,
                RAMP_INNER_SPEED);
  }
  else {

    driveMotors(TURN_SPEED, 0);
  }
}

// =====================================
// LINE RECOVERY
// =====================================
void searchLeft() {

  if (uphillMode()) {

    turnLeft();
  }
  else {

    driveMotors(-RECOVERY_SPEED,
                RECOVERY_SPEED);
  }
}

void searchRight() {

  if (uphillMode()) {

    turnRight();
  }
  else {

    driveMotors(RECOVERY_SPEED,
                -RECOVERY_SPEED);
  }
}

// =====================================
// MPU COMMUNICATION
// =====================================
bool writeMPU(uint8_t reg, uint8_t value) {

  mpu.beginTransmission(MPU_ADDR);

  mpu.write(reg);
  mpu.write(value);

  return mpu.endTransmission() == 0;
}

bool readMPU(
  float &ax, float &ay, float &az,
  float &gx, float &gy, float &gz
) {

  mpu.beginTransmission(MPU_ADDR);
  mpu.write(0x3B);

  if (mpu.endTransmission(false) != 0) {
    return false;
  }

  if (mpu.requestFrom(MPU_ADDR, (uint8_t)14) != 14) {
    return false;
  }

  int16_t raw[7];

  for (int i = 0; i < 7; i++) {

    uint16_t highByte = mpu.read();
    uint16_t lowByte = mpu.read();

    raw[i] = (int16_t)(
      (highByte << 8) | lowByte
    );
  }

  ax = raw[0] / 16384.0;
  ay = raw[1] / 16384.0;
  az = raw[2] / 16384.0;

  gx = raw[4] / 65.5;
  gy = raw[5] / 65.5;
  gz = raw[6] / 65.5;

  return true;
}

// =====================================
// AUTOMATIC MPU CALIBRATION
// =====================================
bool setupMPU() {

  mpu.begin();
  mpu.setTimeout(5);

  if (!writeMPU(0x6B, 0x00)) return false;

  delay(100);

  if (!writeMPU(0x1A, 0x03)) return false;
  if (!writeMPU(0x1B, 0x08)) return false;
  if (!writeMPU(0x1C, 0x00)) return false;
  if (!writeMPU(0x19, 9)) return false;

  lcd.clear();

  lcd.print("CALIBRATING MPU");

  lcd.setCursor(0, 1);
  lcd.print("KEEP CAR FLAT");

  delay(1000);

  float sumAX = 0;
  float sumAY = 0;
  float sumAZ = 0;

  float sumGX = 0;
  float sumGY = 0;
  float sumGZ = 0;

  const int samples = 150;

  for (int i = 0; i < samples; i++) {

    float ax, ay, az, gx, gy, gz;

    if (!readMPU(ax, ay, az, gx, gy, gz)) {
      return false;
    }

    sumAX += ax;
    sumAY += ay;
    sumAZ += az;

    sumGX += gx;
    sumGY += gy;
    sumGZ += gz;

    delay(10);
  }

  filteredX = sumAX / samples;
  filteredY = sumAY / samples;
  filteredZ = sumAZ / samples;

  float magnitude = sqrt(

    filteredX * filteredX +
    filteredY * filteredY +
    filteredZ * filteredZ

  );

  if (magnitude < 0.5 || magnitude > 1.5) {
    return false;
  }

  refX = filteredX / magnitude;
  refY = filteredY / magnitude;
  refZ = filteredZ / magnitude;

  gyroBiasX = sumGX / samples;
  gyroBiasY = sumGY / samples;
  gyroBiasZ = sumGZ / samples;

  rampAngle = 0;
  rotationAngle = 0;

  return true;
}

// =====================================
// UPDATE MPU READINGS
// =====================================
int updateMPU() {

  unsigned long now = millis();

  if (now - lastMPU < MPU_INTERVAL_MS) {
    return 0;
  }

  lastMPU = now;

  float ax, ay, az, gx, gy, gz;

  if (!readMPU(ax, ay, az, gx, gy, gz)) {
    return -1;
  }

  sampleTimeUS = micros();

  filteredX += ANGLE_FILTER * (ax - filteredX);
  filteredY += ANGLE_FILTER * (ay - filteredY);
  filteredZ += ANGLE_FILTER * (az - filteredZ);

  float magnitude = sqrt(

    filteredX * filteredX +
    filteredY * filteredY +
    filteredZ * filteredZ

  );

  if (magnitude <= 0.1) {
    return -1;
  }

  float dot = (

    filteredX * refX +
    filteredY * refY +
    filteredZ * refZ

  ) / magnitude;

  dot = constrain(dot, -1.0f, 1.0f);

  // RAMP ANGLE IN DEGREES
  rampAngle = acos(dot) * 180.0 / PI;

  gx -= gyroBiasX;
  gy -= gyroBiasY;
  gz -= gyroBiasZ;

  yawRate =

    gx * refX +
    gy * refY +
    gz * refZ;

  return 1;
}

// =====================================
// LCD HELPER FUNCTIONS
// =====================================
void clearRow(int row) {

  lcd.setCursor(0, row);
  lcd.print("                ");
  lcd.setCursor(0, row);
}

void printAngle(float angle, int decimals) {

  lcd.print(angle, decimals);

  // LCD DEGREE SYMBOL
  lcd.write((uint8_t)223);
}

// =====================================
// LCD TIME AND DISTANCE
// =====================================
void printTimeDistance(unsigned long elapsedMS) {

  float distanceM = getDistanceMetres();
  float timeS = elapsedMS / 1000.0;

  clearRow(1);

  lcd.print("D:");
  lcd.print(distanceM, 2);

  lcd.print("m T:");
  lcd.print(timeS, 1);

  lcd.print("s");
}

// =====================================
// LCD DURING LINE FOLLOWING
// =====================================
void displayStatus(
  bool leftBlack,
  bool rightBlack,
  const char* action
) {

  if (millis() - lastLCD < 200) {
    return;
  }

  lastLCD = millis();

  clearRow(0);

  lcd.print(leftBlack ? "B" : "W");
  lcd.print(rightBlack ? "B" : "W");

  lcd.print(" ");
  lcd.print(action);
  lcd.print(" ");

  if (rampState == CLIMBING) {

    lcd.print("C:");
  }
  else if (uphillMode()) {

    lcd.print("B:");
  }
  else {

    lcd.print("A:");
  }

  // LIVE RAMP ANGLE IN DEGREES
  printAngle(rampAngle, 1);

  printTimeDistance(millis() - startTime);
}

// =====================================
// LCD DURING STOP AND ROTATION
// =====================================
void displayManeuver() {

  if (millis() - lastLCD < 150) {
    return;
  }

  lastLCD = millis();

  clearRow(0);

  // RETAIN MAXIMUM RAMP ANGLE
  lcd.print("R:");
  printAngle(maximumRampAngle, 1);

  if (rampState == TOP_STOP) {

    unsigned long waited =
      millis() - stateStart;

    float remaining = 0;

    if (waited < TOP_STOP_MS) {

      remaining =
        (TOP_STOP_MS - waited) / 1000.0;
    }

    // SHOW 4 SECOND COUNTDOWN
    lcd.print(" W:");
    lcd.print(remaining, 1);
    lcd.print("s");
  }
  else {

    // SHOW CURRENT ROTATION ANGLE
    lcd.print(" S:");
    printAngle(fabs(rotationAngle), 0);
  }

  printTimeDistance(millis() - startTime);
}

// =====================================
// PERMANENT SAFETY STOP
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

    stopMotors();
    delay(1000);
  }
}

// =====================================
// SUCCESSFUL 360 COMPLETION
// =====================================
void completeRun() {

  stopMotors();

  rampState = FINISHED;

  unsigned long finalTime =
    millis() - startTime;

  lcd.clear();

  // SHOW SAVED RAMP ANGLE IN DEGREES
  lcd.setCursor(0, 0);

  lcd.print("R:");
  printAngle(maximumRampAngle, 1);

  // SHOW FINAL ROTATION ANGLE
  lcd.print(" S:");
  printAngle(fabs(rotationAngle), 0);

  printTimeDistance(finalTime);

  // PERMANENT STOP UNTIL RESET
  while (true) {

    stopMotors();
    delay(1000);
  }
}

// =====================================
// GYROSCOPE ROTATION INTEGRATION
// =====================================
void integrateRotation() {

  float dt =

    (sampleTimeUS - previousSpinUS)
    / 1000000.0;

  previousSpinUS = sampleTimeUS;

  rotationAngle +=

    (previousYawRate + yawRate)
    * 0.5 * dt;

  previousYawRate = yawRate;
}

// =====================================
// RAMP AND 360 LOGIC
// =====================================
void processRamp(unsigned long now) {

  // STAGE 1: WAIT FOR RAMP
  if (rampState == WAIT_RAMP) {

    if (rampAngle >= RAMP_ANGLE) {

      if (rampSince == 0) {
        rampSince = now;
      }

      if (now - rampSince >= RAMP_CONFIRM_MS) {

        rampState = CLIMBING;

        maximumRampAngle = rampAngle;

        flatSince = 0;
      }
    }
    else {

      rampSince = 0;
    }
  }

  // STAGE 2: CLIMBING RAMP
  else if (rampState == CLIMBING) {

    if (rampAngle > maximumRampAngle) {

      maximumRampAngle = rampAngle;
    }

    // DETECT FLAT PLATFORM
    if (rampAngle <= FLAT_ANGLE) {

      if (flatSince == 0) {
        flatSince = now;
      }

      if (now - flatSince >= FLAT_CONFIRM_MS) {

        // IMMEDIATELY STOP BOTH MOTORS
        stopMotors();

        rampState = TOP_STOP;

        stateStart = millis();

        lostSince = 0;

        lastLCD = now - 200;
      }
    }
    else {

      flatSince = 0;
    }
  }

  // STAGE 3: WAIT 4 FULL SECONDS
  else if (rampState == TOP_STOP) {

    stopMotors();

    if (now - stateStart >= TOP_STOP_MS) {

      // SAFETY: DO NOT ROTATE ON SLOPE
      if (rampAngle > FLAT_ANGLE) {

        finishRun("NOT FLAT");
        return;
      }

      // RESET ROTATION MEASUREMENT
      rotationAngle = 0;

      previousSpinUS = sampleTimeUS;
      previousYawRate = yawRate;

      // START 360 AFTER 4 SECONDS
      rampState = SPINNING;

      stateStart = now;

      lastLCD = now - 200;
    }
  }

  // STAGE 4: ROTATE 360 DEGREES
  else if (rampState == SPINNING) {

    integrateRotation();

    if (fabs(rotationAngle) >= TARGET_ROTATION) {

      stopMotors();

      rampState = SPIN_SETTLE;

      stateStart = now;
    }
  }

  // STAGE 5: PERMANENT STOP
  else if (rampState == SPIN_SETTLE) {

    stopMotors();

    integrateRotation();

    if (now - stateStart >= SPIN_SETTLE_MS) {

      completeRun();
    }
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

  pinMode(10, OUTPUT);
  digitalWrite(10, HIGH);

  lcd.begin(16, 2);
  lcd.clear();

  lcd.print("GROUP E40");

  lcd.setCursor(0, 1);
  lcd.print("RAMP 4S 360");

  delay(2000);

  if (!setupMPU()) {

    finishRun("MPU INIT ERROR");
  }

  lcd.clear();

  lcd.print("MPU READY");

  delay(1000);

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

  unsigned long elapsed =
    now - startTime;

  // SAFETY TIME LIMIT
  if (elapsed >= TEST_TIME_MS) {

    finishRun("TIME LIMIT");
    return;
  }

  // UPDATE MPU6050
  int result = updateMPU();

  if (result < 0) {

    finishRun("MPU READ ERROR");
    return;
  }

  if (result == 1) {

    processRamp(millis());
  }

  now = millis();

  // STOP FOR 4 SECONDS AT TOP
  if (rampState == TOP_STOP) {

    stopMotors();

    displayManeuver();

    return;
  }

  // PERFORM 360 DEGREE ROTATION
  if (rampState == SPINNING) {

    if (now - stateStart >= SPIN_TIMEOUT_MS) {

      finishRun("SPIN TIMEOUT");
      return;
    }

    int spinSpeed = SPIN_SPEED;

    // SLOW DOWN NEAR 360 DEGREES
    if (fabs(rotationAngle) >= 300.0) {

      spinSpeed = SLOW_SPIN_SPEED;
    }

    driveMotors(-spinSpeed, spinSpeed);

    displayManeuver();

    return;
  }

  // PERMANENT STOP AFTER ROTATION
  if (rampState == SPIN_SETTLE ||
      rampState == FINISHED) {

    stopMotors();

    displayManeuver();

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

  // BOTH WHITE - RECOVERY
  else {

    if (lostSince == 0) {

      lostSince = now;
    }

    unsigned long lostTime =
      now - lostSince;

    // SAFETY STOP IF LINE LOST ON RAMP
    if (uphillMode() && lostTime >= 1000) {

      finishRun("RAMP LINE LOST");

      return;
    }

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