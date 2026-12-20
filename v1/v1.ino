#include <Wire.h>

// ============================================================
// 1. ВАШИ ПИНЫ (сохранены без изменений)
// ============================================================
#define EN_PIN      4
#define X_STEP_PIN  5
#define X_DIR_PIN   7
#define Y_STEP_PIN  6
#define Y_DIR_PIN   8

// Если при наклоне вперёд колёса едут не в сторону падения, поменяйте false/true
#define INVERT_X_DIR  true
#define INVERT_Y_DIR  false

// ============================================================
// 2. ДАТЧИК И ФИЛЬТР
// ============================================================
#define MPU_ADDR        0x68
#define LOOP_PERIOD_US  5000
#define FALL_ANGLE_DEG  35.0f

#define USE_PITCH_AXIS  false
#define MPU_UPSIDE_DOWN true
#define INVERT_GYRO     true   // Для перевёрнутого датчика при USE_PITCH_AXIS false

// ============================================================
// 3. ШАГОВИКИ И PID
// ============================================================
#define ISR_FREQ_HZ     20000UL
#define MAX_STEP_FREQ   8000

float Kp = 120.0f;
float Ki = 5.0f;
float Kd = 4.0f;
float setpoint = 0.0f;

// ============================================================
// ПЕРЕМЕННЫЕ УПРАВЛЕНИЯ (WASD)
// ============================================================
float targetDriveTilt = 0.0f;
float currentDriveTilt = 0.0f;
int16_t targetTurnSpeed = 0;
float currentTurnSpeed = 0.0f;
unsigned long lastDriveCmdTime = 0;
#define DRIVE_TIMEOUT_MS 400

// ============================================================
// ГЛОБАЛЬНЫЕ ПЕРЕМЕННЫЕ
// ============================================================
volatile uint8_t *xStepPort, *xDirPort, *yStepPort, *yDirPort;
uint8_t xStepMask, xDirMask, yStepMask, yDirMask;

volatile uint16_t stepFreqX = 0;
volatile uint16_t stepFreqY = 0;
volatile uint16_t accX = 0;
volatile uint16_t accY = 0;

float gyroOffset = 0.0f;
float currentAngle = 0.0f;
float integralSum = 0.0f;

float pidP = 0.0f, pidI = 0.0f, pidD = 0.0f, pidOut = 0.0f;
bool motorsEnabled = false;
bool telemetryEnabled = true;

unsigned long lastLoopTime = 0;
unsigned long lastPrintTime = 0;

char cmdBuf[28];
uint8_t cmdIdx = 0;

// ============================================================
// TIMER1: ГЕНЕРАЦИЯ ШАГОВ (20 кГц)
// ============================================================
ISR(TIMER1_COMPA_vect) {
  bool pulseX = false;
  bool pulseY = false;

  if (stepFreqX > 0) {
    accX += stepFreqX;
    if (accX >= ISR_FREQ_HZ) {
      accX -= ISR_FREQ_HZ;
      *xStepPort |= xStepMask;
      pulseX = true;
    }
  }

  if (stepFreqY > 0) {
    accY += stepFreqY;
    if (accY >= ISR_FREQ_HZ) {
      accY -= ISR_FREQ_HZ;
      *yStepPort |= yStepMask;
      pulseY = true;
    }
  }

  if (pulseX || pulseY) {
    __asm__ __volatile__ (
      "nop\n\t""nop\n\t""nop\n\t""nop\n\t""nop\n\t""nop\n\t""nop\n\t""nop\n\t"
      "nop\n\t""nop\n\t""nop\n\t""nop\n\t""nop\n\t""nop\n\t""nop\n\t""nop\n\t"
      "nop\n\t""nop\n\t""nop\n\t""nop\n\t""nop\n\t""nop\n\t""nop\n\t""nop\n\t"
      "nop\n\t""nop\n\t""nop\n\t""nop\n\t""nop\n\t""nop\n\t""nop\n\t""nop\n\t"
    );
    if (pulseX) *xStepPort &= ~xStepMask;
    if (pulseY) *yStepPort &= ~yStepMask;
  }
}

void setupTimer1() {
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;
  OCR1A = 99;
  TCCR1B |= (1 << WGM12);
  TCCR1B |= (1 << CS11);
  TIMSK1 |= (1 << OCIE1A);
  interrupts();
}

void setMotorsSpeed(int16_t speedX, int16_t speedY) {
  speedX = constrain(speedX, -MAX_STEP_FREQ, MAX_STEP_FREQ);
  speedY = constrain(speedY, -MAX_STEP_FREQ, MAX_STEP_FREQ);

  bool dirX = (speedX >= 0);
  bool dirY = (speedY >= 0);
  if (INVERT_X_DIR) dirX = !dirX;
  if (INVERT_Y_DIR) dirY = !dirY;

  uint16_t absX = (uint16_t)abs(speedX);
  uint16_t absY = (uint16_t)abs(speedY);

  noInterrupts();
  if (dirX) *xDirPort |= xDirMask; else *xDirPort &= ~xDirMask;
  if (dirY) *yDirPort |= yDirMask; else *yDirPort &= ~yDirMask;
  stepFreqX = absX;
  stepFreqY = absY;
  if (absX == 0) accX = 0;
  if (absY == 0) accY = 0;
  interrupts();
}

void setMotorsEnable(bool enable) {
  motorsEnabled = enable;
  digitalWrite(EN_PIN, enable ? LOW : HIGH);
  if (!enable) {
    setMotorsSpeed(0, 0);
  }
}

// ============================================================
// MPU6050 (A4=SDA, A5=SCL)
// ============================================================
void mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

void initMPU6050() {
  Wire.begin();
  Wire.setClock(400000);

  mpuWriteReg(0x6B, 0x01);
  delay(50);
  mpuWriteReg(0x1A, 0x04); // Фильтр DLPF ~21 Гц (гасит дрожь)
  mpuWriteReg(0x1B, 0x08); // +-500 град/с
  mpuWriteReg(0x1C, 0x00); // +-2g
  delay(50);
}

bool readMPU6050(float &accAngleDeg, float &gyroRateDegSec) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;

  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14, (uint8_t)true) != 14) {
    return false;
  }

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  int16_t gx = (Wire.read() << 8) | Wire.read();
  int16_t gy = (Wire.read() << 8) | Wire.read();
  int16_t gz = (Wire.read() << 8) | Wire.read();
  (void)gz;

  float zVal = MPU_UPSIDE_DOWN ? -(float)az : (float)az;
  float rawGyro;

  if (USE_PITCH_AXIS) {
    accAngleDeg = atan2((float)ax, zVal) * 57.29578f;
    rawGyro = (float)gy / 65.5f;
  } else {
    accAngleDeg = atan2((float)ay, zVal) * 57.29578f;
    rawGyro = (float)gx / 65.5f;
  }

  if (INVERT_GYRO) rawGyro = -rawGyro;
  gyroRateDegSec = rawGyro - gyroOffset;
  return true;
}

void calibrateMPU6050() {
  Serial.println(F("Kalibrovka gyro... Derzhite robota nepodvizhno!"));
  gyroOffset = 0.0f;
  float sumGyro = 0.0f;
  float sumAcc = 0.0f;
  int validSamples = 0;

  for (int i = 0; i < 400; i++) {
    float accA, gyroR;
    if (readMPU6050(accA, gyroR)) {
      sumGyro += gyroR;
      sumAcc += accA;
      validSamples++;
    }
    delay(3);
  }

  if (validSamples > 0) {
    gyroOffset = sumGyro / validSamples;
    currentAngle = sumAcc / validSamples;
  }
  Serial.print(F("Gotovo! GyroOffset="));
  Serial.print(gyroOffset, 3);
  Serial.print(F(" StartAngle="));
  Serial.println(currentAngle, 2);
}

// ============================================================
// КОМАНДЫ ПО USB SERIAL (PID + WASD)
// ============================================================
void printHelp() {
  Serial.println(F("--- Komandy: p/i/d/s<val>, m<tilt>,<turn>, t, ? ---"));
  Serial.print(F("Kp=")); Serial.print(Kp);
  Serial.print(F(" Ki=")); Serial.print(Ki);
  Serial.print(F(" Kd=")); Serial.print(Kd);
  Serial.print(F(" Set=")); Serial.println(setpoint);
}

void handleSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdIdx > 0) {
        cmdBuf[cmdIdx] = '\0';
        char cmd = cmdBuf[0];

        if (cmd == 'm' || cmd == 'M') {
          // Формат: m2.50,-500 (наклон в град, поворот в шаг/с)
          char *comma = strchr(&cmdBuf[1], ',');
          if (comma != NULL) {
            *comma = '\0';
            targetDriveTilt = constrain(atof(&cmdBuf[1]), -8.0f, 8.0f);
            targetTurnSpeed = constrain(atoi(comma + 1), -3000, 3000);
          } else {
            targetDriveTilt = constrain(atof(&cmdBuf[1]), -8.0f, 8.0f);
          }
          lastDriveCmdTime = millis();
        } else {
          float val = atof(&cmdBuf[1]);
          if (cmd == 'p' || cmd == 'P') { Kp = val; Serial.print(F("Kp=")); Serial.println(Kp); }
          else if (cmd == 'i' || cmd == 'I') { Ki = val; integralSum = 0; Serial.print(F("Ki=")); Serial.println(Ki); }
          else if (cmd == 'd' || cmd == 'D') { Kd = val; Serial.print(F("Kd=")); Serial.println(Kd); }
          else if (cmd == 's' || cmd == 'S') { setpoint = val; Serial.print(F("Set=")); Serial.println(setpoint); }
          else if (cmd == 't' || cmd == 'T') { telemetryEnabled = !telemetryEnabled; }
          else if (cmd == '?') { printHelp(); }
        }
        cmdIdx = 0;
      }
    } else if (cmdIdx < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdIdx++] = c;
    }
  }
}

// ============================================================
// SETUP & LOOP
// ============================================================
void setup() {
  Serial.begin(115200);

  pinMode(EN_PIN, OUTPUT);
  pinMode(X_STEP_PIN, OUTPUT);
  pinMode(X_DIR_PIN, OUTPUT);
  pinMode(Y_STEP_PIN, OUTPUT);
  pinMode(Y_DIR_PIN, OUTPUT);

  xStepPort = portOutputRegister(digitalPinToPort(X_STEP_PIN));
  xStepMask = digitalPinToBitMask(X_STEP_PIN);
  xDirPort  = portOutputRegister(digitalPinToPort(X_DIR_PIN));
  xDirMask  = digitalPinToBitMask(X_DIR_PIN);

  yStepPort = portOutputRegister(digitalPinToPort(Y_STEP_PIN));
  yStepMask = digitalPinToBitMask(Y_STEP_PIN);
  yDirPort  = portOutputRegister(digitalPinToPort(Y_DIR_PIN));
  yDirMask  = digitalPinToBitMask(Y_DIR_PIN);

  setMotorsEnable(false);

  initMPU6050();
  calibrateMPU6050();
  setupTimer1();

  printHelp();
  lastLoopTime = micros();
  lastPrintTime = millis();
  lastDriveCmdTime = millis();
}

void loop() {
  handleSerialCommands();

  // Авто-сброс WASD, если 400 мс не было команд с ПК
  if (millis() - lastDriveCmdTime > DRIVE_TIMEOUT_MS) {
    targetDriveTilt = 0.0f;
    targetTurnSpeed = 0;
  }

  unsigned long now = micros();
  if (now - lastLoopTime < LOOP_PERIOD_US) {
    return;
  }
  float dt = (now - lastLoopTime) * 1e-6f;
  lastLoopTime = now;

  float accAngle = 0.0f, gyroRate = 0.0f;
  if (!readMPU6050(accAngle, gyroRate)) {
    return;
  }

  currentAngle = 0.985f * (currentAngle + gyroRate * dt) + 0.015f * accAngle;

  // Плавное нарастание наклона и поворота (чтобы робот не дёргался при старте)
  currentDriveTilt = 0.90f * currentDriveTilt + 0.10f * targetDriveTilt;
  currentTurnSpeed = 0.85f * currentTurnSpeed + 0.15f * (float)targetTurnSpeed;

  static float gyroFiltered = 0.0f;

  float activeSetpoint = setpoint + currentDriveTilt;
  float error = activeSetpoint - currentAngle;

  if (abs(setpoint - currentAngle) > FALL_ANGLE_DEG) {
    if (motorsEnabled) setMotorsEnable(false);
    integralSum = 0.0f;
    pidP = pidI = pidD = pidOut = 0.0f;
    gyroFiltered = 0.0f;
    currentDriveTilt = 0.0f;
    targetDriveTilt = 0.0f;
    currentTurnSpeed = 0.0f;
    targetTurnSpeed = 0;
  } else {
    if (!motorsEnabled && abs(setpoint - currentAngle) < 10.0f) {
      setMotorsEnable(true);
    }

    if (motorsEnabled) {
      pidP = Kp * error;

      integralSum += error * dt;
      if (Ki > 0.001f) {
        float maxI = (float)MAX_STEP_FREQ / (2.0f * Ki);
        integralSum = constrain(integralSum, -maxI, maxI);
      }
      pidI = Ki * integralSum;

      gyroFiltered = 0.70f * gyroFiltered + 0.30f * gyroRate;
      pidD = -Kd * gyroFiltered;

      pidOut = constrain(pidP + pidI + pidD, -(float)MAX_STEP_FREQ, (float)MAX_STEP_FREQ);

      int16_t baseSpeed = (int16_t)pidOut;
      int16_t turn = (int16_t)currentTurnSpeed;
      setMotorsSpeed(baseSpeed + turn, baseSpeed - turn);
    }
  }

  if (telemetryEnabled && (millis() - lastPrintTime >= 30)) {
    lastPrintTime = millis();
    Serial.print(F("Ang:")); Serial.print(currentAngle, 2);
    Serial.print(F(",P:"));  Serial.print(pidP, 1);
    Serial.print(F(",I:"));  Serial.print(pidI, 1);
    Serial.print(F(",D:"));  Serial.print(pidD, 1);
    Serial.print(F(",Out:")); Serial.println(pidOut, 0);
  }
}