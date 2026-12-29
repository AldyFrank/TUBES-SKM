#include <Arduino.h>

const int ENA = 9;
const int IN1 = 4;
const int IN2 = 5;
const int SENSOR_PIN = 2;

const int SLOTS = 20;
const unsigned long SAMPLE_MS = 50;   // Ta = 0.05 detik
const float SETPOINT_RPM = 300.0;
const float KP = 0.30;
const float KI = 1.6;
const float KD = 0.005;

volatile unsigned long pulseCount = 0;
volatile unsigned long lastPulseUs = 0;

unsigned long pBuf[4] = {0, 0, 0, 0};
float dtBuf[4] = {0, 0, 0, 0};
int bufIdx = 0;
int bufCount = 0;

float integralSum = 0.0;
float prevError = 0.0;
bool firstSample = true;

unsigned long startTime = 0;
unsigned long lastSample = 0;
bool cuePrinted = false;
bool testFinished = false;

void countPulse() {
  unsigned long nowUs = micros();
  if (nowUs - lastPulseUs > 2000) {
    pulseCount++;
    lastPulseUs = nowUs;
  }
}

void setMotorPWM(int pwmVal) {
  pwmVal = constrain(pwmVal, 0, 255);
  if (pwmVal == 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, 0);
  } else {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, pwmVal);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(SENSOR_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(SENSOR_PIN), countPulse, RISING);

  setMotorPWM(0);
  delay(2000);

  noInterrupts();
  pulseCount = 0;
  interrupts();

  Serial.println("=== UJI KETAHANAN GANGGUAN (12 DETIK) ===");
  Serial.println("Waktu_s,Setpoint_RPM,RPM_Terukur,PWM");

  startTime = millis();
  lastSample = startTime;
}

void loop() {
  if (testFinished) return;

  unsigned long now = millis();
  float t = (now - startTime) / 1000.0;

  if (now - startTime > 12020UL) { // Selesai di 12,00 detik
    setMotorPWM(0);
    Serial.println("=== UJI GANGGUAN SELESAI (Tekan RESET untuk ulang) ===");
    testFinished = true;
    return;
  }

  if (now - lastSample >= SAMPLE_MS) {
    float dt = (now - lastSample) / 1000.0;
    lastSample = now;

    noInterrupts();
    unsigned long p = pulseCount;
    pulseCount = 0;
    interrupts();

    pBuf[bufIdx] = p;
    dtBuf[bufIdx] = dt;
    bufIdx = (bufIdx + 1) % 4;
    if (bufCount < 4) bufCount++;

    unsigned long pSum = 0;
    float dtSum = 0.0;
    for (int i = 0; i < bufCount; i++) {
      pSum += pBuf[i];
      dtSum += dtBuf[i];
    }
    float rpm = (dtSum > 0.0) ? ((float)pSum / (float)SLOTS) * (60.0 / dtSum) : 0.0;

    if (!cuePrinted && t >= 4.00 && rpm >= 260.0) {
      Serial.println("# >>> SUDAH STABIL! SENTUH RINGAN POROS PUTIH ~0.5 DETIK SEKARANG <<<");
      cuePrinted = true;
    }

    float error = SETPOINT_RPM - rpm;
    if (firstSample) {
      prevError = error;
      firstSample = false;
    }

    float candidateIntegral = integralSum + error * dt;
    float P = KP * error;
    float I_cand = KI * candidateIntegral;
    float D = KD * (error - prevError) / dt;
    float u_raw = P + I_cand + D;

    int pwmOut;
    if (u_raw >= 255.0) {
      pwmOut = 255;
      if (error < 0.0) integralSum = candidateIntegral;
    } else if (u_raw <= 0.0) {
      pwmOut = 0;
      if (error > 0.0) integralSum = candidateIntegral;
    } else {
      pwmOut = (int)(u_raw + 0.5);
      integralSum = candidateIntegral;
    }
    prevError = error;

    setMotorPWM(pwmOut);

    Serial.print(t, 2);            Serial.print(",");
    Serial.print(SETPOINT_RPM, 1); Serial.print(",");
    Serial.print(rpm, 2);          Serial.print(",");
    Serial.println(pwmOut);
  }
}