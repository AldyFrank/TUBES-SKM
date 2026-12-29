#include <Arduino.h>

// =========================================================================
// PILIH MODE PENGUJIAN DI SINI (Ubah ke 0, 1, 2, 3, atau 4 lalu Upload)
//   0 = Open-Loop Step (PWM tetap, tanpa PID)
//   1 = Variasi 1: Hanya P (Ki = 0, Kd = 0)
//   2 = Variasi 2: PID Osilasi (overshoot tinggi / kurang teredam)
//   3 = Variasi 3: PID Optimal (sekaligus untuk uji repetisi N=5)
//   4 = PID Optimal durasi 12 detik (untuk Subbab 3.5 Uji Gangguan Mekanik)
// =========================================================================
const int PILIH_MODE = 3;

// Definisi Pin
const int ENA = 9;
const int IN1 = 4;
const int IN2 = 5;
const int SENSOR_PIN = 2;

// Kalibrasi Sensor & Sampling
const int SLOTS = 20;                 // Ubah ke 40 jika 1 putaran penuh terbaca 40 pulsa
const unsigned long SAMPLE_MS = 50;   // Ta = 0.05 detik (50 ms)
float setpointRPM = 150.0;

volatile unsigned long pulseCount = 0;
volatile unsigned long lastPulseUs = 0;

unsigned long pBuf[4] = {0, 0, 0, 0};
float dtBuf[4] = {0, 0, 0, 0};
int bufIdx = 0;
int bufCount = 0;

float Kp = 0.0, Ki = 0.0, Kd = 0.0;
float integralSum = 0.0;
float prevError = 0.0;
bool firstSample = true;

unsigned long startTime = 0;
unsigned long lastSampleTime = 0;
bool testFinished = false;
float durasiTes = 6.0;

void countPulse() {
  unsigned long nowUs = micros();
  if (nowUs - lastPulseUs > 2000) { // Filter anti-noise: abaikan pulsa palsu < 2 ms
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

  // Atur parameter sesuai mode pengujian
  if (PILIH_MODE == 1) {
    Kp = 1.8; Ki = 0.0; Kd = 0.0;       // Variasi 1: P saja
  } else if (PILIH_MODE == 2) {
    Kp = 0.8; Ki = 6.5; Kd = 0.0;       // Variasi 2: PID Osilasi
  } else if (PILIH_MODE == 3 || PILIH_MODE == 4) {
    Kp = 1.6; Ki = 2.8; Kd = 0.03;      // Variasi 3: PID Optimal
  }
  durasiTes = (PILIH_MODE == 4) ? 12.0 : 6.0;

  setMotorPWM(0);
  delay(500);

  noInterrupts();
  pulseCount = 0;
  interrupts();

  Serial.print("=== MULAI TES MODE ");
  Serial.print(PILIH_MODE);
  Serial.print(" (Kp="); Serial.print(Kp);
  Serial.print(", Ki="); Serial.print(Ki);
  Serial.print(", Kd="); Serial.print(Kd);
  Serial.println(") ===");
  Serial.println("Waktu_s,Setpoint_RPM,RPM_Terukur,PWM");

  startTime = millis();
  lastSampleTime = startTime;
}

void loop() {
  if (testFinished) return;

  unsigned long now = millis();
  float t = (now - startTime) / 1000.0;

  if (t > durasiTes) {
    setMotorPWM(0);
    Serial.println("=== TES SELESAI (Tekan RESET Arduino untuk ulang) ===");
    testFinished = true;
    return;
  }

  if (now - lastSampleTime >= SAMPLE_MS) {
    float dt = (now - lastSampleTime) / 1000.0;
    lastSampleTime = now;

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

    int pwmOut = 0;
    if (PILIH_MODE == 0) {
      pwmOut = 110; // Open-Loop step tetap
    } else {
      float error = setpointRPM - rpm;
      if (firstSample) {
        prevError = error;
        firstSample = false;
      }

      float candidateIntegral = integralSum + error * dt;
      float P = Kp * error;
      float I_cand = Ki * candidateIntegral;
      float D = Kd * (error - prevError) / dt;
      float u_raw = P + I_cand + D;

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
    }

    setMotorPWM(pwmOut);

    Serial.print(t, 2);           Serial.print(",");
    Serial.print(setpointRPM, 1); Serial.print(",");
    Serial.print(rpm, 2);         Serial.print(",");
    Serial.println(pwmOut);
  }
}