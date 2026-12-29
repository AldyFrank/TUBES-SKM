#include <Arduino.h>

const int ENA = 9;
const int IN1 = 4;
const int IN2 = 5;
const int SENSOR_PIN = 2;

const int SLOTS = 20;
const unsigned long SAMPLE_MS = 50;

volatile unsigned long pulseCount = 0;
volatile unsigned long lastPulseUs = 0;

unsigned long pBuf[4] = {0, 0, 0, 0};
float dtBuf[4] = {0, 0, 0, 0};
int bufIdx = 0;
int bufCount = 0;

unsigned long startTime = 0;
unsigned long lastSampleTime = 0;
bool testFinished = false;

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

  setMotorPWM(0);
  delay(500);

  Serial.println("=== MULAI UJI OPEN-LOOP MOTOR DC ===");
  Serial.println("Waktu_s,PWM,Duty_Persen,RPM");

  startTime = millis();
  lastSampleTime = startTime;
}

void loop() {
  if (testFinished) return;

  unsigned long now = millis();
  float t = (now - startTime) / 1000.0;

  int pwm = 0;
  int duty = 0;
  if (t < 1.0)       { pwm = 0;   duty = 0;   }
  else if (t < 5.0)  { pwm = 26;  duty = 10;  }
  else if (t < 9.0)  { pwm = 64;  duty = 25;  }
  else if (t < 13.0) { pwm = 128; duty = 50;  }
  else if (t < 17.0) { pwm = 191; duty = 75;  }
  else if (t < 21.0) { pwm = 255; duty = 100; }
  else {
    setMotorPWM(0);
    Serial.println("=== UJI OPEN-LOOP SELESAI (Tekan RESET untuk ulang) ===");
    testFinished = true;
    return;
  }

  setMotorPWM(pwm);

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

    Serial.print(t, 2);   Serial.print(",");
    Serial.print(pwm);    Serial.print(",");
    Serial.print(duty);   Serial.print(",");
    Serial.println(rpm, 2);
  }
}