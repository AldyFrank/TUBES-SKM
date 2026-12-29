#include <Arduino.h>

const int SENSOR_PIN = 2;
volatile unsigned long pulseCount = 0;

void countPulse() {
  pulseCount++;
}

void setup() {
  Serial.begin(115200);
  pinMode(SENSOR_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(SENSOR_PIN), countPulse, RISING);
  Serial.println("Tes Sensor LM393 Siap. Masukkan piringan ke celah sensor...");
}

void loop() {
  noInterrupts();
  unsigned long count = pulseCount;
  interrupts();

  Serial.print("Status Pin 2 = ");
  Serial.print(digitalRead(SENSOR_PIN));
  Serial.print(" | Total Pulsa Terhitung = ");
  Serial.println(count);

  delay(200);
}