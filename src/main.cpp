#include <Arduino.h>

void setup() {
  Serial.begin(115200);
  delay(2000);                      // даем порту подняться после сброса
  Serial.println();
  Serial.println("=== Rotator_remote: плата запущена ===");
  Serial.printf("Модель: ESP32-S3, ядер: %d\n", ESP.getChipCores());
  Serial.printf("Частота: %d МГц\n", ESP.getCpuFreqMHz());
  Serial.printf("Свободная память: %d байт\n", ESP.getFreeHeap());
}

uint32_t lastBlink = 0;
int blinkState = 0;

void loop() {
  if (millis() - lastBlink > 500) {
    lastBlink = millis();
    blinkState = !blinkState;
    // На SuperMini есть свой светодиод, обычно на GPIO47 или GPIO2 —
    // попробуй оба: если не мигает нигде, не страшно, Serial важнее
    pinMode(47, OUTPUT);
    digitalWrite(47, blinkState);
    Serial.printf("живой тик: %lu\n", (unsigned long)millis());
  }
}
