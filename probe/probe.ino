#include <Wire.h>
const int pins[] = {0,1,2,3,4,5,6,7,8,9,10,20,21};
const int N = sizeof(pins)/sizeof(pins[0]);
void setup() {
  Serial.begin(115200);
  delay(2500);
}
void loop() {
  Serial.println("=== I2C pin-pair scan ===");
  int hits = 0;
  for (int i = 0; i < N; i++) for (int j = 0; j < N; j++) {
    if (i == j) continue;
    int sda = pins[i], scl = pins[j];
    pinMode(sda, INPUT); pinMode(scl, INPUT);
    // Bus needs pull-ups; skip pairs where lines idle low.
    if (!digitalRead(sda) || !digitalRead(scl)) continue;
    Wire.begin(sda, scl, 100000);
    Wire.setTimeOut(5);
    for (uint8_t a = 0x08; a < 0x78; a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) {
        Serial.printf("FOUND sda=%d scl=%d addr=0x%02X\n", sda, scl, a);
        hits++;
      }
    }
    Wire.end();
  }
  Serial.printf("=== done, %d hits ===\n", hits);
  delay(5000);
}
