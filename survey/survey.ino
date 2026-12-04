const int ALL[] = {0,1,2,3,4,5,6,7,8,9,10,20,21};
void setup() { Serial.begin(115200); }
void loop() {
  delay(2000);
  Serial.println("SURVEY START");
  for (int p : ALL) pinMode(p, INPUT);
  for (int p : ALL) {
    pinMode(p, INPUT_PULLUP); delay(2); int u = digitalRead(p);
    pinMode(p, INPUT_PULLDOWN); delay(2); int d = digitalRead(p);
    // analog level with no pull
    pinMode(p, INPUT); delay(2);
    int mv = (p <= 4) ? analogReadMilliVolts(p) : -1;
    pinMode(p, INPUT);
    Serial.printf("GPIO%-2d up=%d down=%d %s mv=%d\n", p, u, d,
      (u && d) ? "EXT-HIGH" : (!u && !d) ? "EXT-LOW" : "float", mv);
  }
  Serial.println("links:");
  for (int a : ALL) {
    for (int p : ALL) pinMode(p, INPUT_PULLDOWN);
    pinMode(a, OUTPUT); digitalWrite(a, HIGH); delay(2);
    for (int b : ALL) if (b != a && digitalRead(b)) Serial.printf("  %d->%d high\n", a, b);
    for (int p : ALL) pinMode(p, INPUT_PULLUP);
    pinMode(a, OUTPUT); digitalWrite(a, LOW); delay(2);
    for (int b : ALL) if (b != a && !digitalRead(b)) Serial.printf("  %d->%d low\n", a, b);
    pinMode(a, INPUT);
  }
  for (int p : ALL) pinMode(p, INPUT);
  Serial.println("SURVEY DONE");
}
