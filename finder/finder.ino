// Finds ST7789 wiring by reading its ID back over the bidirectional SDA line.
#include <Wire.h>
const int ALL[] = {0,1,2,3,4,5,6,7,8,9,10,20,21};
int P[13], NP = 0;
int mSda = -1, mScl = -1;

bool probeI2C(int sda, int scl) {
  pinMode(sda, INPUT); pinMode(scl, INPUT);
  if (!digitalRead(sda) || !digitalRead(scl)) return false;
  Wire.begin(sda, scl, 100000); Wire.setTimeOut(5);
  bool ok = false;
  for (uint8_t a : {0x68, 0x69}) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) ok = true; }
  Wire.end();
  return ok;
}

inline void clk(int sck) { delayMicroseconds(1); digitalWrite(sck, HIGH); delayMicroseconds(1); digitalWrite(sck, LOW); }

// send cmd with DC low, then read nbits; pull = INPUT_PULLUP / INPUT_PULLDOWN
uint32_t readCmd(int sck, int sda, uint8_t cmd, int nbits, int pull) {
  pinMode(sda, OUTPUT);
  for (int i = 7; i >= 0; i--) { digitalWrite(sda, (cmd >> i) & 1); clk(sck); }
  pinMode(sda, pull);
  uint32_t v = 0;
  for (int i = 0; i < nbits; i++) {
    delayMicroseconds(1); digitalWrite(sck, HIGH); delayMicroseconds(1);
    v = (v << 1) | digitalRead(sda);
    digitalWrite(sck, LOW);
  }
  return v;
}

// hi pin driven high, all other candidates low (CS/DC low). Logs any sign of a driver on sda.
int hits = 0;
void setLows(int sck, int sda, int hi, int level) {
  for (int i = 0; i < NP; i++) { int p = P[i]; if (p == sck || p == sda || p == hi) continue; digitalWrite(p, level); }
}
bool tryCfg(int sck, int sda, int hi, uint32_t &id, bool quick = false) {
  for (int i = 0; i < NP; i++) {
    int p = P[i];
    if (p == sck || p == sda) continue;
    pinMode(p, OUTPUT); digitalWrite(p, p == hi ? HIGH : LOW);
  }
  pinMode(sck, OUTPUT); digitalWrite(sck, LOW);
  delay(quick ? 2 : 10);
  uint32_t a = readCmd(sck, sda, 0x04, 32, INPUT_PULLUP);
  setLows(sck, sda, hi, HIGH); delayMicroseconds(5); setLows(sck, sda, hi, LOW); delayMicroseconds(5);
  uint32_t b = readCmd(sck, sda, 0x04, 32, INPUT_PULLDOWN);
  setLows(sck, sda, hi, HIGH); delayMicroseconds(5); setLows(sck, sda, hi, LOW); delayMicroseconds(5);
  uint32_t c = readCmd(sck, sda, 0x0A, 16, INPUT_PULLUP);
  id = a;
  if ((a != 0xFFFFFFFF || b != 0 || c != 0xFFFF) && hits < 40) {
    hits++;
    Serial.printf("act sck=%d sda=%d hi=%d up=%08lX down=%08lX pm=%04lX\n", sck, sda, hi, (unsigned long)a, (unsigned long)b, (unsigned long)c);
  }
  return a == b && a != 0 && a != 0xFFFFFFFF;
}

void setup() { Serial.begin(115200); }
void loop() {
  delay(2000);
  NP = 0; mSda = mScl = -1;
  Serial.println("SCAN START"); hits = 0;
  for (int s : ALL) for (int c : ALL) if (s != c && mSda < 0 && probeI2C(s, c)) { mSda = s; mScl = c; }
  Serial.printf("MPU on SDA=%d SCL=%d\n", mSda, mScl);
  for (int p : ALL) if (p != mSda && p != mScl) P[NP++] = p;

  for (int i = 0; i < NP; i++) for (int j = 0; j < NP; j++) {
    if (i == j) continue;
    int sck = P[i], sda = P[j];
    for (int k = -1; k < NP; k++) {
      int hi = k < 0 ? -1 : P[k];
      if (hi == sck || hi == sda) continue;
      uint32_t id;
      if (tryCfg(sck, sda, hi, id)) {
        Serial.printf("HIT sck=%d sda=%d rstHigh=%d id=%08lX\n", sck, sda, hi, (unsigned long)id);
        // which low pins matter (CS / DC)?
        for (int m = 0; m < NP; m++) {
          int p = P[m];
          if (p == sck || p == sda || p == hi) continue;
          // drive p high as well
          for (int q = 0; q < NP; q++) { int r = P[q]; if (r==sck||r==sda) continue; pinMode(r, OUTPUT); digitalWrite(r, (r==hi||r==p)?HIGH:LOW); }
          delay(8);
          uint32_t a = readCmd(sck, sda, 0x04, 32, INPUT_PULLUP), b = readCmd(sck, sda, 0x04, 32, INPUT_PULLDOWN);
          bool ok = a == b && a == id;
          if (!ok) Serial.printf("  needs-low pin %d (a=%08lX)\n", p, (unsigned long)a);
          // does holding p low matter for reset? test p LOW while hi pin LOW too
        }
        // does rst pin matter?
        if (hi >= 0) {
          uint32_t id2; bool ok = tryCfg(sck, sda, -1, id2);
          Serial.printf("  pin %d high required: %s\n", hi, ok ? "no" : "yes");
        }
      }
    }
  }
  Serial.println("SCAN DONE");
  for (int i = 0; i < NP; i++) pinMode(P[i], INPUT);
}
