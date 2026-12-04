// Tries ST7789 pin combos; only the right one can draw. Read the number off the screen.
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <SPI.h>
const int F[] = {0, 1, 3, 4, 6};         // floating pins: SCK / SDA candidates
const int U[] = {2, 5, 7};               // pulled-up pins: CS / DC / RST candidates
const int OTHERS[] = {0,1,2,3,4,5,6,7,8,9,10};
const int Q[] = {2, 5, 7, 8, 9, 10};
const uint16_t COLS[] = {ST77XX_RED, ST77XX_GREEN, ST77XX_BLUE, ST77XX_MAGENTA, ST77XX_CYAN, ST77XX_YELLOW};
int idx;
void tryCombo(int n, int sck, int mosi, int cs, int dc) {
  for (int p : OTHERS) if (p != sck && p != mosi && p != cs && p != dc) { pinMode(p, OUTPUT); digitalWrite(p, HIGH); }
  SPI.end();
  SPI.begin(sck, -1, mosi, -1);
  Adafruit_ST7789 tft(&SPI, cs, dc, -1);
  tft.init(240, 320);
  tft.setSPISpeed(40000000);
  tft.setRotation(1);
  tft.fillScreen(COLS[n % 6]);
  tft.setTextColor(ST77XX_BLACK);
  tft.setTextSize(10);
  tft.setCursor(n < 10 ? 130 : n < 100 ? 100 : 70, 85);
  tft.print(n);
  Serial.printf("#%d sck=%d sda=%d cs=%d dc=%d\n", n, sck, mosi, cs, dc);
}
void setup() { Serial.begin(115200); }
void loop() {
  idx = 0;
  for (int sck : Q) for (int mosi : Q) {
    if (sck == mosi) continue;
    for (int dc : Q) {
      if (dc == sck || dc == mosi) continue;
      for (int ci = -1; ci < 6; ci++) {
        int cs = ci < 0 ? -1 : Q[ci];
        if (cs == sck || cs == mosi || cs == dc) continue;
        tryCombo(++idx, sck, mosi, cs, dc);
        delay(150);
      }
    }
  }
  Serial.println("CYCLE DONE");
}
