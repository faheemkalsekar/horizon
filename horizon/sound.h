// Buzzer: a passive piezo between GPIO 3 and ground. Short tone sequences are stepped by a timer, so they
// keep their rhythm whatever the frame rate. Nothing here matters if no buzzer is fitted.
#include <esp_timer.h>

constexpr int BUZZER_PIN = 3;

struct Note { uint16_t hz, ms; };  // hz 0 = silence
// Louder things first: a sequence only interrupts one of the same or lower rank.
enum Tune : uint8_t { TUNE_TAP, TUNE_RADIO, TUNE_GOOD, TUNE_WARN, TUNE_SELECT, TUNE_GEAR, TUNE_CALL_50, TUNE_CALL_30,
                      TUNE_CALL_10, TUNE_ALARM, TUNE_STALL, TUNE_TOUCHDOWN, TUNE_HARD, TUNE_AWARD, TUNE_CRASH, TUNE_COUNT };
static constexpr Note TUNE_NOTES[] = {
    {1500, 12},                                                        // tap
    {2000, 25}, {0, 20}, {2400, 25},                                   // radio chirp
    {1319, 60}, {1760, 90},                                            // good
    {392, 90}, {0, 40}, {392, 90},                                     // warning
    {1175, 40}, {1568, 60},                                            // select
    {180, 60}, {0, 30}, {140, 90},                                     // gear locks
    {1000, 120},                                                       // 50 feet
    {1000, 80}, {0, 60}, {1000, 80},                                   // 30
    {1000, 60}, {0, 40}, {1000, 60}, {0, 40}, {1000, 60},              // 10
    {1047, 150}, {784, 150}, {1047, 150}, {784, 150},                  // master warning
    {880, 70}, {0, 50}, {880, 70}, {0, 50},                            // stall
    {150, 50}, {110, 70},                                              // touchdown
    {110, 220},                                                        // hard landing
    {1047, 80}, {1319, 80}, {1568, 80}, {2093, 160},                   // achievement
    {300, 100}, {220, 120}, {150, 160}, {90, 300},                     // crash
};
static constexpr uint8_t TUNE_LENGTH[TUNE_COUNT] = {1, 3, 2, 3, 2, 3, 1, 3, 5, 4, 4, 2, 1, 4, 4};
static_assert(sizeof TUNE_NOTES / sizeof TUNE_NOTES[0] == 42, "TUNE_LENGTH must add up to the notes");

static bool soundOn = true;
static esp_timer_handle_t soundTimer;
static const Note *volatile soundAt, *volatile soundEnd;
static volatile uint8_t soundRank;
static volatile bool soundBusy;

static void soundAdvance(void *) {
  const Note *note = soundAt;
  if (!note || note >= soundEnd) {
    ledcWriteTone(BUZZER_PIN, 0);
    soundBusy = false;
    return;
  }
  ledcWriteTone(BUZZER_PIN, note->hz);
  soundAt = note + 1;
  esp_timer_start_once(soundTimer, (uint64_t)note->ms * 1000);
}
static void soundBegin() {
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  ledcAttach(BUZZER_PIN, 1000, 10);
  ledcWriteTone(BUZZER_PIN, 0);
  const esp_timer_create_args_t args = {soundAdvance, nullptr, ESP_TIMER_TASK, "sound", false};
  esp_timer_create(&args, &soundTimer);
}
static void play(Tune tune) {
  if (!soundOn || !soundTimer || (soundBusy && tune < soundRank)) return;
  esp_timer_stop(soundTimer);  // no step can run while the sequence is swapped
  const Note *first = TUNE_NOTES;
  for (int k = 0; k < tune; k++) first += TUNE_LENGTH[k];
  soundAt = first;
  soundEnd = first + TUNE_LENGTH[tune];
  soundRank = tune;
  soundBusy = true;
  soundAdvance(nullptr);
}
static void soundOff() {
  if (!soundTimer) return;
  esp_timer_stop(soundTimer);
  soundBusy = false;
  ledcWriteTone(BUZZER_PIN, 0);
}
// Plays what the sim raised this frame (the most important one) and clears it.
static void playSimSounds(uint32_t &raised) {
  static constexpr struct { Sound event; Tune tune; } ORDER[] = {
      {SND_CRASH, TUNE_CRASH},     {SND_HARD, TUNE_HARD},       {SND_TOUCHDOWN, TUNE_TOUCHDOWN}, {SND_STALL, TUNE_STALL},
      {SND_ALARM, TUNE_ALARM},     {SND_CALL_10, TUNE_CALL_10}, {SND_CALL_30, TUNE_CALL_30},     {SND_CALL_50, TUNE_CALL_50},
      {SND_GEAR, TUNE_GEAR},       {SND_WARN, TUNE_WARN},       {SND_GOOD, TUNE_GOOD},           {SND_RADIO, TUNE_RADIO}};
  static uint32_t alarmNext;
  for (const auto &entry : ORDER) {
    if (!(raised & (1u << entry.event))) continue;
    if (entry.event == SND_STALL && soundBusy && soundRank == TUNE_STALL) break;  // already beeping
    if (entry.event == SND_ALARM) {  // every few seconds, not continuously
      if (millis() < alarmNext) continue;
      alarmNext = millis() + 4000;
    }
    play(entry.tune);
    break;
  }
  raised = 0;
}
