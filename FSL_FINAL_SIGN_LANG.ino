// ================================================================
//  FSL ONE-HAND GESTURE RECOGNIZER  — Auto Boot, EEPROM Calibration
//
//  On every boot:
//    - Loads calibration from EEPROM automatically
//    - Starts live gesture detection immediately
//    - No serial commands needed
//
//  If no calibration is saved, it halts with an error message.
//  Use the CALIBRATOR sketch to calibrate and save first.
//
//  Active fingers for matching: PINKY . MIDDLE . INDEX (3 fingers)
//  Ring (F2/pin 35) and Thumb (F5/pin 36) are excluded (defective).
//
//  EEPROM Layout (must match calibrator sketch):
//    Offset 0-1   : Magic number (0xCAFE)
//    Offset 2-21  : flatValues[5]
//    Offset 22-41 : halfValues[5]
//    Offset 42-61 : bentValues[5]
//
//  PAUSE GESTURE: Pinky=FLAT, Middle=FLAT, Index=BENT
//    Hold this gesture to PAUSE detection (no phrases will trigger).
//    Hold it again to RESUME detection.
// ================================================================

#include <EEPROM.h>
#include <WiFi.h>
#include <HTTPClient.h>

const char* ssid     = "KurtTyler";
const char* password = "Pandemaca0";
const char* apiURL   = "http://192.168.1.3:5000/api/transcript";

// --- EEPROM Configuration ---
#define EEPROM_SIZE    64
#define EEPROM_MAGIC   0xCAFE
#define ADDR_MAGIC     0
#define ADDR_FLAT      2
#define ADDR_HALF      22
#define ADDR_BENT      42

// --- Pin Definitions ---
const int flexPins[5]      = { 32, 35, 34, 39, 36 };
//                              Pinky Ring Mid  Idx  Thumb
const char* fingerNames[5] = { "Pinky", "Ring", "Middle", "Index", "Thumb" };

bool wifiConnected = false;
// Active matching slots -> flexPins[] indices: 0=Pinky, 2=Middle, 3=Index
const int MATCH_COUNT            = 3;
const int matchSlot[MATCH_COUNT] = { 0, 2, 3 };

// --- Calibration Values ---
int flatValues[5];
int halfValues[5];
int bentValues[5];

// --- Computed Thresholds ---
int flatHalfThresh[5];
int halfBentThresh[5];

// --- Finger State ---
enum FingerState { FLAT, HALF, BENT, NONE };
const char* stateNames[4] = { "FLAT", "HALF", "BENT", "NONE" };

// --- Gesture Struct ---
struct Gesture {
  const char* phrase;
  const char* description;
  FingerState states[MATCH_COUNT];  // [PINKY, MIDDLE, INDEX]
  bool        isPause;              // true = toggles pause, never fires as a phrase
};

// --- Gesture Table ---
//  Finger order: Pinky . Middle . Index
//
//  PAUSE gesture is listed FIRST — it is always checked before any phrase,
//  even while detection is paused, so it can toggle back.
const int GESTURE_COUNT = 18;
Gesture gestures[GESTURE_COUNT] = {
  // --- PAUSE (must be first) ---
  { "Pause",               "Bend Index only",               { FLAT, FLAT, BENT }, true  },

  // --- PHRASE GESTURES ---
  { "Kamusta",             "Wave / open hand",              { FLAT, FLAT, FLAT }, false },
  { "Mahal Kita",          "Middle bent",                   { FLAT, BENT, FLAT }, false },
  { "Bakit",               "Middle + Index bent",           { FLAT, BENT, BENT }, false },
  { "Pasensya",            "All active fingers bent",       { BENT, BENT, BENT }, false },
  { "Kyle",                "Letter F sign",                 { FLAT, FLAT, HALF }, false },
  { "Regulus",             "Letter X sign",                 { BENT, BENT, HALF }, false },
  { "Kami ay mga",         "Bent Pinky + Middle",           { BENT, BENT, FLAT }, false },
  { "Studyante sa UC",     "Peace sign (Middle+Index up)",  { BENT, FLAT, FLAT }, false },

  // --- WEB BASE (matched server-side, not by sensor) ---
  { "Mabuti",                "WEB BASE",  { NONE, NONE, NONE }, false },
  { "Ayos lang",             "WEB BASE",  { NONE, NONE, NONE }, false },
  { "Oo",                    "WEB BASE",  { NONE, NONE, NONE }, false },
  { "Ang pangalan ko ay si", "WEB BASE",  { NONE, NONE, NONE }, false },
  { "San ka nakatira?",      "WEB BASE",  { NONE, NONE, NONE }, false },
  { "Kamusta ka?",           "WEB BASE",  { NONE, NONE, NONE }, false },
  { "Salamat",               "WEB BASE",  { NONE, NONE, NONE }, false },
  { "Siya ay si",            "WEB BASE",  { NONE, NONE, NONE }, false },
  { "Hindi",                 "WEB BASE",  { NONE, NONE, NONE }, false },
};

// --- Timing ---
const unsigned long HOLD_MS       = 300;   // ms a gesture must be held to trigger
const unsigned long LIVE_INTERVAL = 150;   // ms between sensor reads
const unsigned long COOLDOWN_MS   = 1500;  // ms before same gesture re-triggers

// --- Live Mode State ---
unsigned long lastLiveRead    = 0;
int           lastMatchIndex  = -1;
unsigned long matchStartTime  = 0;
unsigned long lastTriggerTime = 0;
int           lastTriggered   = -1;

// --- Pause State ---
bool gesturePaused = false;

// ================================================================
//  EEPROM LOAD
// ================================================================
bool loadCalibrationFromEEPROM() {
  uint16_t magic = 0;
  EEPROM.get(ADDR_MAGIC, magic);
  if (magic != EEPROM_MAGIC) return false;

  for (int i = 0; i < 5; i++) {
    EEPROM.get(ADDR_FLAT + i * sizeof(int), flatValues[i]);
    EEPROM.get(ADDR_HALF + i * sizeof(int), halfValues[i]);
    EEPROM.get(ADDR_BENT + i * sizeof(int), bentValues[i]);
  }
  return true;
}

// ================================================================
//  COMPUTE THRESHOLDS
// ================================================================
void computeThresholds() {
  for (int i = 0; i < 5; i++) {
    int lo, hi;

    lo = min(flatValues[i], halfValues[i]);
    hi = max(flatValues[i], halfValues[i]);
    flatHalfThresh[i] = (lo + hi) / 2;

    lo = min(halfValues[i], bentValues[i]);
    hi = max(halfValues[i], bentValues[i]);
    halfBentThresh[i] = (lo + hi) / 2;
  }
}

// ================================================================
//  FINGER STATE & GESTURE MATCHING
// ================================================================
FingerState getFingerState(int idx) {
  int raw          = analogRead(flexPins[idx]);
  bool bentIsHigher = (bentValues[idx] > flatValues[idx]);

  if (bentIsHigher) {
    if (raw <= flatHalfThresh[idx]) return FLAT;
    if (raw <= halfBentThresh[idx]) return HALF;
    return BENT;
  } else {
    if (raw >= flatHalfThresh[idx]) return FLAT;
    if (raw >= halfBentThresh[idx]) return HALF;
    return BENT;
  }
}

void readActiveStates(FingerState states[MATCH_COUNT]) {
  for (int s = 0; s < MATCH_COUNT; s++) {
    states[s] = getFingerState(matchSlot[s]);
  }
}

int matchGesture(FingerState states[MATCH_COUNT]) {
  for (int i = 0; i < GESTURE_COUNT; i++) {
    bool match = true;
    for (int f = 0; f < MATCH_COUNT; f++) {
      if (states[f] != gestures[i].states[f]) { match = false; break; }
    }
    if (match) return i;
  }
  return -1;
}

// ================================================================
//  LIVE MODE TICK
//
//  Pause logic:
//    - Pause gesture (isPause=true) is ALWAYS checked, even while paused.
//    - When held and triggered, it TOGGLES gesturePaused on/off.
//    - While gesturePaused=true, all phrase gestures are silently suppressed.
// ================================================================
void tickLiveMode() {
  unsigned long now = millis();
  if (now - lastLiveRead < LIVE_INTERVAL) return;
  lastLiveRead = now;

  FingerState states[MATCH_COUNT];
  readActiveStates(states);
  int idx = matchGesture(states);

  if (idx == lastMatchIndex) {
    if (lastMatchIndex >= 0) {
      unsigned long heldFor  = now - matchStartTime;
      bool cooldownOk = (lastTriggered != idx) ||
                        ((now - lastTriggerTime) >= COOLDOWN_MS);

      if (heldFor >= HOLD_MS && cooldownOk) {

        if (gestures[idx].isPause) {
          // --- TOGGLE PAUSE ---
          gesturePaused = !gesturePaused;
          if (gesturePaused) {
            Serial.println("[PAUSED] Gesture detection paused.");
            Serial.println("  -> Hold Pause gesture again to resume.");
          } else {
            Serial.println("[RESUMED] Gesture detection resumed.");
          }

        } else if (!gesturePaused) {
          // --- FIRE PHRASE (only when not paused) ---
          Serial.print("[GESTURE] ");
          Serial.println(gestures[idx].phrase);
          sendPhraseToAPI(gestures[idx].phrase);
        }
        // Paused + non-pause gesture = silently ignored

        lastTriggered   = idx;
        lastTriggerTime = now;
      }
    }
  } else {
    lastMatchIndex = idx;
    matchStartTime = now;
  }
}

void sendPhraseToAPI(const char* phrase) {
  if (!wifiConnected) return;  // Skip if offline
  
  HTTPClient http;
  http.begin(apiURL);
  http.addHeader("Content-Type", "application/json");
  String payload = "{\"description\"😕"" + String(phrase) + "\"}";
  http.POST(payload);
  http.end();
}

// ================================================================
//  SETUP
// ================================================================
void setup() {
  Serial.begin(115200);
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  wifiConnected = true;
  EEPROM.begin(EEPROM_SIZE);

  Serial.println("=========================================");
  Serial.println("  FSL ONE-HAND GESTURE RECOGNIZER");
  Serial.println("  Auto-boot mode");
  Serial.println("  Active fingers: Pinky . Middle . Index");
  Serial.println("=========================================");

  // Load calibration — halt if not found
  if (!loadCalibrationFromEEPROM()) {
    Serial.println();
    Serial.println("[ERROR] No calibration found in EEPROM!");
    Serial.println("  -> Flash and run the CALIBRATOR sketch first.");
    Serial.println("  -> Perform: F -> H -> B -> E, then re-flash this sketch.");
    Serial.println();
    while (true) delay(1000);  // Halt forever
  }

  computeThresholds();

  Serial.println("[OK] Calibration loaded from EEPROM.");
  Serial.println();
  Serial.println("  PAUSE gesture: Pinky=FLAT  Middle=FLAT  Index=BENT");
  Serial.println("  Hold 300ms to pause / resume phrase detection.");
  Serial.println();
  Serial.println("[LIVE] Gesture detection running...");
  Serial.println("-----------------------------------------");

  // Reset live mode state
  lastMatchIndex  = -1;
  matchStartTime  = 0;
  lastTriggerTime = 0;
  lastTriggered   = -1;
  gesturePaused   = false;
}

// ================================================================
//  LOOP  — gesture detection only, no serial commands
// ================================================================
void loop() {
  tickLiveMode();
}