#include "BluetoothSerial.h"
#include <Wire.h>
#include <Preferences.h>

BluetoothSerial SerialBT;
Preferences preferences;

// =====================================================
// GestureGlove: FLEX 47k + MPU6050 + Bluetooth
//
// Static/template gestures:
// STOP, FORWARD, HOLD, DOWN, LISTEN, OK
//
// Dynamic/gyro gestures:
// RALLY       = fist + circular/active motion
//
// Calibration is saved in ESP32 flash memory.
// r = reset saved calibration
//
// Serial commands:
// z = save ZERO + MPU neutral
// f = calibrate fist max bend
// s = save STOP template
// w = save FORWARD template
// h = save HOLD template
// d = save DOWN template
// e = save LISTEN template
// o = save OK template
// =====================================================

// ===== FLEX SENSOR PINS =====
const int THUMB_PIN  = 39; // большой, VN
const int INDEX_PIN  = 34; // указательный
const int MIDDLE_PIN = 35; // средний
const int RING_PIN   = 32; // безымянный
const int LITTLE_PIN = 33; // мизинец

const int SENSOR_COUNT = 5;

const int THUMB  = 0;
const int INDEX  = 1;
const int MIDDLE = 2;
const int RING   = 3;
const int LITTLE = 4;

const int pins[SENSOR_COUNT] = {
  THUMB_PIN,
  INDEX_PIN,
  MIDDLE_PIN,
  RING_PIN,
  LITTLE_PIN
};

const char* names[SENSOR_COUNT] = {
  "THUMB ",
  "INDEX ",
  "MIDDLE",
  "RING  ",
  "LITTLE"
};

// ===== MPU6050 =====
const int SDA_PIN = 21;
const int SCL_PIN = 22;

uint8_t MPU_ADDR = 0x68;
bool mpuFound = false;

int16_t axRaw, ayRaw, azRaw;
int16_t tempRaw;
int16_t gxRaw, gyRaw, gzRaw;

float ax, ay, az;
float gx, gy, gz;

float pitch = 0;
float roll = 0;

float neutralPitch = 0;
float neutralRoll = 0;

float deltaPitch = 0;
float deltaRoll = 0;

int zeroValue[SENSOR_COUNT];
int calMaxDelta[SENSOR_COUNT];

int rawValue[SENSOR_COUNT];
int deltaValue[SENSOR_COUNT];
int percentValue[SENSOR_COUNT];

struct GestureTemplate {
  const char* code;
  const char* speak;
  int flex[SENSOR_COUNT];
  float dPitch;
  float dRoll;
  bool saved;
};

GestureTemplate tplStop    = {"STOP",       "Стоп",                {0, 0, 0, 0, 0}, 0, 0, false};
GestureTemplate tplForward = {"FORWARD",    "Вперёд",              {0, 0, 0, 0, 0}, 0, 0, false};
GestureTemplate tplHold    = {"HOLD",       "Держать",             {0, 0, 0, 0, 0}, 0, 0, false};
GestureTemplate tplDown    = {"DOWN",       "Пригнись",            {0, 0, 0, 0, 0}, 0, 0, false};
GestureTemplate tplListen  = {"LISTEN",     "Слушай",              {0, 0, 0, 0, 0}, 0, 0, false};
GestureTemplate tplOk      = {"OK",         "Понял",               {0, 0, 0, 0, 0}, 0, 0, false};

GestureTemplate* templates[] = {
  &tplStop,
  &tplForward,
  &tplHold,
  &tplDown,
  &tplListen,
  &tplOk
};

const int TEMPLATE_COUNT = 6;

bool zeroSaved = false;
bool fistSaved = false;

const int MIN_DELTA_LIMIT = 8;

const int deadzone[SENSOR_COUNT] = {
  5, // THUMB
  5, // INDEX
  5, // MIDDLE
  5, // RING
  5  // LITTLE
};

const bool USE_THUMB = false;

const float WEIGHT_THUMB  = 0.0;
const float WEIGHT_INDEX  = 1.7;
const float WEIGHT_MIDDLE = 1.2;
const float WEIGHT_RING   = 1.0;
const float WEIGHT_LITTLE = 1.2;

const float PITCH_WEIGHT = 2.2;
const float ROLL_WEIGHT  = 1.7;

const int MAX_TEMPLATE_DISTANCE = 290;
const int MIN_DISTANCE_GAP = 18;

// STOP должен уверенно сбрасывать систему.
// Если рука похожа на сохранённый STOP и почти не двигается,
// возвращаем STOP даже если рядом есть похожий LISTEN.
const int STOP_FORCE_DISTANCE = 160;
const float STOP_STILL_GYRO_LIMIT = 60.0;

// RALLY = кулак + круговое движение.
const float RALLY_GYRO_LIMIT = 120.0;
const int RALLY_REQUIRED_COUNT = 2;

int rallyMotionCount = 0;

String lastRawCommand = "";
String stableCommand = "";

int sameCommandCount = 0;
const int REQUIRED_STABLE_COUNT = 3;

unsigned long lastPrintTime = 0;
const unsigned long DEBUG_PRINT_INTERVAL = 800;

unsigned long lastCommandTime = 0;
const unsigned long COMMAND_COOLDOWN_MS = 1200;

bool readyForNewCommand = true;

// ===== FLASH SAVE / LOAD =====
const char* PREF_NAMESPACE = "gg_cal";
const char* PREF_KEY = "data";
const uint32_t CAL_MAGIC = 0x47474C56; // "GGLV"
const uint16_t CAL_VERSION = 6;        // incremented because COME removed

struct SavedTemplateData {
  int flex[SENSOR_COUNT];
  float dPitch;
  float dRoll;
  bool saved;
};

struct SavedCalibrationData {
  uint32_t magic;
  uint16_t version;
  bool zeroSaved;
  bool fistSaved;
  int zeroValue[SENSOR_COUNT];
  int calMaxDelta[SENSOR_COUNT];
  float neutralPitch;
  float neutralRoll;
  SavedTemplateData tpl[TEMPLATE_COUNT];
};

float angleDiff(float a, float b) {
  float diff = a - b;
  while (diff > 180.0) diff -= 360.0;
  while (diff < -180.0) diff += 360.0;
  return diff;
}

int readAvg(int pin, int n = 18) {
  long sum = 0;
  for (int i = 0; i < n; i++) {
    sum += analogRead(pin);
    delay(2);
  }
  return sum / n;
}

int deltaToPercent(int delta, int maxD, int dz) {
  if (delta < dz) return 0;
  if (maxD <= dz) return 0;

  long percent = (long)(delta - dz) * 100L / (maxD - dz);
  if (percent < 0) percent = 0;
  if (percent > 100) percent = 100;
  return percent;
}

float gyroPower() {
  return abs(gx) + abs(gy) + abs(gz);
}

bool testAddress(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

void writeMPU(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

bool readMPU() {
  if (!mpuFound) return false;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;

  Wire.requestFrom(MPU_ADDR, (uint8_t)14);
  if (Wire.available() < 14) return false;

  axRaw = (Wire.read() << 8) | Wire.read();
  ayRaw = (Wire.read() << 8) | Wire.read();
  azRaw = (Wire.read() << 8) | Wire.read();

  tempRaw = (Wire.read() << 8) | Wire.read();

  gxRaw = (Wire.read() << 8) | Wire.read();
  gyRaw = (Wire.read() << 8) | Wire.read();
  gzRaw = (Wire.read() << 8) | Wire.read();

  ax = axRaw / 16384.0;
  ay = ayRaw / 16384.0;
  az = azRaw / 16384.0;

  gx = gxRaw / 131.0;
  gy = gyRaw / 131.0;
  gz = gzRaw / 131.0;

  roll = atan2(ay, az) * 180.0 / PI;
  pitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;

  deltaPitch = angleDiff(pitch, neutralPitch);
  deltaRoll = angleDiff(roll, neutralRoll);

  return true;
}

void initMPU() {
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  Serial.println("Scanning MPU6050...");

  if (testAddress(0x68)) {
    MPU_ADDR = 0x68;
    mpuFound = true;
    Serial.println("MPU6050 found at 0x68");
  } else if (testAddress(0x69)) {
    MPU_ADDR = 0x69;
    mpuFound = true;
    Serial.println("MPU6050 found at 0x69");
  } else {
    mpuFound = false;
    Serial.println("MPU6050 NOT found.");
    Serial.println("Check: VCC=3V3, GND, SDA=21, SCL=22");
    return;
  }

  writeMPU(0x6B, 0x00);
  delay(100);

  writeMPU(0x1C, 0x00);
  writeMPU(0x1B, 0x00);

  Serial.println("MPU6050 initialized.");
}

void saveNeutralMPU() {
  float sumPitch = 0;
  float sumRoll = 0;
  const int samples = 30;

  for (int i = 0; i < samples; i++) {
    readMPU();
    sumPitch += pitch;
    sumRoll += roll;
    delay(30);
  }

  neutralPitch = sumPitch / samples;
  neutralRoll = sumRoll / samples;

  Serial.println();
  Serial.println("MPU neutral saved:");
  Serial.print("neutralPitch = ");
  Serial.println(neutralPitch, 1);
  Serial.print("neutralRoll  = ");
  Serial.println(neutralRoll, 1);
  Serial.println();
}

void updateValues() {
  for (int i = 0; i < SENSOR_COUNT; i++) {
    rawValue[i] = readAvg(pins[i]);
    int delta = rawValue[i] - zeroValue[i];
    if (delta < 0) delta = 0;
    deltaValue[i] = delta;
    percentValue[i] = deltaToPercent(delta, calMaxDelta[i], deadzone[i]);
  }
  readMPU();
}

void printInstructions() {
  Serial.println("Gesture glove 47k + MPU6050: 7 gestures (6 static + RALLY) + saved calibration");
  Serial.println();
  Serial.println("Bluetooth device name: GestureGlove");
  Serial.println();
  Serial.println("Static template commands:");
  Serial.println("r = RESET saved calibration in flash");
  Serial.println("z = save OPEN hand as ZERO + MPU neutral");
  Serial.println("f = calibrate FIST max bend");
  Serial.println("s = save STOP template");
  Serial.println("w = save FORWARD template");
  Serial.println("h = save HOLD template");
  Serial.println("d = save DOWN template");
  Serial.println("e = save LISTEN template");
  Serial.println("o = save OK template");
  Serial.println();
  Serial.println("Dynamic gestures:");
  Serial.println("RALLY      = fist + circular hand motion");
  Serial.println();
  Serial.println("Correct order:");
  Serial.println("1. NEUTRAL open hand, wrist straight -> send z");
  Serial.println("2. FIST -> send f and hold 5 seconds");
  Serial.println("3. STOP open palm -> send s and hold 2 seconds");
  Serial.println("4. FORWARD one finger -> send w and hold 2 seconds");
  Serial.println("5. HOLD fist -> send h and hold 2 seconds");
  Serial.println("6. DOWN open palm facing down -> send d and hold 2 seconds");
  Serial.println("7. LISTEN palm near ear -> send e and hold 2 seconds");
  Serial.println("8. OK index bent/ring shape, other fingers straight -> send o and hold 2 seconds");
  Serial.println();
  Serial.println("Use gestures like this: STOP -> command -> STOP -> command");
  Serial.println("Calibration is auto-saved after z/f/template commands.");
  Serial.println();
}

void resetTemplates() {
  for (int i = 0; i < TEMPLATE_COUNT; i++) {
    templates[i]->saved = false;
  }
}

void resetDynamicCounters() {
  rallyMotionCount = 0;
}

void copyRuntimeToSaved(SavedCalibrationData &data) {
  data.magic = CAL_MAGIC;
  data.version = CAL_VERSION;
  data.zeroSaved = zeroSaved;
  data.fistSaved = fistSaved;

  for (int i = 0; i < SENSOR_COUNT; i++) {
    data.zeroValue[i] = zeroValue[i];
    data.calMaxDelta[i] = calMaxDelta[i];
  }

  data.neutralPitch = neutralPitch;
  data.neutralRoll = neutralRoll;

  for (int t = 0; t < TEMPLATE_COUNT; t++) {
    for (int i = 0; i < SENSOR_COUNT; i++) {
      data.tpl[t].flex[i] = templates[t]->flex[i];
    }

    data.tpl[t].dPitch = templates[t]->dPitch;
    data.tpl[t].dRoll = templates[t]->dRoll;
    data.tpl[t].saved = templates[t]->saved;
  }
}

void copySavedToRuntime(SavedCalibrationData &data) {
  zeroSaved = data.zeroSaved;
  fistSaved = data.fistSaved;

  for (int i = 0; i < SENSOR_COUNT; i++) {
    zeroValue[i] = data.zeroValue[i];
    calMaxDelta[i] = data.calMaxDelta[i];
  }

  neutralPitch = data.neutralPitch;
  neutralRoll = data.neutralRoll;

  for (int t = 0; t < TEMPLATE_COUNT; t++) {
    for (int i = 0; i < SENSOR_COUNT; i++) {
      templates[t]->flex[i] = data.tpl[t].flex[i];
    }

    templates[t]->dPitch = data.tpl[t].dPitch;
    templates[t]->dRoll = data.tpl[t].dRoll;
    templates[t]->saved = data.tpl[t].saved;
  }
}

void saveCalibrationToFlash() {
  SavedCalibrationData data;
  copyRuntimeToSaved(data);

  preferences.begin(PREF_NAMESPACE, false);
  preferences.putBytes(PREF_KEY, &data, sizeof(data));
  preferences.end();

  Serial.println("Calibration saved to ESP32 flash.");
}

bool loadCalibrationFromFlash() {
  preferences.begin(PREF_NAMESPACE, true);
  size_t len = preferences.getBytesLength(PREF_KEY);

  if (len != sizeof(SavedCalibrationData)) {
    preferences.end();
    Serial.println("No saved calibration found.");
    return false;
  }

  SavedCalibrationData data;
  preferences.getBytes(PREF_KEY, &data, sizeof(data));
  preferences.end();

  if (data.magic != CAL_MAGIC || data.version != CAL_VERSION) {
    Serial.println("Saved calibration version mismatch. Please recalibrate.");
    return false;
  }

  copySavedToRuntime(data);
  resetDynamicCounters();
  lastRawCommand = "";
  stableCommand = "";
  sameCommandCount = 0;
  readyForNewCommand = true;

  Serial.println("Saved calibration loaded from ESP32 flash.");
  Serial.print("zeroSaved = ");
  Serial.println(zeroSaved ? "YES" : "NO");
  Serial.print("fistSaved = ");
  Serial.println(fistSaved ? "YES" : "NO");

  Serial.print("Templates: ");
  for (int i = 0; i < TEMPLATE_COUNT; i++) {
    Serial.print(templates[i]->code);
    Serial.print("=");
    Serial.print(templates[i]->saved ? "OK" : "NO");
    Serial.print(" ");
  }
  Serial.println();

  return true;
}

void clearCalibrationFlash() {
  preferences.begin(PREF_NAMESPACE, false);
  preferences.clear();
  preferences.end();

  zeroSaved = false;
  fistSaved = false;
  resetTemplates();
  resetDynamicCounters();

  for (int i = 0; i < SENSOR_COUNT; i++) {
    zeroValue[i] = 0;
    calMaxDelta[i] = 0;
    rawValue[i] = 0;
    deltaValue[i] = 0;
    percentValue[i] = 0;
  }

  neutralPitch = 0;
  neutralRoll = 0;
  deltaPitch = 0;
  deltaRoll = 0;

  lastRawCommand = "";
  stableCommand = "";
  sameCommandCount = 0;
  readyForNewCommand = true;

  Serial.println("Saved calibration RESET. Now calibrate again: z -> f -> templates.");
}

void saveZero() {
  for (int i = 0; i < SENSOR_COUNT; i++) {
    zeroValue[i] = readAvg(pins[i], 35);
    calMaxDelta[i] = 0;
    percentValue[i] = 0;
    deltaValue[i] = 0;
  }

  saveNeutralMPU();

  zeroSaved = true;
  fistSaved = false;
  resetTemplates();
  resetDynamicCounters();

  lastRawCommand = "";
  stableCommand = "";
  sameCommandCount = 0;
  readyForNewCommand = true;

  Serial.println();
  Serial.println("OPEN hand saved as ZERO:");
  Serial.println("------------------------");

  for (int i = 0; i < SENSOR_COUNT; i++) {
    Serial.print(names[i]);
    Serial.print(" = ");
    Serial.println(zeroValue[i]);
  }

  Serial.println();
  Serial.println("Now make a fist, send f, and hold the fist for 5 seconds.");
  Serial.println();

  saveCalibrationToFlash();
}

void calibrateFist() {
  if (!zeroSaved) {
    Serial.println("ERROR: first open hand and send z.");
    return;
  }

  Serial.println();
  Serial.println("FIST calibration started.");
  Serial.println("Keep your fist closed for 5 seconds...");
  Serial.println();

  for (int i = 0; i < SENSOR_COUNT; i++) {
    calMaxDelta[i] = 0;
  }

  unsigned long startTime = millis();

  while (millis() - startTime < 5000) {
    for (int i = 0; i < SENSOR_COUNT; i++) {
      int raw = readAvg(pins[i], 10);
      int delta = raw - zeroValue[i];
      if (delta < 0) delta = 0;
      if (delta > calMaxDelta[i]) calMaxDelta[i] = delta;
    }
    delay(20);
  }

  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (calMaxDelta[i] < MIN_DELTA_LIMIT) {
      calMaxDelta[i] = MIN_DELTA_LIMIT;
    }
  }

  fistSaved = true;

  Serial.println("FIST calibration finished.");
  Serial.println();
  Serial.println("Finger\tZERO\tCAL_MAX");
  Serial.println("---------------------------");

  for (int i = 0; i < SENSOR_COUNT; i++) {
    Serial.print(names[i]);
    Serial.print("\t");
    Serial.print(zeroValue[i]);
    Serial.print("\t");
    Serial.println(calMaxDelta[i]);
  }

  Serial.println();
  Serial.println("Now save templates:");
  Serial.println("STOP    -> s");
  Serial.println("FORWARD -> w");
  Serial.println("HOLD    -> h");
  Serial.println("DOWN    -> d");
  Serial.println("LISTEN  -> e");
  Serial.println("OK      -> o");
  Serial.println();

  saveCalibrationToFlash();
}

void averageCurrentTemplate(GestureTemplate &tpl) {
  long sumFlex[SENSOR_COUNT];
  for (int i = 0; i < SENSOR_COUNT; i++) sumFlex[i] = 0;

  float sumPitch = 0;
  float sumRoll = 0;
  const int samples = 20;

  for (int s = 0; s < samples; s++) {
    updateValues();
    for (int i = 0; i < SENSOR_COUNT; i++) sumFlex[i] += percentValue[i];
    sumPitch += deltaPitch;
    sumRoll += deltaRoll;
    delay(80);
  }

  for (int i = 0; i < SENSOR_COUNT; i++) tpl.flex[i] = sumFlex[i] / samples;

  tpl.dPitch = sumPitch / samples;
  tpl.dRoll = sumRoll / samples;
  tpl.saved = true;
}

void printTemplate(GestureTemplate &tpl) {
  Serial.println();
  Serial.print(tpl.code);
  Serial.println(" TEMPLATE SAVED:");
  Serial.println("----------------");

  Serial.print("T=");
  Serial.print(tpl.flex[THUMB]);
  Serial.print("% ");
  Serial.print("I=");
  Serial.print(tpl.flex[INDEX]);
  Serial.print("% ");
  Serial.print("M=");
  Serial.print(tpl.flex[MIDDLE]);
  Serial.print("% ");
  Serial.print("R=");
  Serial.print(tpl.flex[RING]);
  Serial.print("% ");
  Serial.print("L=");
  Serial.print(tpl.flex[LITTLE]);
  Serial.println("%");

  Serial.print("dPitch=");
  Serial.print(tpl.dPitch, 1);
  Serial.print(" dRoll=");
  Serial.println(tpl.dRoll, 1);
  Serial.println();
}

void saveTemplate(GestureTemplate &tpl, const char* instruction) {
  if (!fistSaved) {
    Serial.println("ERROR: first calibrate fist with f.");
    return;
  }

  Serial.println();
  Serial.print("Saving ");
  Serial.print(tpl.code);
  Serial.println(" template.");
  Serial.println(instruction);

  averageCurrentTemplate(tpl);
  printTemplate(tpl);
  saveCalibrationToFlash();

  // После сохранения шаблона сбрасываем состояние,
  // чтобы код не оставался в READY: NO после предыдущего жеста.
  resetDynamicCounters();
  lastRawCommand = "";
  stableCommand = "";
  sameCommandCount = 0;
  readyForNewCommand = true;
  lastCommandTime = 0;
}

bool isFistLike() {
  bool indexBent = percentValue[INDEX] >= 55;
  bool littleBent = percentValue[LITTLE] >= 35;
  bool middleOrRingBent = percentValue[MIDDLE] >= 30 || percentValue[RING] >= 25;
  return indexBent && littleBent && middleOrRingBent;
}

void updateDynamicCounters() {
  float gp = gyroPower();

  if (isFistLike() && gp >= RALLY_GYRO_LIMIT) {
    rallyMotionCount++;
  } else if (rallyMotionCount > 0) {
    rallyMotionCount--;
  }

  if (rallyMotionCount > 10) rallyMotionCount = 10;
}

int distanceToTemplate(GestureTemplate &tpl) {
  float dist = 0;

  if (USE_THUMB) dist += abs(percentValue[THUMB] - tpl.flex[THUMB]) * WEIGHT_THUMB;

  dist += abs(percentValue[INDEX]  - tpl.flex[INDEX])  * WEIGHT_INDEX;
  dist += abs(percentValue[MIDDLE] - tpl.flex[MIDDLE]) * WEIGHT_MIDDLE;
  dist += abs(percentValue[RING]   - tpl.flex[RING])   * WEIGHT_RING;
  dist += abs(percentValue[LITTLE] - tpl.flex[LITTLE]) * WEIGHT_LITTLE;

  dist += abs(angleDiff(deltaPitch, tpl.dPitch)) * PITCH_WEIGHT;
  dist += abs(angleDiff(deltaRoll, tpl.dRoll)) * ROLL_WEIGHT;

  return (int)dist;
}

bool allTemplatesSaved() {
  for (int i = 0; i < TEMPLATE_COUNT; i++) {
    if (!templates[i]->saved) return false;
  }
  return true;
}

String recognizeTemplateCommand() {
  if (!allTemplatesSaved()) return "UNKNOWN";

  int bestIndex = -1;
  int bestDistance = 9999;
  int secondDistance = 9999;

  for (int i = 0; i < TEMPLATE_COUNT; i++) {
    int d = distanceToTemplate(*templates[i]);
    if (d < bestDistance) {
      secondDistance = bestDistance;
      bestDistance = d;
      bestIndex = i;
    } else if (d < secondDistance) {
      secondDistance = d;
    }
  }

  if (bestIndex < 0) return "UNKNOWN";
  if (bestDistance > MAX_TEMPLATE_DISTANCE) return "UNKNOWN";
  if ((secondDistance - bestDistance) < MIN_DISTANCE_GAP) return "UNKNOWN";

  return String(templates[bestIndex]->code);
}

String recognizeCommand() {
  updateDynamicCounters();

  if (rallyMotionCount >= RALLY_REQUIRED_COUNT) return "RALLY";

  // Приоритетный STOP: нужен, чтобы легко выйти из READY: NO.
  // Это помогает, когда STOP и LISTEN находятся близко по расстоянию.
  if (allTemplatesSaved() && tplStop.saved) {
    int dStop = distanceToTemplate(tplStop);

    if (dStop <= STOP_FORCE_DISTANCE && gyroPower() <= STOP_STILL_GYRO_LIMIT) {
      return "STOP";
    }
  }

  return recognizeTemplateCommand();
}

String phraseForCommand(String command) {
  if (command == "RALLY") return "Сбор";
  for (int i = 0; i < TEMPLATE_COUNT; i++) {
    if (command == String(templates[i]->code)) return String(templates[i]->speak);
  }

  return "";
}

void sendCommandToPhone(String command) {
  String phrase = phraseForCommand(command);
  if (phrase.length() == 0) return;

  Serial.println("=================================");
  Serial.print("COMMAND: ");
  Serial.println(command);
  Serial.print("SPEAK: ");
  Serial.println(phrase);
  Serial.println("=================================");

  SerialBT.println(phrase);
}

const char* fingerState(int finger) {
  if (percentValue[finger] <= 35) return "S";
  if (percentValue[finger] >= 55) return "B";
  return "M";
}

void printDebug(String rawCommand) {
  Serial.println("--------------------------------------------------");

  Serial.print("RAW_COMMAND: ");
  Serial.println(rawCommand);

  Serial.print("READY: ");
  if (readyForNewCommand) Serial.println("YES");
  else Serial.println("NO, waiting for STOP");

  Serial.print("STATE: ");
  Serial.print("T=");
  Serial.print(fingerState(THUMB));
  Serial.print(" I=");
  Serial.print(fingerState(INDEX));
  Serial.print(" M=");
  Serial.print(fingerState(MIDDLE));
  Serial.print(" R=");
  Serial.print(fingerState(RING));
  Serial.print(" L=");
  Serial.println(fingerState(LITTLE));

  Serial.print("PERCENT: ");
  Serial.print("T=");
  Serial.print(percentValue[THUMB]);
  Serial.print("% ");
  Serial.print("I=");
  Serial.print(percentValue[INDEX]);
  Serial.print("% ");
  Serial.print("M=");
  Serial.print(percentValue[MIDDLE]);
  Serial.print("% ");
  Serial.print("R=");
  Serial.print(percentValue[RING]);
  Serial.print("% ");
  Serial.print("L=");
  Serial.print(percentValue[LITTLE]);
  Serial.println("%");

  Serial.print("MPU: ");
  Serial.print("pitch=");
  Serial.print(pitch, 1);
  Serial.print(" roll=");
  Serial.print(roll, 1);
  Serial.print(" dPitch=");
  Serial.print(deltaPitch, 1);
  Serial.print(" dRoll=");
  Serial.println(deltaRoll, 1);

  Serial.print("GYRO: ");
  Serial.print("gx=");
  Serial.print(gx, 1);
  Serial.print(" gy=");
  Serial.print(gy, 1);
  Serial.print(" gz=");
  Serial.print(gz, 1);
  Serial.print(" power=");
  Serial.println(gyroPower(), 1);

  Serial.print("DYNAMIC: ");
  Serial.print("RALLY_COUNT=");
  Serial.print(rallyMotionCount);
  Serial.println();

  Serial.print("DISTANCE: ");
  for (int i = 0; i < TEMPLATE_COUNT; i++) {
    Serial.print(templates[i]->code);
    Serial.print("=");
    if (templates[i]->saved) Serial.print(distanceToTemplate(*templates[i]));
    else Serial.print("999");
    Serial.print(" ");
  }
  Serial.println();
  Serial.println();
}

void processCommand(String rawCommand) {
  if (rawCommand == lastRawCommand) {
    sameCommandCount++;
  } else {
    lastRawCommand = rawCommand;
    sameCommandCount = 1;
  }

  if (sameCommandCount < REQUIRED_STABLE_COUNT) return;

  unsigned long now = millis();
  if (now - lastCommandTime < COMMAND_COOLDOWN_MS) return;
  if (rawCommand == "UNKNOWN") return;

  if (rawCommand == "STOP") {
    if (stableCommand != "STOP") {
      stableCommand = "STOP";
      sendCommandToPhone("STOP");
      lastCommandTime = now;
    }
    readyForNewCommand = true;
    resetDynamicCounters();
    return;
  }

  if (!readyForNewCommand) return;

  stableCommand = rawCommand;
  sendCommandToPhone(rawCommand);
  readyForNewCommand = false;
  lastCommandTime = now;
  resetDynamicCounters();
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("Starting Bluetooth...");
  SerialBT.begin("GestureGlove");
  Serial.println("Bluetooth started.");
  Serial.println("Find device: GestureGlove");

  analogReadResolution(12);

  analogSetPinAttenuation(THUMB_PIN, ADC_11db);
  analogSetPinAttenuation(INDEX_PIN, ADC_11db);
  analogSetPinAttenuation(MIDDLE_PIN, ADC_11db);
  analogSetPinAttenuation(RING_PIN, ADC_11db);
  analogSetPinAttenuation(LITTLE_PIN, ADC_11db);

  initMPU();

  for (int i = 0; i < SENSOR_COUNT; i++) {
    zeroValue[i] = 0;
    calMaxDelta[i] = 0;
    rawValue[i] = 0;
    deltaValue[i] = 0;
    percentValue[i] = 0;
  }

  loadCalibrationFromFlash();
  printInstructions();
}

void loop() {
  if (Serial.available()) {
    char cmd = Serial.read();

    if (cmd == 'r' || cmd == 'R') clearCalibrationFlash();

    if (cmd == 'z' || cmd == 'Z') saveZero();
    if (cmd == 'f' || cmd == 'F') calibrateFist();

    if (cmd == 's' || cmd == 'S') saveTemplate(tplStop, "Show STOP: open palm, wrist straight. Hold for 2 seconds...");
    if (cmd == 'w' || cmd == 'W') saveTemplate(tplForward, "Show FORWARD: index forward, other fingers bent. Hold for 2 seconds...");
    if (cmd == 'h' || cmd == 'H') saveTemplate(tplHold, "Show HOLD: fist, wrist straight. Hold for 2 seconds...");
    if (cmd == 'd' || cmd == 'D') saveTemplate(tplDown, "Show DOWN: open palm facing down. Hold for 2 seconds...");
    if (cmd == 'e' || cmd == 'E') saveTemplate(tplListen, "Show LISTEN: open palm near ear. Hold for 2 seconds...");
    if (cmd == 'o' || cmd == 'O') saveTemplate(tplOk, "Show OK: index bent like OK/ring, other fingers mostly straight. Hold for 2 seconds...");
  }

  if (!mpuFound) {
    Serial.println("MPU6050 not found. Check wiring.");
    delay(1000);
    return;
  }

  if (!zeroSaved) {
    Serial.println("Send z with open hand and wrist straight.");
    delay(1000);
    return;
  }

  if (!fistSaved) {
    Serial.println("Send f while holding fist.");
    delay(1000);
    return;
  }

  updateValues();

  String rawCommand = recognizeCommand();
  processCommand(rawCommand);

  if (millis() - lastPrintTime >= DEBUG_PRINT_INTERVAL) {
    printDebug(rawCommand);
    lastPrintTime = millis();
  }

  delay(90);
}
