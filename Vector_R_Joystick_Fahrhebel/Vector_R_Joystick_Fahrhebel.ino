// =============================================================================
// GripSwitch – Vector R + Joystick/Fahrhebel
// =============================================================================
// Griff:    Vector R
//           Taste 1 (Weiß)           → Pin 9
//           Taste 2 (Blau)           → Pin 10
//           Thumbstick-Taste (Orange)→ Pin 14
//           Taste 4 (Lila)           → Pin 15
//           Taste 5 (Grau)           → Pin 16
//           Thumbstick VRx (Grün)    → A0
//           Thumbstick VRy (Gelb)    → A1
// Unterbau: Joystick/Fahrhebel (2x AS5600 via TCA9548A I2C-Multiplexer)
//           X-Achse (Kanal 1) + Y-Achse (Kanal 0)
// Board:    Arduino Pro Micro (ATmega32U4)
// Library:  M.Heironimus Joystick Library
// =============================================================================

#include <Wire.h>
#include <EEPROM.h>
#include <Joystick.h>

// =============================================================================
// === GRIP-SPECIFIC: BUTTON PINS ===
// =============================================================================
#define BUTTON_1_PIN  9   // Taste 1 – Weiß
#define BUTTON_2_PIN  10  // Taste 2 – Blau
#define BUTTON_3_PIN  14  // Thumbstick-Taste – Orange (SW)
#define BUTTON_4_PIN  15  // Taste 4 – Lila
#define BUTTON_5_PIN  16  // Taste 5 – Grau

// Thumbstick Analogeingänge
#define THUMBSTICK_X_PIN  A0  // VRx – Grün
#define THUMBSTICK_Y_PIN  A1  // VRy – Gelb
// =============================================================================

// =============================================================================
// === GRIP-SPECIFIC: CALIBRATION TRIGGER BUTTONS ===
// =============================================================================
#define CAL_BTN_A  BUTTON_1_PIN
#define CAL_BTN_B  BUTTON_2_PIN
// =============================================================================

// =============================================================================
// === GRIP-SPECIFIC: HID CONFIGURATION ===
// =============================================================================
#define HID_BUTTON_COUNT  6   // 5 physische + 1 Kalibrierungs-Indikator
#define CAL_INDICATOR_BTN 5   // 0-basierter Index des Indikator-Buttons
// =============================================================================

// =============================================================================
// === MULTIPLEXER KANÄLE (2-Achs-Platine) ===
// =============================================================================
#define MUX_CH_X  1   // AS5600 X-Achse (Kanal 1)
#define MUX_CH_Y  0   // AS5600 Y-Achse (Kanal 0)
// =============================================================================

// --- AS5600 ---
#define AS5600_ADDR         0x36
#define AS5600_RAW_ANGLE_H  0x0C

// --- I2C Multiplexer (TCA9548A, Adresspins alle auf GND) ---
#define MUX_ADDR  0x70

// --- Filter ---
#define FILTER_SIZE 8

// --- EEPROM (2 AS5600-Achsen) ---
#define EEPROM_FLAG_ADDR   0
#define EEPROM_X_CENTER    1
#define EEPROM_X_MIN       3
#define EEPROM_X_MAX       5
#define EEPROM_Y_CENTER    7
#define EEPROM_Y_MIN       9
#define EEPROM_Y_MAX       11
#define EEPROM_VALID_FLAG  0xAB

// --- Kalibrierung Timings ---
#define CAL_ACTIVATE_MS  10000
#define CAL_CENTER_MS     5000
#define CAL_STOP_MS       5000

// --- HID Joystick ---
Joystick_ Joystick(
  JOYSTICK_DEFAULT_REPORT_ID,
  JOYSTICK_TYPE_GAMEPAD,
  HID_BUTTON_COUNT,   // Buttons
  0,                  // Hat Switches
  true,               // X   (AS5600 X-Achse)
  true,               // Y   (AS5600 Y-Achse)
  false,              // Z
  true,               // Rx  (Thumbstick VRx)
  true,               // Ry  (Thumbstick VRy)
  false,              // Rz
  false, false,
  false, false, false
);

// --- Kalibrierungswerte ---
int16_t xCenter = 2048, xMin = 0, xMax = 4095;
int16_t yCenter = 2048, yMin = 0, yMax = 4095;

// --- Filter ---
int xFilterBuffer[FILTER_SIZE]; int xFilterIndex = 0; long xFilterSum = 0;
int yFilterBuffer[FILTER_SIZE]; int yFilterIndex = 0; long yFilterSum = 0;

// --- Überlauf-Erkennung ---
int16_t xLastHw = 2048, xVirtual = 2048;
int16_t yLastHw = 2048, yVirtual = 2048;

// =============================================================================
// Multiplexer & AS5600
// =============================================================================
void selectMuxChannel(uint8_t channel) {
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << channel);
  Wire.endTransmission();
}

// Liest den aktuell gewählten MUX-Kanal, gibt Überlauf-korrigierten Wert zurück
int readVirtual(int16_t &lastHw, int16_t &virt) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(AS5600_RAW_ANGLE_H);
  if (Wire.endTransmission(false) != 0) return (int)virt;
  Wire.requestFrom(AS5600_ADDR, 2);
  if (Wire.available() < 2) return (int)virt;
  int raw = ((Wire.read() & 0x0F) << 8) | Wire.read();
  int16_t delta = (int16_t)((int16_t)raw - lastHw);
  if (delta >  2000) delta = (int16_t)(delta - 4096);
  if (delta < -2000) delta = (int16_t)(delta + 4096);
  lastHw  = (int16_t)raw;
  virt   += delta;
  return (int)virt;
}

int readFilteredX() {
  selectMuxChannel(MUX_CH_X);
  int raw = readVirtual(xLastHw, xVirtual);
  xFilterSum -= xFilterBuffer[xFilterIndex];
  xFilterBuffer[xFilterIndex] = raw;
  xFilterSum += raw;
  xFilterIndex = (xFilterIndex + 1) % FILTER_SIZE;
  return (int)(xFilterSum / FILTER_SIZE);
}

int readFilteredY() {
  selectMuxChannel(MUX_CH_Y);
  int raw = readVirtual(yLastHw, yVirtual);
  yFilterSum -= yFilterBuffer[yFilterIndex];
  yFilterBuffer[yFilterIndex] = raw;
  yFilterSum += raw;
  yFilterIndex = (yFilterIndex + 1) % FILTER_SIZE;
  return (int)(yFilterSum / FILTER_SIZE);
}

void initFilters() {
  int initX = (int)xVirtual;
  for (int i = 0; i < FILTER_SIZE; i++) xFilterBuffer[i] = initX;
  xFilterSum = (long)initX * FILTER_SIZE; xFilterIndex = 0;

  int initY = (int)yVirtual;
  for (int i = 0; i < FILTER_SIZE; i++) yFilterBuffer[i] = initY;
  yFilterSum = (long)initY * FILTER_SIZE; yFilterIndex = 0;
}

// =============================================================================
// EEPROM
// =============================================================================
void loadCalibration() {
  if (EEPROM.read(EEPROM_FLAG_ADDR) == EEPROM_VALID_FLAG) {
    EEPROM.get(EEPROM_X_CENTER, xCenter); EEPROM.get(EEPROM_X_MIN, xMin); EEPROM.get(EEPROM_X_MAX, xMax);
    EEPROM.get(EEPROM_Y_CENTER, yCenter); EEPROM.get(EEPROM_Y_MIN, yMin); EEPROM.get(EEPROM_Y_MAX, yMax);
  }
}

void saveCalibration() {
  EEPROM.put(EEPROM_X_CENTER, xCenter); EEPROM.put(EEPROM_X_MIN, xMin); EEPROM.put(EEPROM_X_MAX, xMax);
  EEPROM.put(EEPROM_Y_CENTER, yCenter); EEPROM.put(EEPROM_Y_MIN, yMin); EEPROM.put(EEPROM_Y_MAX, yMax);
  EEPROM.write(EEPROM_FLAG_ADDR, EEPROM_VALID_FLAG);
}

// =============================================================================
// Achsen-Mapping
// =============================================================================
int32_t mapAxis(int angle, int16_t center, int16_t minA, int16_t maxA) {
  if (angle <= center) {
    if (center == minA) return 0;
    return map((long)angle, minA, center, -32767, 0);
  } else {
    if (maxA == center) return 0;
    return map((long)angle, center, maxA, 0, 32767);
  }
}

// =============================================================================
// Kalibrierung
// =============================================================================
bool calButtonsHeld() {
  return (digitalRead(CAL_BTN_A) == LOW && digitalRead(CAL_BTN_B) == LOW);
}

void blinkIndicator(unsigned long intervalMs) {
  bool on = ((millis() / intervalMs) % 2 == 0);
  Joystick.setButton(CAL_INDICATOR_BTN, on ? 1 : 0);
  Joystick.sendState();
}

void runCalibration() {
  Joystick.setButton(CAL_INDICATOR_BTN, 1);
  Joystick.sendState();
  while (calButtonsHeld()) delay(10);

  unsigned long waitStart = millis();
  while (millis() - waitStart < 2000) { blinkIndicator(200); delay(10); }

  long xSum = 0, ySum = 0;
  int  samples = 0;
  unsigned long phaseStart = millis();
  while (millis() - phaseStart < CAL_CENTER_MS) {
    blinkIndicator(500);
    selectMuxChannel(MUX_CH_X); xSum += readVirtual(xLastHw, xVirtual);
    selectMuxChannel(MUX_CH_Y); ySum += readVirtual(yLastHw, yVirtual);
    samples++;
    delay(10);
  }
  xCenter = (int16_t)(xSum / samples); xMin = xCenter; xMax = xCenter;
  yCenter = (int16_t)(ySum / samples); yMin = yCenter; yMax = yCenter;

  Joystick.setButton(CAL_INDICATOR_BTN, 1);
  Joystick.sendState();

  unsigned long holdStart = 0;
  bool holding = false;
  while (true) {
    selectMuxChannel(MUX_CH_X); int rawX = readVirtual(xLastHw, xVirtual);
    if (rawX < xMin) xMin = rawX;
    if (rawX > xMax) xMax = rawX;
    selectMuxChannel(MUX_CH_Y); int rawY = readVirtual(yLastHw, yVirtual);
    if (rawY < yMin) yMin = rawY;
    if (rawY > yMax) yMax = rawY;

    if (calButtonsHeld()) {
      if (!holding) { holding = true; holdStart = millis(); }
      else if (millis() - holdStart >= CAL_STOP_MS) break;
    } else {
      holding = false;
    }
    Joystick.sendState();
    delay(10);
  }

  saveCalibration();
  initFilters();

  unsigned long confirmStart = millis();
  while (millis() - confirmStart < 1000) { blinkIndicator(100); delay(10); }

  Joystick.setButton(CAL_INDICATOR_BTN, 0);
  Joystick.sendState();
  while (calButtonsHeld()) delay(10);
}

// =============================================================================
// Überlauf-Tracking initialisieren (nach loadCalibration() aufrufen)
// Richtet den virtuellen Rohwert so aus, dass er zur gespeicherten Kalibrierung passt.
// =============================================================================
void initVirtualTracking() {
  int hw;
  // X-Achse
  selectMuxChannel(MUX_CH_X);
  Wire.beginTransmission(AS5600_ADDR); Wire.write(AS5600_RAW_ANGLE_H);
  Wire.endTransmission(false); Wire.requestFrom(AS5600_ADDR, 2);
  hw = (Wire.available() >= 2) ? (((Wire.read() & 0x0F) << 8) | Wire.read()) : 2048;
  { int16_t c0=(int16_t)hw, c1=(int16_t)(hw-4096), c2=(int16_t)(hw+4096), best=c0;
    if (abs((int)(c1-xCenter)) < abs((int)(best-xCenter))) best=c1;
    if (abs((int)(c2-xCenter)) < abs((int)(best-xCenter))) best=c2;
    xLastHw=(int16_t)hw; xVirtual=best; }
  // Y-Achse
  selectMuxChannel(MUX_CH_Y);
  Wire.beginTransmission(AS5600_ADDR); Wire.write(AS5600_RAW_ANGLE_H);
  Wire.endTransmission(false); Wire.requestFrom(AS5600_ADDR, 2);
  hw = (Wire.available() >= 2) ? (((Wire.read() & 0x0F) << 8) | Wire.read()) : 2048;
  { int16_t c0=(int16_t)hw, c1=(int16_t)(hw-4096), c2=(int16_t)(hw+4096), best=c0;
    if (abs((int)(c1-yCenter)) < abs((int)(best-yCenter))) best=c1;
    if (abs((int)(c2-yCenter)) < abs((int)(best-yCenter))) best=c2;
    yLastHw=(int16_t)hw; yVirtual=best; }
}

// =============================================================================
// Setup
// =============================================================================
void setup() {
  Wire.begin();

  pinMode(BUTTON_1_PIN, INPUT_PULLUP);
  pinMode(BUTTON_2_PIN, INPUT_PULLUP);
  pinMode(BUTTON_3_PIN, INPUT_PULLUP);
  pinMode(BUTTON_4_PIN, INPUT_PULLUP);
  pinMode(BUTTON_5_PIN, INPUT_PULLUP);

  Joystick.begin(false);
  Joystick.setXAxisRange(-32767, 32767);
  Joystick.setYAxisRange(-32767, 32767);
  Joystick.setRxAxisRange(-32767, 32767);
  Joystick.setRyAxisRange(-32767, 32767);

  loadCalibration();
  initVirtualTracking();
  initFilters();

  if (calButtonsHeld()) {
    unsigned long holdStart = millis();
    bool activated = false;
    while (calButtonsHeld()) {
      if (millis() - holdStart >= CAL_ACTIVATE_MS) { activated = true; break; }
      delay(10);
    }
    if (activated) runCalibration();
  }
}

// =============================================================================
// Hauptschleife
// =============================================================================
void loop() {
  static unsigned long calHoldStart = 0;
  static bool calHolding = false;

  if (calButtonsHeld()) {
    if (!calHolding) { calHolding = true; calHoldStart = millis(); }
    else if (millis() - calHoldStart >= CAL_ACTIVATE_MS) {
      runCalibration();
      calHolding = false;
    }
  } else {
    calHolding = false;
  }

  // AS5600-Achsen
  int xAngle = readFilteredX();
  int yAngle = readFilteredY();
  Joystick.setXAxis((int)constrain(mapAxis(xAngle, xCenter, xMin, xMax), -32767, 32767));
  Joystick.setYAxis((int)constrain(mapAxis(yAngle, yCenter, yMin, yMax), -32767, 32767));

  // Thumbstick-Achsen
  Joystick.setRxAxis(map(analogRead(THUMBSTICK_X_PIN), 0, 1023, -32767, 32767));
  Joystick.setRyAxis(map(analogRead(THUMBSTICK_Y_PIN), 0, 1023, -32767, 32767));

  // Taster
  Joystick.setButton(0, digitalRead(BUTTON_1_PIN) == LOW ? 1 : 0);
  Joystick.setButton(1, digitalRead(BUTTON_2_PIN) == LOW ? 1 : 0);
  Joystick.setButton(2, digitalRead(BUTTON_3_PIN) == LOW ? 1 : 0);
  Joystick.setButton(3, digitalRead(BUTTON_4_PIN) == LOW ? 1 : 0);
  Joystick.setButton(4, digitalRead(BUTTON_5_PIN) == LOW ? 1 : 0);
  Joystick.setButton(CAL_INDICATOR_BTN, 0);

  Joystick.sendState();
  delay(10);
}
