/*
  PSU CAN controller: Huawei R4850G2 and Emerson R48-2000e
  Board:  ESP32-C3 SuperMini
  CAN:    MCP2515 module (8 MHz crystal), 125 kbit/s, library autowp/arduino-mcp2515
  UI:     0.91" 128x32 SSD1306 OLED (U8g2) and a rotary encoder with button

  Controls
    Rotate        change the selected value (voltage or current)
    Short click   switch between voltage and current editing
    Long press    save to ESP32 flash and, if a PSU answers on CAN, to the PSU (offline values)
    Double click  output ON/OFF (the OFF state is not saved; the output is ON at boot)
  At boot, choose the PSU model with the encoder; after 5 s the last used model starts.
*/
#include <Arduino.h>
#include <SPI.h>
#include <mcp2515.h>        // autowp/arduino-mcp2515
#include <Wire.h>
#include <U8g2lib.h>
#include <Preferences.h>

// ---------------- Pins ----------------
// MCP2515 (SPI)
#define PIN_SCK   4
#define PIN_MISO  5
#define PIN_MOSI  6
#define PIN_CS    7
// OLED I2C
#define PIN_SDA   8
#define PIN_SCL   9
// Encoder
#define ENC_A     2   // CLK
#define ENC_B     3   // DT
#define ENC_SW    0

// ---------------- PSU model ----------------
const uint8_t M_EMERSON = 0;   // default on first boot
const uint8_t M_HUAWEI  = 1;
uint8_t model = M_EMERSON;

const uint32_t SELECT_MS = 5000;   // wait time on the model selection screen

// ---------------- Common ----------------
const uint32_t IDLE_MS    = 3000;   // no activity for this long => big idle screen
const uint32_t NC_MS      = 3000;   // no CAN messages for this long => NC
const uint32_t BLINK_MS   = 500;
const uint32_t LONG_PRESS = 1000;
const uint32_t DOUBLE_MS  = 500;    // max interval between two clicks = double click

// Limits, steps, storage - set by applyModel()
float V_MIN, V_MAX, V_STEP = 0.1;
float I_MIN, I_MAX, I_STEP = 0.5;
uint32_t sendInterval;
const char *NS_NAME, *KEY_V, *KEY_I;

// ---------------- Emerson R48-2000e (parameters from the Emerson program) ----------------
const float    EMR_RATED_A = 47.0;
const uint32_t EMR_ID      = 0x0607FF83;
const uint8_t  EMR_V_ON = 0x21, EMR_I_ON = 0x22, EMR_V_OFF = 0x24, EMR_I_OFF = 0x19;
// Output on/off (community, tested on the R48-xxxxe3 series):
//   ON:  03 F0 00 30 00 00 00 00     OFF: 03 F0 00 30 00 01 00 00
const uint8_t  EMR_OUT = 0x30;

// ---------------- Huawei R4850G2 ----------------
// 0x108180FE = command to the PSU with address 1 (alternative: 0x108080FE = all PSUs)
const uint32_t HW_ID_SET = 0x108180FE;
const uint32_t HW_ID_REQ = 0x108040FE;   // data request; the PSU answers with 0x1081407F
const uint8_t  HW_V_ON = 0x00, HW_V_OFF = 0x01, HW_I_ON = 0x03, HW_I_OFF = 0x04;
// Output on/off (community):
//   ON:  01 32 00 00 00 00 00 00     OFF: 01 32 00 01 00 00 00 00
const uint8_t  HW_OUT = 0x32;
// Reply to the data request: 0x1081407F frames, one signal per frame
// (byte 1 = signal id, bytes 4..7 = value, big-endian).
// The IDs and scaling below come from community documentation - check them on Serial against a multimeter.
const uint32_t HW_ID_RESP  = 0x1081407F;
const uint8_t  HW_SIG_VOUT = 0x75;   // output voltage = value / 1024
const uint8_t  HW_SIG_IOUT = 0x81;   // output current = value / 1000 (alternative: 0x82)

MCP2515 mcp(PIN_CS);
U8G2_SSD1306_128X32_UNIVISION_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
Preferences prefs;

float setV = 56.8, setI = 20.0;
bool editVoltage = true;
bool outputOn = true;      // NOT saved to flash: the output is always ON at boot
bool dirty = true;
uint32_t lastSend = 0, savedMsgUntil = 0;
uint32_t lastActivity = 0;
uint32_t lastRx = 0;
bool everRx = false;
bool savedToPsu = false;   // true if the last save also reached the PSU
int encPrevClk = HIGH;

// Real values measured by the PSU (Huawei)
float outV = 0, outI = 0;
bool haveV = false, haveI = false;
uint32_t lastMeasV = 0, lastMeasI = 0;

bool vFresh() { return haveV && millis() - lastMeasV < NC_MS; }
bool iFresh() { return haveI && millis() - lastMeasI < NC_MS; }

// ---------------- CAN: Emerson ----------------
bool emrSendRaw(uint8_t cmd, uint32_t v) {
  can_frame f = {};
  f.can_id  = EMR_ID | CAN_EFF_FLAG;
  f.can_dlc = 8;
  f.data[0] = 0x03;
  f.data[1] = 0xF0;
  f.data[2] = 0x00;
  f.data[3] = cmd;
  f.data[4] = v >> 24;   // Big Endian
  f.data[5] = v >> 16;
  f.data[6] = v >> 8;
  f.data[7] = v;
  return mcp.sendMessage(&f) == MCP2515::ERROR_OK;
}

bool emrSendFloat(uint8_t cmd, float value) {
  union { float f; uint8_t b[4]; } u;
  u.f = value;
  return emrSendRaw(cmd, ((uint32_t)u.b[3] << 24) | ((uint32_t)u.b[2] << 16) |
                         ((uint32_t)u.b[1] << 8)  |  (uint32_t)u.b[0]);
}

// ---------------- CAN: Huawei ----------------
bool hwSendCmd(uint8_t cmd, uint32_t raw) {
  can_frame f = {};
  f.can_id  = HW_ID_SET | CAN_EFF_FLAG;
  f.can_dlc = 8;
  f.data[0] = 0x01;
  f.data[1] = cmd;
  f.data[4] = raw >> 24; f.data[5] = raw >> 16;
  f.data[6] = raw >> 8;  f.data[7] = raw;
  return mcp.sendMessage(&f) == MCP2515::ERROR_OK;
}

bool hwSendOutput(bool on) {
  can_frame f = {};
  f.can_id  = HW_ID_SET | CAN_EFF_FLAG;
  f.can_dlc = 8;
  f.data[0] = 0x01;
  f.data[1] = HW_OUT;
  f.data[3] = on ? 0x00 : 0x01;
  return mcp.sendMessage(&f) == MCP2515::ERROR_OK;
}

void hwSendRequest() {
  can_frame f = {};
  f.can_id  = HW_ID_REQ | CAN_EFF_FLAG;
  f.can_dlc = 8;                    // 8 zero bytes
  mcp.sendMessage(&f);
}

// ---------------- Model-independent commands ----------------
void sendOutput(bool on) {
  if (model == M_EMERSON) {
    delay(30);                      // pause between frames, as in the Emerson program
    emrSendRaw(EMR_OUT, on ? 0x00000000UL : 0x00010000UL);
  } else {
    hwSendOutput(on);
  }
}

void sendOnline() {
  if (model == M_EMERSON) {
    emrSendFloat(EMR_V_ON, setV);
    delay(30);                      // pause as in the Emerson program
    emrSendFloat(EMR_I_ON, setI / EMR_RATED_A);
  } else {
    hwSendCmd(HW_V_ON, (uint32_t)(setV * 1024.0f + 0.5f));
    hwSendCmd(HW_I_ON, (uint32_t)(setI * 20.0f + 0.5f));
  }
  if (!outputOn) sendOutput(false);   // while OFF, the command is resent periodically
}

void sendOffline() {
  if (model == M_EMERSON) {
    emrSendFloat(EMR_V_OFF, setV);
    delay(100);
    emrSendFloat(EMR_I_OFF, setI / EMR_RATED_A);
  } else {
    hwSendCmd(HW_V_OFF, (uint32_t)(setV * 1024.0f + 0.5f));
    hwSendCmd(HW_I_OFF, (uint32_t)(setI * 20.0f + 0.5f));
  }
}

bool isNC() {
  return !everRx || (millis() - lastRx > NC_MS);
}

bool isEditing() {
  return millis() - lastActivity < IDLE_MS;
}

// Offline values are written to the PSU ONLY on a long press and ONLY if there is CAN communication
void saveAll() {
  prefs.putFloat(KEY_V, setV);
  prefs.putFloat(KEY_I, setI);
  savedToPsu = !isNC();
  if (savedToPsu) sendOffline();
  savedMsgUntil = millis() + 1500;
  lastActivity = millis();
  dirty = true;
}

// Double click: turns the PSU output on/off. Skipped if there is no CAN communication.
void toggleOutput() {
  if (isNC()) {
    savedToPsu = false;                 // shows "NO PSU"
    savedMsgUntil = millis() + 1500;
    return;
  }
  outputOn = !outputOn;
  sendOutput(outputOn);
  lastSend = millis();
}

// ---------------- Model parameters ----------------
void applyModel() {
  if (model == M_EMERSON) {
    V_MIN = 40.0; V_MAX = 58.4;
    I_MIN = 0.5;  I_MAX = 45.0;
    sendInterval = 10000;           // as in the Emerson program
    NS_NAME = "configuri"; KEY_V = "tensiune"; KEY_I = "curent";   // keys kept compatible with already saved values
  } else {
    V_MIN = 42.0; V_MAX = 58.4;
    I_MIN = 0.5;  I_MAX = 45.0;
    sendInterval = 1000;
    NS_NAME = "psu"; KEY_V = "v"; KEY_I = "i";
  }
}

// ---------------- Encoder ----------------
// Polled reading (falling edge on CLK, 35 ms debounce) - logic from the Emerson project.
// NOT in an interrupt: DT must be read after the contact has settled.
int8_t readEncoder() {
  static uint32_t tLast = 0;
  int clk = digitalRead(ENC_A);
  int8_t r = 0;
  if (clk != encPrevClk && clk == LOW && millis() - tLast > 35) {
    r = (digitalRead(ENC_B) != clk) ? 1 : -1;
    tLast = millis();
  }
  encPrevClk = clk;
  return r;
}

// Short click: toggles U/I (the first press from idle only wakes the screen)
// Double click: toggles the output ON/OFF (the U/I toggle from the first click is undone)
// Long press (>1 s): save
void handleButton() {
  static bool down = false, longDone = false, wasIdle = false;
  static uint32_t t0 = 0;
  static uint32_t lastShortUp = 0;
  static bool lastToggled = false;

  bool p = (digitalRead(ENC_SW) == LOW);
  uint32_t now = millis();
  if (p && !down) {
    down = true; longDone = false; t0 = now;
    wasIdle = !isEditing();
    lastActivity = now; dirty = true;
  }
  else if (p && down && !longDone && now - t0 > LONG_PRESS) { longDone = true; saveAll(); }
  else if (!p && down) {
    down = false;
    lastActivity = now;
    if (!longDone && now - t0 > 50) {
      if (lastShortUp && now - lastShortUp < DOUBLE_MS) {
        // double click
        if (lastToggled) editVoltage = !editVoltage;   // undo the toggle from the first click
        lastShortUp = 0; lastToggled = false;
        toggleOutput();
      } else {
        bool toggled = false;
        if (!wasIdle) { editVoltage = !editVoltage; toggled = true; }
        lastShortUp = now; lastToggled = toggled;
      }
      dirty = true;
    }
  }
}

// ---------------- Display ----------------
void draw() {
  char b[24];
  u8g2.clearBuffer();

  if (isEditing()) {
    u8g2.setFont(u8g2_font_ncenB10_tr);
    const int xt = u8g2.getStrWidth(">") + 4;   // fixed text position

    snprintf(b, sizeof b, "U: %.1f V", setV);
    u8g2.drawStr(xt, 14, b);
    snprintf(b, sizeof b, "I: %.1f A", setI);
    u8g2.drawStr(xt, 31, b);

    u8g2.drawStr(0, editVoltage ? 14 : 31, ">");   // the cursor, drawn separately

    u8g2.setFont(u8g2_font_6x10_tr);
    if (!outputOn) u8g2.drawStr(128 - u8g2.getStrWidth("OFF"), 10, "OFF");   // top right
    if (millis() < savedMsgUntil) {
      u8g2.drawStr(92, 31, savedToPsu ? "SAVED" : "NO PSU");
    }
  } else {
    if (!outputOn) {
      // output off: big OFF, centered
      u8g2.setFont(u8g2_font_logisoso20_tr);
      u8g2.drawStr((128 - u8g2.getStrWidth("OFF")) / 2, 27, "OFF");
    } else {
      // idle: big V on the left, then A, then a small NC, all on one line
      char sv[12], si[12];
      if (model == M_HUAWEI) {
        // Huawei idle: the REAL values from the PSU (the set values are shown while editing)
        if (vFresh()) snprintf(sv, sizeof sv, "%.1f", outV); else strcpy(sv, "--.-");
        if (iFresh()) snprintf(si, sizeof si, "%.1f", outI); else strcpy(si, "--.-");
      } else {
        snprintf(sv, sizeof sv, "%.1f", setV);
        snprintf(si, sizeof si, "%.1f", setI);
      }

      // area reserved for NC (6x10: 2 characters x 6 px) + 3 px margin
      const int limit = 128 - 12 - 3;
      const int unitW = 6, gapVA = 6, unitGap = 2;

      // pick the largest font at which V + A + units do not reach the NC area
      const uint8_t* fonts[] = { u8g2_font_logisoso20_tr,
                                 u8g2_font_logisoso18_tr,
                                 u8g2_font_logisoso16_tr };
      const uint8_t* big = fonts[2];
      for (auto f : fonts) {
        u8g2.setFont(f);
        int w = u8g2.getStrWidth(sv) + unitGap + unitW + gapVA
              + u8g2.getStrWidth(si) + unitGap + unitW;
        if (w <= limit) { big = f; break; }
      }

      int x = 0;
      u8g2.setFont(big);
      u8g2.drawStr(x, 27, sv);
      x += u8g2.getStrWidth(sv) + unitGap;
      u8g2.setFont(u8g2_font_6x10_tr);
      u8g2.drawStr(x, 27, "V");
      x += unitW + gapVA;

      u8g2.setFont(big);
      u8g2.drawStr(x, 27, si);
      x += u8g2.getStrWidth(si) + unitGap;
      u8g2.setFont(u8g2_font_6x10_tr);
      u8g2.drawStr(x, 27, "A");
    }

    if (isNC() && ((millis() / BLINK_MS) & 1)) {
      u8g2.setFont(u8g2_font_6x10_tr);
      u8g2.drawStr(128 - u8g2.getStrWidth("NC"), 31, "NC");   // bottom right, small
    }
  }
  u8g2.sendBuffer();
}

// ---------------- Model selection at boot ----------------
void drawSelect(uint8_t cur, int secs) {
  char b[8];
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_ncenB10_tr);
  const int xt = u8g2.getStrWidth(">") + 4;
  u8g2.drawStr(xt, 14, "Emerson");
  u8g2.drawStr(xt, 31, "Huawei");
  u8g2.drawStr(0, cur == M_EMERSON ? 14 : 31, ">");
  snprintf(b, sizeof b, "%d", secs);
  u8g2.setFont(u8g2_font_6x10_tr);
  u8g2.drawStr(122, 10, b);               // countdown, top right
  u8g2.sendBuffer();
}

// Encoder: changes the selection. Button (short press): confirms.
// No action for 5 s: the highlighted model is used (initially the one saved last time).
uint8_t selectModel(uint8_t saved) {
  uint8_t cur = saved;
  uint32_t tAct = millis();
  bool prevPressed = (digitalRead(ENC_SW) == LOW);   // button held at boot: wait for release
  int lastSecs = -1;
  uint8_t lastCur = 255;

  while (true) {
    uint32_t el = millis() - tAct;
    if (el >= SELECT_MS) break;

    if (readEncoder()) {
      cur = (cur == M_EMERSON) ? M_HUAWEI : M_EMERSON;
      tAct = millis();
      el = 0;
    }

    bool pressed = (digitalRead(ENC_SW) == LOW);
    if (pressed && !prevPressed) {
      delay(20);
      if (digitalRead(ENC_SW) == LOW) break;         // confirmed
    }
    prevPressed = pressed;

    int secs = (SELECT_MS - el + 999) / 1000;
    if (secs != lastSecs || cur != lastCur) {
      drawSelect(cur, secs);
      lastSecs = secs; lastCur = cur;
    }
  }

  // wait for the button release, so it is not read as a long press (save)
  while (digitalRead(ENC_SW) == LOW) delay(10);
  delay(50);
  return cur;
}

// ---------------- Setup / loop ----------------
void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);          // do not block the loop if nobody reads the USB port
#endif

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);
  encPrevClk = digitalRead(ENC_A);   // no false step at startup

  Wire.begin(PIN_SDA, PIN_SCL);
  u8g2.begin();
  Wire.setClock(400000);

  // model saved last time (Emerson by default)
  Preferences sel;
  sel.begin("sel", false);
  uint8_t saved = sel.getUChar("model", M_EMERSON);
  if (saved != M_EMERSON && saved != M_HUAWEI) saved = M_EMERSON;

  model = selectModel(saved);
  if (model != saved) sel.putUChar("model", model);   // write to flash only on change
  sel.end();

  applyModel();
  Serial.printf("Model: %s\n", model == M_EMERSON ? "Emerson" : "Huawei");

  prefs.begin(NS_NAME, false);
  setV = constrain(prefs.getFloat(KEY_V, setV), V_MIN, V_MAX);
  setI = constrain(prefs.getFloat(KEY_I, setI), I_MIN, I_MAX);

  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);
  mcp.reset();
  mcp.setBitrate(CAN_125KBPS, MCP_8MHZ);
  mcp.setNormalMode();

  lastActivity = millis() - IDLE_MS;   // after selection, start directly on the big screen
  sendOnline();
  sendOutput(true);                    // the output is always ON at boot (the OFF state is not saved)
  if (model == M_HUAWEI) hwSendRequest();
  lastSend = millis();
  dirty = true;
  draw();
  Serial.printf("Started: %.1f V, %.1f A\n", setV, setI);
}

void loop() {
  // encoder
  int8_t d = readEncoder();
  if (d) {
    if (editVoltage) setV = constrain(setV + d * V_STEP, V_MIN, V_MAX);
    else             setI = constrain(setI + d * I_STEP, I_MIN, I_MAX);
    lastActivity = millis();
    dirty = true;
    sendOnline();
    lastSend = millis();
  }
  handleButton();

  // any message received from the bus => no longer NC
  can_frame rx;
  static uint32_t dumpT = 0;
  while (mcp.readMessage(&rx) == MCP2515::ERROR_OK) {
    lastRx = millis();
    everRx = true;

    // Huawei: decode the real voltage and current from the reply to the data request
    uint32_t id = rx.can_id & CAN_EFF_MASK;
    if (model == M_HUAWEI && id == HW_ID_RESP && rx.can_dlc == 8 && rx.data[0] == 0x01) {
      uint32_t val = ((uint32_t)rx.data[4] << 24) | ((uint32_t)rx.data[5] << 16) |
                     ((uint32_t)rx.data[6] << 8)  |  (uint32_t)rx.data[7];
      // redraw only if the displayed value (one decimal) changed or has just reappeared
      if (rx.data[1] == HW_SIG_VOUT) {
        float nv = val / 1024.0f;
        if (!vFresh() || roundf(nv * 10) != roundf(outV * 10)) dirty = true;
        outV = nv; haveV = true; lastMeasV = millis();
      } else if (rx.data[1] == HW_SIG_IOUT) {
        float ni = val / 1000.0f;
        if (!iFresh() || roundf(ni * 10) != roundf(outI * 10)) dirty = true;
        outI = ni; haveI = true; lastMeasI = millis();
      }
    }

    // Serial debug: once every 5 s, print all frames received in the next 500 ms
    // (helps identify the Emerson status frames). Only if the port is connected,
    // and one whole line per write.
    if (millis() - dumpT > 5000) dumpT = millis();
    if (millis() - dumpT < 500 && Serial) {
      char line[128];
      int n = snprintf(line, sizeof line, "RX 0x%08lX:", (unsigned long)id);
      for (int k = 0; k < rx.can_dlc && n < (int)sizeof line - 8; k++)
        n += snprintf(line + n, sizeof line - n, " %02X", rx.data[k]);
      if (model == M_HUAWEI && id == HW_ID_RESP && n < (int)sizeof line - 60) {
        uint32_t raw = ((uint32_t)rx.data[4] << 24) | ((uint32_t)rx.data[5] << 16) |
                       ((uint32_t)rx.data[6] << 8)  |  (uint32_t)rx.data[7];
        snprintf(line + n, sizeof line - n, "  | sig 0x%02X raw %lu /1024=%.2f /1000=%.2f",
                 rx.data[1], (unsigned long)raw, raw / 1024.0f, raw / 1000.0f);
      }
      Serial.println(line);
    }
  }

  // periodic resend: online commands (volatile), and the OFF command while it is active;
  // on the Huawei also the data request
  if (millis() - lastSend > sendInterval) {
    sendOnline();
    if (model == M_HUAWEI) hwSendRequest();
    lastSend = millis();
  }

  // redraw: on changes, on blink (idle and NC only) and on the edit -> idle transition
  static uint32_t lastDraw = 0;
  static bool prevEditing = false;
  static bool prevNC = true;
  static bool prevOut = true;
  static uint32_t prevPhase = 0;
  bool editing = isEditing();
  bool nc = isNC();
  uint32_t phase = millis() / BLINK_MS;

  if (editing != prevEditing) { dirty = true; prevEditing = editing; }
  if (nc != prevNC) { dirty = true; prevNC = nc; }   // redraw on any NC <-> OK change
  if (outputOn != prevOut) { dirty = true; prevOut = outputOn; }
  static uint8_t prevFresh = 0;
  uint8_t fresh = (vFresh() ? 1 : 0) | (iFresh() ? 2 : 0);
  if (fresh != prevFresh) { dirty = true; prevFresh = fresh; }   // values expire => "--.-"
  if (!editing && nc && phase != prevPhase) { dirty = true; prevPhase = phase; }
  if (savedMsgUntil && millis() > savedMsgUntil) { savedMsgUntil = 0; dirty = true; }

  if (dirty && millis() - lastDraw > 50) {
    draw(); dirty = false; lastDraw = millis();
  }
}
