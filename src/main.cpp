#ifdef S7_HOST
#include "../test/host.h"
#else
#include <Arduino.h>
#include <ArduinoOTA.h>
#include <EEPROM.h>
#include <ESP8266HTTPUpdateServer.h>
#include <ESP8266WebServer.h>
#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <Ticker.h>
#endif
#include "s7_protocol.h"

// ============================================================
//  Phicomm S7 Body Fat Scale — ESP8266 Replacement Firmware
//  v1.1  —  Home Assistant MQTT Integration
//
//  Features: Weight / Impedance / Body Fat / Water / BMI /
//            Fat-Free Mass / BMR / Muscle / Bone Mass
//  Hardware: CS1258 BIA AFE + MCU UART + Heater + Web UI
//  License:  MIT
// ============================================================
#define FW_VERSION "1.1.0-rc4"

#if !defined(S7_HOST) && __has_include("config.h")
#include "config.h"
#endif

#ifndef S7_DEVICE_ID
#define S7_DEVICE_ID "phicomm_s7"
#endif
#ifndef S7_DEVICE_NAME
#define S7_DEVICE_NAME "Phicomm S7"
#endif

static constexpr uint8_t PIN_CS  = 16;
static constexpr uint8_t PIN_CLK = 14;
static constexpr uint8_t PIN_DIO = 12;

static constexpr uint32_t EEPROM_MAGIC      = 0x53375631; // S7V1
static constexpr uint16_t DEFAULT_CAL_OFFSET = 1100;
static constexpr uint32_t MQTT_RECONNECT_MS  = 5000;
static constexpr uint32_t WIFI_RETRY_MS      = 10000;
static constexpr uint8_t  UART_MAX_FRAME     = 40;
static constexpr float    WEIGHT_ON_THRESH   = 3.0f;
static constexpr uint32_t IMPEDANCE_COOL_MS  = 5000;
static constexpr float    WEIGHT_STABLE_DELTA= 0.3f;   // kg — weight change threshold
static constexpr uint32_t WEIGHT_STABLE_MS   = 3000;   // ms — how long weight must be stable

struct S7Client : WiFiClient {
  s7::MqttHeader packet;
  using WiFiClient::read;
  int read() override {
    int v = WiFiClient::read();
    packet.push(v);
    return v;
  }
} wifiClient;
PubSubClient mqtt(wifiClient);
ESP8266WebServer  web(80);
ESP8266HTTPUpdateServer httpUpdater;

struct Config {
  uint32_t magic;
  char     ssid[33];
  char     pass[65];
  char     mqttHost[65];
  uint16_t mqttPort;
  char     mqttUser[33];
  char     mqttPass[65];
  char     otaPass[33];
  uint8_t  male;
  uint8_t  age;
  float    heightM;
  uint32_t mcuBaud;
  uint8_t  weightHi;
  uint8_t  weightLo;
  float    weightDiv;
  float    weightOffset;
  float    zScale;
  float    zOffset;
  int8_t   heaterPin;
  uint8_t  heaterHigh;
  uint16_t heaterMaxSec;
};

// Separate EEPROM block keeps the 1.0.1 config layout and credentials intact.
struct Options {
  uint32_t magic;
  uint8_t hold, powerMask, led[5], resync;
};
static_assert(sizeof(Config) <= 384, "EEPROM overlap");
// Do not inherit experimental RC1 transmission options on upgrade.
constexpr uint32_t OPT_MAGIC = 0x53374f33;
Options opt;
s7::Decoder rx;
s7::Link linkState;
Ticker heatTimer;
volatile bool heaterOn = false, trip = false;
volatile uint32_t heatStart, heatLimit, guardFeed;
bool dirty = true, scanning = false, scanInterrupted = false;
bool mqttHeat = false;
uint32_t lastPub = 0, lastUnitMs = 0, unitAckCount = 0;
bool unitPending = false, recoveredOnce = false;
uint32_t lastRecovery = 0, recoveryCount = 0;
static void uartPoll();
static void heaterOff();
static void serviceLink();
static bool requestHeat(bool on, bool remote);
static void csWait(unsigned ms) {
  delay(ms);
  serviceLink();
}

struct ChResult { uint32_t raw; uint16_t ohm; };

struct Meas {
  bool     mcuAlive;
  uint32_t lastFrameMs;
  uint8_t  lastCmd10[UART_MAX_FRAME];
  uint8_t  lastCmd10Len;
  uint16_t weightRaw;
  float    weightKg;
  bool     csOk;
  uint32_t csInitAttempts;
  char     csLog[600];
  uint32_t shortAdc, calA, calB;
  ChResult lrLeg, rlLeg, lrHand, rLeg, lLeg;
  ChResult lhLl, lhRl, rhLl, rhRl;
  uint16_t bodyRes, z1, z2, z3, z4, z5;
  bool     bodyValid;
  float    zEffOhm;
  float    bmi, ffmKg, fatPct, waterPct, bmr;
  float    musKg, musPct, boneKg;
  uint32_t lastImpedMs, lastScanDurMs;
};

Config cfg; Meas m;
uint32_t lastMqttMs, lastWifiMs;
bool apOn, otaOn;
static bool     wifiReconnectPending = false;
static uint32_t wifiReconnectAt     = 0;

// Weight debounce state
static bool     personOnScale    = false;
static bool     measurementDone  = false;
static float    stableWeight     = 0;
static float    finalWeight      = 0;
static bool     weightSettled    = false;
static bool     newSample        = false;
static bool     haveResult       = false;
static bool     webOtaChanged    = false;
static uint32_t restartAt        = 0;
static uint32_t weightStableSince= 0;

static void cpStr(char *d, size_t n, const char *s) { snprintf(d, n, "%s", s ? s : ""); }

static String esc(const String &s) {
  String o; o.reserve(s.length() + 8);
  for (unsigned i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '&') o += F("&amp;"); else if (c == '<') o += F("&lt;");
    else if (c == '>') o += F("&gt;"); else if (c == '"') o += F("&quot;");
    else if (c == 39) o += F("&#39;"); else o += c;
  }
  return o;
}

static String topicBase() { return String("s7/") + S7_DEVICE_ID; }

static String hexDump(const uint8_t *d, uint8_t len) {
  String s; s.reserve(len * 3);
  for (uint8_t i = 0; i < len; i++) { if (i) s += ' '; char h[4]; snprintf(h, sizeof(h), "%02X", d[i]); s += h; }
  return s;
}

// ============================================================
//  CS1258 bit-bang driver
// ============================================================
static void csDelay(uint16_t us) { delayMicroseconds(us); }

static void csBegin() {
  digitalWrite(PIN_CLK, LOW); csDelay(800);
  digitalWrite(PIN_CS, LOW);  csDelay(2);
}
static void csEnd() {
  digitalWrite(PIN_CS, HIGH); csDelay(2);
  digitalWrite(PIN_CLK, HIGH);
  pinMode(PIN_DIO, INPUT);    csWait(2);
}

static void csWriteByte(uint8_t v) {
  pinMode(PIN_DIO, OUTPUT);
  for (uint8_t i = 0; i < 8; i++) {
    digitalWrite(PIN_DIO, (v & 0x80) ? HIGH : LOW);
    csDelay(1); digitalWrite(PIN_CLK, HIGH);
    csDelay(1); digitalWrite(PIN_CLK, LOW);
    v <<= 1; csDelay(1);
  }
  csDelay(2);
}

static uint8_t csReadByte() {
  uint8_t v = 0; pinMode(PIN_DIO, INPUT);
  for (uint8_t i = 0; i < 8; i++) {
    digitalWrite(PIN_CLK, HIGH); v <<= 1; csDelay(1);
    digitalWrite(PIN_CLK, LOW);
    if (digitalRead(PIN_DIO)) v |= 1;
    csDelay(1);
  }
  return v;
}

static void csWriteReg(uint8_t reg, uint8_t val) {
  csBegin(); csWriteByte(0x80 | reg); csDelay(2);
  csWriteByte(val); csEnd();
}

static uint8_t csReadReg(uint8_t reg) {
  csBegin(); csWriteByte(reg);
  uint8_t v = csReadByte(); csEnd(); return v;
}

static bool csWriteVerify(uint8_t reg, uint8_t val, uint8_t retries = 2) {
  for (uint8_t i = 0; i < retries; i++) {
    csWriteReg(reg, val); csWait(1);
    if (csReadReg(reg) == val) return true;
    csWait(1);
  }
  return false;
}

static uint32_t csReadAdc24() {
  csBegin(); csWriteByte(0x09); csDelay(2);
  uint8_t b0 = csReadByte(), b1 = csReadByte(), b2 = csReadByte();
  csEnd();
  return ((uint32_t)(b0 ^ 0x80) << 16) | ((uint32_t)b1 << 8) | b2;
}

static void csReadAdc24Raw(uint8_t *b0, uint8_t *b1, uint8_t *b2) {
  csBegin(); csWriteByte(0x09); csDelay(2);
  *b0 = csReadByte(); *b1 = csReadByte(); *b2 = csReadByte();
  csEnd();
}

static uint32_t csSampleAvg(uint8_t n, uint16_t jump) {
  uint32_t sum = 0, prev = 0;
  uint8_t acc = 0, kept = 0;
  for (uint8_t t = 0; t < 110 && acc < n; t++) {
    csWait(3); uint32_t r = csReadAdc24();
    if (acc > 0) {
      uint32_t d = r > prev ? r - prev : prev - r;
      if (d > jump) { prev = r; continue; }
    }
    prev = r; acc++;
    if (acc > 4) { sum += r; kept++; }
    yield();
  }
  return kept && acc == n ? sum / kept : 0;
}

static bool csResetInit() {
  char *L = m.csLog; int P = 0;
  #define LOG(fmt, ...) P += snprintf(L+P, sizeof(m.csLog)-P, fmt, ##__VA_ARGS__)

  pinMode(PIN_CS, OUTPUT); pinMode(PIN_CLK, OUTPUT); pinMode(PIN_DIO, INPUT);
  digitalWrite(PIN_CS, HIGH); digitalWrite(PIN_CLK, HIGH);
  csWait(100);

  csWriteReg(0xEA, 0x96);
  csWait(10);
  uint8_t r0A = csReadReg(0x0A);
  LOG("r0A=%02X ", r0A);
  if (!(r0A & 0x40)) { LOG("FAIL:r0A"); return false; }

  if (!csWriteVerify(0x59, 0x6A)) { LOG("FAIL:59"); return false; }
  LOG("59=6A ");

  uint8_t r12 = csReadReg(0x12);
  uint8_t r13 = csReadReg(0x13);
  LOG("r12=%02X r13=%02X ", r12, r13);

  struct { uint8_t reg; uint8_t val; } steps[] = {
    {0x59, 0xA6}, {0x5A, 0x5A}, {0x12, r13}, {0x13, r13}, {0x10, 0xBF}
  };
  for (auto &s : steps) {
    if (!csWriteVerify(s.reg, s.val)) {
      LOG("FAIL:%02X", s.reg);
      return false;
    }
  }
  LOG("init=OK");
  #undef LOG
  return true;
}

static bool csPreBaseline() {
  char *L = m.csLog; int P = strlen(L);
  #define LOG(fmt, ...) P += snprintf(L+P, sizeof(m.csLog)-P, fmt, ##__VA_ARGS__)

  if (!csWriteVerify(0x05, 0x42)) { LOG(" FAIL:05"); return false; }
  csWriteReg(0x00, 0xCA);
  csWait(20);
  if (!csWriteVerify(0x02, 0x4E)) { LOG(" FAIL:02"); return false; }
  LOG(" pre=OK");
  #undef LOG
  return true;
}

static uint32_t csReadBaseline(uint8_t reg8val, char *L, int *P) {
  csWriteReg(0x08, reg8val);
  csWait(2);
  csWriteReg(0x07, 0x00);
  csWait(2);
  csWriteReg(0x00, 0xCF);
  csWait(5);

  uint8_t db0, db1, db2;
  csReadAdc24Raw(&db0, &db1, &db2);
  *P += snprintf(L + *P, 600 - *P, "\n  bl_%02X: 1st=%02X%02X%02X",
    reg8val, db0, db1, db2);

  csWait(5);
  csReadAdc24Raw(&db0, &db1, &db2);
  *P += snprintf(L + *P, 600 - *P, " 2nd=%02X%02X%02X", db0, db1, db2);

  uint32_t v = csSampleAvg(8, 500);
  *P += snprintf(L + *P, 600 - *P, " avg=%lu", (unsigned long)v);

  csWriteReg(0x00, 0xCA);
  csWait(2);
  return v;
}

static uint16_t adcToOhm(uint32_t raw, uint32_t shortA, uint32_t calA, uint32_t calB) {
  int32_t span = (int32_t)(calB - calA) - (int32_t)DEFAULT_CAL_OFFSET;
  if (span > 100) {
    if (raw <= shortA) return 0;
    float z = (float)(raw - shortA) * 7000.0f / (float)span;
    if (z < 0) return 0;
    if (z > 65535) return 65535;
    return (uint16_t)z;
  }
  // Fallback: CS1258 baseline calibration modes return zero on this chip.
  // Direct mapping from ADC delta to ohms.
  static const uint32_t ADC_ZERO = 8388608;
  if (raw <= ADC_ZERO) return 0;
  uint32_t delta = raw - ADC_ZERO;
  uint32_t ohm = delta / 512;
  if (ohm > 65535) return 65535;
  return (uint16_t)ohm;
}

static ChResult csReadChannel(uint8_t ch) {
  ChResult r = {0, 0};
  if (scanInterrupted || !csWriteVerify(0x08, 0x03) || !csWriteVerify(0x07, ch)) {
    m.csOk = false;
    return r;
  }
  csWriteReg(0x00, 0xCF);
  csWait(1);
  r.raw = csSampleAvg(20, 1000);
  r.ohm = adcToOhm(r.raw, m.shortAdc, m.calA, m.calB);
  csWriteReg(0x00, 0xCA);
  csWait(2);
  return r;
}

static uint16_t half2(uint16_t a, uint16_t b) { return (uint16_t)(((uint32_t)a + b) / 2); }
static uint16_t halfS(int32_t v) { return v <= 0 ? 0 : (v > 131070 ? 65535 : (uint16_t)(v / 2)); }

static void csDoImpedanceScan() {
  uint32_t t0 = millis();
  memset(m.csLog, 0, sizeof(m.csLog));
  m.csInitAttempts++;

  m.csOk = csResetInit();
  if (!m.csOk) { m.lastScanDurMs = millis()-t0; m.lastImpedMs = millis(); return; }

  if (!csPreBaseline()) {
    m.csOk = false;
    m.lastScanDurMs = millis()-t0; m.lastImpedMs = millis(); return;
  }

  int lpos = strlen(m.csLog);
  lpos += snprintf(m.csLog+lpos, sizeof(m.csLog)-lpos, "\n--- baselines ---");

  m.shortAdc = csReadBaseline(0x33, m.csLog, &lpos);
  m.calA     = csReadBaseline(0x13, m.csLog, &lpos);
  m.calB     = csReadBaseline(0x23, m.csLog, &lpos);

  lpos += snprintf(m.csLog+lpos, sizeof(m.csLog)-lpos,
    "\nspan=%ld", (long)((int32_t)(m.calB-m.calA)-(int32_t)DEFAULT_CAL_OFFSET));

  m.lrLeg  = csReadChannel(0xEB); m.rlLeg  = csReadChannel(0xBE);
  m.lrHand = csReadChannel(0x14); m.rLeg   = csReadChannel(0xDB);
  m.lLeg   = csReadChannel(0x8E); m.lhLl   = csReadChannel(0x3C);
  m.lhRl   = csReadChannel(0x28); m.rhLl   = csReadChannel(0x7D);
  m.rhRl   = csReadChannel(0x69);

  m.bodyRes = half2(m.rlLeg.ohm, m.lrLeg.ohm);
  m.z1 = halfS((int32_t)m.lrHand.ohm + m.lhRl.ohm - m.rhRl.ohm);
  m.z2 = halfS((int32_t)m.rhRl.ohm   + m.lrHand.ohm - m.lhRl.ohm);
  m.z3 = halfS((int32_t)m.rhLl.ohm   - m.rhRl.ohm + m.bodyRes);
  m.z4 = halfS((int32_t)m.rhRl.ohm   - m.rhLl.ohm + m.bodyRes);
  m.z5 = (uint16_t)(((uint32_t)m.rhLl.ohm + m.lhRl.ohm) / 50);

  m.bodyValid = m.csOk && !scanInterrupted && m.lrLeg.ohm && m.rlLeg.ohm &&
                m.bodyRes >= 50 && m.bodyRes <= 3000;
  m.zEffOhm = m.bodyValid ? m.bodyRes * cfg.zScale + cfg.zOffset : 0;
  if (!isfinite(m.zEffOhm) || m.zEffOhm <= 0) { m.bodyValid = false; m.zEffOhm = 0; }
  m.lastImpedMs = millis();
  m.lastScanDurMs = millis() - t0;
}

static void calcBodyComp() {
  float w = finalWeight;
  float h = cfg.heightM, hCm = h*100, z = m.zEffOhm;
  float age = (float)cfg.age;
  bool male = cfg.male;
  if (w <= 0 || h <= 0) return;
  m.bmi = w / (h * h);
  if (z <= 0 || !m.bodyValid) return;

  // LBM (bodymiscale / Xiaomi)
  float lbm = (hCm * 9.058f / 100.0f) * (hCm / 100.0f)
            + w * 0.32f + 12.226f - z * 0.0068f - age * 0.0542f;
  if (lbm > w * 0.98f) lbm = w * 0.98f;
  if (lbm < 0) lbm = 0;
  m.ffmKg = lbm;

  // Fat% (Xiaomi / Zepp Life)
  float adjust, coeff;
  if (male) {
    adjust = 0.8f;
    coeff = (w < 61.0f) ? 0.98f : 1.0f;
  } else {
    adjust = (age <= 49.0f) ? 9.25f : 7.25f;
    coeff = 1.0f;
    if (w > 60.0f) coeff = 0.96f * ((hCm > 160.0f) ? 1.03f : 1.0f);
    else if (w < 50.0f) coeff = 1.02f * ((hCm > 160.0f) ? 1.03f : 1.0f);
  }
  m.fatPct = (1.0f - ((lbm - adjust) * coeff / w)) * 100.0f;
  if (m.fatPct < 5) m.fatPct = 5;
  if (m.fatPct > 75) m.fatPct = 75;

  // Water%
  m.waterPct = (100.0f - m.fatPct) * 0.7f;
  m.waterPct *= (m.waterPct <= 50.0f) ? 1.02f : 0.98f;
  if (m.waterPct < 35) m.waterPct = 35;
  if (m.waterPct > 75) m.waterPct = 75;

  // BMR (Katch-McArdle)
  m.bmr = 370.0f + 21.6f * lbm;

  // Bone mass (bodymiscale)
  float base = male ? 0.18016894f : 0.245691014f;
  m.boneKg = -1.0f * (base - lbm * 0.05158f);
  m.boneKg += (m.boneKg > 2.2f) ? 0.1f : -0.1f;
  if (m.boneKg < 0.5f) m.boneKg = 0.5f;
  if (m.boneKg > 8.0f) m.boneKg = 8.0f;

  // Muscle mass
  m.musKg = w - (m.fatPct * 0.01f * w) - m.boneKg;
  if (m.musKg < 10) m.musKg = 10;
  m.musPct = m.musKg / w * 100.0f;
}

// ============================================================
//  MCU UART
// ============================================================
// These are status fields sent to the second MCU, not direct LED pins.
// Only S0 bits 0..4 may be overridden. Keep factory, OTA, sleep and heat
// flags out of both the preview and the persistent routing table.
static const char *const lampNames[] = {
  "测量结果 01","测量结束 02","联网 04","配网完成 08","已配网 10"
};
static const char *const lampModes[] = {
  "自动","清零","置位","闪烁","跟随 MQTT","跟随上秤","跟随加热","跟随 Wi-Fi"
};
static constexpr unsigned modeCount = sizeof(lampModes)/sizeof(lampModes[0]);
static int preview = -1;
static uint32_t previewStart = 0;
static uint8_t sentS0=0, sentS1=0;
static uint32_t uartBytes=0, uartFrames=0, uartTx=0;
static int lastCommand=-1;
static int lastControl=-1;
// Volatile, single wake cycle. 0 = legacy selectors, 1 = inferred stock.
static unsigned profile=0, phase=0;
static bool finished=true, prevLock=false;
static uint32_t armedAt=0, ctrl12=0,ctrl13=0,lockedAt=0;
static void endTrial(){
  profile=phase=0; finished=true; prevLock=false; dirty=true;
}
static void stockSample(uint8_t flags){
  bool lock=flags&1;
  if(lock && !prevLock){ finished=false; lockedAt=millis(); }
  prevLock=lock;
}
static uint8_t stockBits(){
  // STA/MQTT replace the retired vendor network; CS results are proxies.
  bool online=WiFi.status()==WL_CONNECTED;
  if(phase==1 && online && mqtt.connected()) phase=2;
  if(!finished && measurementDone && mqtt.connected() && millis()-lockedAt>=100) finished=true;
  return (measurementDone && m.bodyValid ? 1:0) | (scanning?2:0) |
    (online?4:0) | (phase==2?8:0) | (cfg.ssid[0]?16:0) | (finished?32:0);
}
static uint32_t maxServiceGap=0, maxApiMs=0, maxWebMs=0;
static uint32_t resetCause=0, wifiDrops=0;
static bool wifiPreviouslyUp=false;
static bool panelBlink() {
  if (preview>=0) return true;
  for (auto v:opt.led) if (v==3) return true;
  return false;
}
static uint8_t panelBits(uint8_t base, uint32_t now) {
  for (int i=0; i<5; ++i) {
    bool bit=(base>>i)&1;
    switch (preview==i ? 3 : opt.led[i]) {
      case 1: bit=false; break;
      case 2: bit=true; break;
      case 3: bit=(now/500)&1; break;
      case 4: bit=mqtt.connected(); break;
      case 5: bit=personOnScale; break;
      case 6: bit=heaterOn; break;
      case 7: bit=WiFi.status()==WL_CONNECTED; break;
    }
    base = (base & ~(1u<<i)) | (uint8_t(bit)<<i);
  }
  return base;
}
static void sendFrame(const uint8_t* frame, uint8_t size) {
  Serial.write(frame,size);
  ++uartTx;
  linkState.lastTx=millis();
}
static bool mcuSendStatus10(bool reply=false) {
  // Never send a speculative status frame to a silent MCU. Changes from
  // the UI wait for the next poll unless blinking or holding is requested.
  if (!reply && (!m.mcuAlive || millis()-linkState.lastRx>=s7::Link::timeout)) return false;
  uint8_t f[7];
  sentS0=profile==1?stockBits():profile?uint8_t(profile):panelBits(m.csOk?1:0,millis());
  s7::status(f, sentS0, heaterOn);
  if(profile && (sentS0&32)){f[3]|=32;f[6]=s7::checksum(f,6);}
  sentS1=f[4];
  sendFrame(f,sizeof(f));
  return true;
}

static void releaseScale() {
  personOnScale = measurementDone = weightSettled = false;
  newSample = false;
  stableWeight = 0;
  m.weightRaw = 0;
  m.weightKg = 0;
  if (scanning) scanInterrupted = true;
  dirty = true;
}

static void dispatchFrame(const uint8_t* fr, uint8_t total) {
  ++uartFrames;
  lastCommand=(fr[0]<<8)|fr[2];
  if (lastCommand!=0xc510) lastControl=lastCommand;
  if (fr[0] == 0xc6) {
    if (unitPending && fr[2]==0xa1 && millis()-lastUnitMs < 3000) {
      ++unitAckCount;
      unitPending=false;
      dirty=true;
    }
    return;
  }
  if (fr[2]==0x10) {
    uint8_t n = fr[1]-1;
    if (cfg.weightHi < n && cfg.weightLo < n) {
      uint32_t now = millis();
      if (!linkState.alive) dirty = true;
      recoveredOnce = false;
      m.mcuAlive = true;
      m.lastFrameMs = now;
      memcpy(m.lastCmd10,fr,total);
      m.lastCmd10Len = total;
      m.weightRaw = (uint16_t(fr[3+cfg.weightHi])<<8) | fr[3+cfg.weightLo];
      float kg = m.weightRaw / cfg.weightDiv + cfg.weightOffset;
      m.weightKg = kg > 0 ? kg : 0;
      linkState.record(now,fr+3,n,m.weightKg>=WEIGHT_ON_THRESH);
      if(profile==1 && n>=12) stockSample(fr[14]);
      if (heaterOn && (n<16 || m.weightKg >= WEIGHT_ON_THRESH ||
          !linkState.externalHint(now,opt.powerMask))) heaterOff();
      if (m.weightKg < WEIGHT_ON_THRESH) {
        if (personOnScale || scanning) releaseScale();
      } else {
        if (!personOnScale || (!measurementDone && fabsf(kg-stableWeight)>WEIGHT_STABLE_DELTA)) {
          if (scanning) scanInterrupted = true;
          if (!personOnScale) dirty = true;
          personOnScale = true;
          weightSettled = false;
          stableWeight = kg;
          weightStableSince = now;
        }
        newSample = true;
      }
    }
    mcuSendStatus10(true);
  } else if (fr[2]==0x12 && total==4) {
    ++ctrl12;
    if(profile==1) phase=1;
    // Stock ESP handler 0x402360e3 calls 0x402358d0: ACK without payload.
    const uint8_t ack[]={0xc6,1,0x12,0xd5};
    sendFrame(ack,sizeof(ack));
  } else if (fr[2]==0x13 && total==4) {
    ++ctrl13;
    uint8_t f[10]={0xc6,7,0x13};
    WiFi.macAddress(f+3);
    f[9]=s7::checksum(f,9);
    sendFrame(f,sizeof(f));
  } else {
    // Preserve the previous generic ACK. Never run factory CS1258 / heat commands.
    uint8_t f[5]={0xc6,2,fr[2],0,0};
    f[4]=s7::checksum(f,4);
    sendFrame(f,sizeof(f));
  }
}

// Explicit, rate-limited unit command. Never periodically rewrite MCU settings.
static bool setPanelUnit(uint8_t unit) {
  if (unit > 1 || !m.mcuAlive || !linkState.flagsValid || heaterOn || scanning ||
      personOnScale || unitPending || millis()-lastUnitMs < 3000) return false;
  uint8_t f[5]={0xc5,2,0xa1,unit,0};
  f[4]=s7::checksum(f,4);
  sendFrame(f,sizeof(f));
  lastUnitMs=millis();
  linkState.lastTx=lastUnitMs;
  unitPending=true;
  return true;
}

static void uartPoll() {
  uint32_t now=millis();
  linkState.tick(now);
  if(profile && !m.mcuAlive && now-armedAt>=600000) endTrial();
  if (m.mcuAlive && !linkState.alive) {
    if(profile) endTrial();
    m.mcuAlive=false;
    heaterOff();
    releaseScale();
  }
  if (unitPending && now-lastUnitMs>=3000) unitPending=false;
  for (unsigned i=0; i<512 && Serial.available(); ++i) {
    int b=Serial.read();
    if (b>=0) { ++uartBytes; rx.feed(uint8_t(b),millis(),dispatchFrame); }
  }
  rx.expire(millis(),dispatchFrame);
  // Optional command-based fallback. Mirror only the last *reported* unit.
  // At most once per outage and at least 30 minutes between attempts. An
  // A1 acknowledgement never extends the lifetime of a weight sample.
  if (!profile && opt.hold && opt.resync && !recoveredOnce && linkState.flagsValid &&
      millis()-linkState.lastRx>=3000 && millis()-linkState.lastRx<5000 &&
      (!recoveryCount || now-lastRecovery>=1800000) &&
      !(linkState.flags & 0x0b) && setPanelUnit((linkState.flags>>4)&1)) {
    recoveredOnce=true;
    lastRecovery=now;
    ++recoveryCount;
  }
  if (preview>=0 && millis()-previewStart>=6000) {
    preview=-1;
    mcuSendStatus10();
    dirty=true;
  }
  if (m.mcuAlive && (linkState.due(millis(),opt.hold) ||
      (!profile && panelBlink() && millis()-linkState.lastTx>=500))) {
    if (mcuSendStatus10()) ++linkState.probes;
  }
}

// ============================================================
//  Config
// ============================================================
static void validateConfig() {
  cfg.ssid[32]=cfg.pass[64]=cfg.mqttHost[64]=cfg.mqttUser[32]=cfg.mqttPass[64]=cfg.otaPass[32]=0;
  if (!cfg.mqttPort) cfg.mqttPort=1883;
  if (cfg.age<10 || cfg.age>99) cfg.age=25;
  if (!(cfg.heightM>=1 && cfg.heightM<=2.5f)) cfg.heightM=1.75f;
  if (!(cfg.weightDiv>=0.01f && cfg.weightDiv<=100000)) cfg.weightDiv=100;
  if (!(fabsf(cfg.weightOffset)<=200)) cfg.weightOffset=0;
  if (!(cfg.zScale>0 && cfg.zScale<=100)) cfg.zScale=1;
  if (!(fabsf(cfg.zOffset)<=10000)) cfg.zOffset=0;
  if (cfg.weightHi>=36 || cfg.weightLo>=36 || cfg.weightHi==cfg.weightLo) {
    cfg.weightHi=0; cfg.weightLo=1;
  }
  if (cfg.mcuBaud<9600 || cfg.mcuBaud>115200) cfg.mcuBaud=115200;
  if (cfg.heaterPin!=13 || cfg.heaterHigh!=1) cfg.heaterPin=-1;
  cfg.heaterHigh=1;
  if (!cfg.heaterMaxSec || cfg.heaterMaxSec>600) cfg.heaterMaxSec=60;
  if (opt.magic!=OPT_MAGIC) opt={OPT_MAGIC,0,0,{},0};
  opt.hold=!!opt.hold;
  opt.resync=opt.resync==1;
  for (auto &v : opt.led) if (v >= modeCount) v=0;
  if (opt.powerMask!=128 && opt.powerMask!=64 && opt.powerMask!=32) opt.powerMask=0;
}
static void saveConfig() {
  validateConfig();
  EEPROM.put(0,cfg);
  EEPROM.put(384,opt);
  EEPROM.commit();
  dirty=true;
}
static void loadConfig() {
  EEPROM.begin(512); EEPROM.get(0, cfg); EEPROM.get(384,opt);
  if (cfg.magic != EEPROM_MAGIC) {
    memset(&cfg, 0, sizeof(cfg)); cfg.magic = EEPROM_MAGIC;
    cfg.mqttPort = 1883;
    cfg.male = 1; cfg.age = 25; cfg.heightM = 1.75f;
    cfg.mcuBaud = 115200; cfg.weightHi = 0; cfg.weightLo = 1;
    cfg.weightDiv = 100; cfg.weightOffset = 0;
    cfg.zScale = 1; cfg.zOffset = 0;
    cfg.heaterPin = -1; cfg.heaterHigh = 1; cfg.heaterMaxSec = 60;
#ifdef S7_WIFI_SSID
    cpStr(cfg.ssid,sizeof(cfg.ssid),S7_WIFI_SSID);
    cpStr(cfg.pass,sizeof(cfg.pass),S7_WIFI_PASSWORD);
#endif
#ifdef S7_MQTT_HOST
    cpStr(cfg.mqttHost,sizeof(cfg.mqttHost),S7_MQTT_HOST);
    cfg.mqttPort=S7_MQTT_PORT;
    cpStr(cfg.mqttUser,sizeof(cfg.mqttUser),S7_MQTT_USER);
    cpStr(cfg.mqttPass,sizeof(cfg.mqttPass),S7_MQTT_PASSWORD);
#endif
#ifdef S7_OTA_PASSWORD
    cpStr(cfg.otaPass,sizeof(cfg.otaPass),S7_OTA_PASSWORD);
#endif
#ifdef S7_PROFILE_AGE
    cfg.age=S7_PROFILE_AGE;
    cfg.male=S7_PROFILE_GENDER_MALE;
    cfg.heightM=S7_PROFILE_HEIGHT_M;
#endif
    opt={OPT_MAGIC,0,0,{},0};
    saveConfig();
  }
  validateConfig();
}

// No allocation, flash or network I/O in the SDK timer. This is not an
// independent hardware thermal cutout.
static void checkHeatTimer() {
  uint32_t now = millis();
  if (heaterOn && (now-heatStart>=heatLimit || now-guardFeed>=2000)) {
    digitalWrite(13,LOW);
    heaterOn=false;
    trip=true;
  }
}
static void heaterOff() {
  digitalWrite(13,LOW);
  heaterOn=false;
  heatTimer.detach();
  trip=false;
  mqttHeat=false;
  dirty=true;
}
static bool heatAllowed() {
  return !profile && cfg.heaterPin==13 && m.lastCmd10Len>=20 && opt.hold && !scanning && !personOnScale &&
         !webOtaChanged && !Update.isRunning() && WiFi.status()==WL_CONNECTED &&
         linkState.externalHint(millis(),opt.powerMask);
}
static bool requestHeat(bool on, bool remote) {
  if (!on) { heaterOff(); return true; }
  if (heaterOn) return true;
  if (trip || !heatAllowed() || (remote && !mqtt.connected())) return false;
  heatLimit=uint32_t(cfg.heaterMaxSec)*1000;
  heatStart=millis();
  guardFeed=linkState.lastFlags;
  mqttHeat=remote;
  heatTimer.attach_ms(100,checkHeatTimer);
  heaterOn=true;
  digitalWrite(13,HIGH);
  dirty=true;
  return true;
}
static void serviceLink() {
  static uint32_t previous=0;
  const uint32_t now=millis();
  if (previous && now-previous>maxServiceGap) maxServiceGap=now-previous;
  previous=now;
  checkHeatTimer();
  if (trip) heaterOff();
  uartPoll();
  if (heaterOn) {
    if (!heatAllowed() || (mqttHeat && !mqtt.connected())) heaterOff();
    else guardFeed=linkState.lastFlags;
  }
}

static bool scanNow() {
  heaterOff();
  if (scanning || !m.mcuAlive || !personOnScale || Update.isRunning()) return false;
  scanning=true;
  measurementDone=false;
  scanInterrupted=false;
  m.bodyValid=false;
  m.bodyRes=m.z1=m.z2=m.z3=m.z4=m.z5=0;
  m.zEffOhm=0;
  m.ffmKg=m.fatPct=m.waterPct=m.bmr=m.musKg=m.musPct=m.boneKg=0;
  csDoImpedanceScan();
  serviceLink();
  scanning=false;
  if (scanInterrupted || !m.mcuAlive || !personOnScale) {
    m.bodyValid=false; m.zEffOhm=0;
  }
  if (m.bodyValid) {
    finalWeight=stableWeight;
    haveResult=true;
    measurementDone=true;
  }
  calcBodyComp();
  dirty=true;
  return m.bodyValid;
}

// MQTT and HTTP
static String stateJson() {
  float wt = personOnScale && !measurementDone ? m.weightKg : finalWeight;
  static char buf[1728];
  uint32_t now=millis();
  uint32_t elapsed=now-heatStart;
  uint32_t left=heaterOn && elapsed<heatLimit ? (heatLimit-elapsed+999)/1000 : 0;
  snprintf(buf, sizeof(buf),
    "{\"profile\":%u,\"phase\":%u,\"ctrl12\":%lu,\"ctrl13\":%lu,\"weight_kg\":%.2f,\"weight_raw\":%u,"
    "\"mcu_alive\":%u,\"impedance_ohm\":%.1f,"
    "\"body_fat_percent\":%.1f,\"water_percent\":%.1f,"
    "\"bmi\":%.1f,\"fat_free_mass_kg\":%.2f,"
    "\"bmr_kcal\":%.0f,\"skeletal_muscle_percent\":%.1f,"
    "\"bone_mass_kg\":%.2f,\"body_res_ohm\":%u,"
    "\"z1\":%u,\"z2\":%u,\"z3\":%u,\"z4\":%u,\"z5\":%u,"
    "\"cs_ok\":%u,\"short_adc\":%lu,\"cal_a\":%lu,\"cal_b\":%lu,"
    "\"scan_ms\":%lu,\"body_valid\":%u,\"heater\":%u,\"rssi\":%d,"
    "\"s0\":%u,\"s1\":%u,\"preview\":%d,\"mqtt\":%u,\"wifi\":%u,"
    "\"led0\":\"%s\",\"led1\":\"%s\",\"led2\":\"%s\",\"led3\":\"%s\",\"led4\":\"%s\","
    "\"uart_bytes\":%lu,\"uart_frames\":%lu,\"uart_tx\":%lu,\"last_cmd\":%d,"
    "\"last_ctrl\":%d,\"max_service_ms\":%lu,\"max_api_ms\":%lu,\"max_web_ms\":%lu,"
    "\"reset_cause\":%lu,\"wifi_drops\":%lu,\"heap\":%lu,"
    "\"keep_awake\":%u,\"rx10\":%lu,\"rx_age_ms\":%ld,\"rx_errors\":%lu,"
    "\"probes\":%lu,\"losses\":%lu,\"max_gap_ms\":%lu,\"continuous_s\":%lu,"
    "\"session_ms\":%lu,\"empty_frames\":%lu,\"empty_ms\":%lu,"
    "\"flags\":%d,\"power_hint\":%u,\"heat_ready\":%u,\"heat_left_s\":%lu,"
    "\"resync_count\":%lu,\"unit_ack\":%lu,\"on_scale\":%u,\"uptime_s\":%lu,\"fw\":\"" FW_VERSION "\","
    "\"age\":%u,\"height_m\":%.2f,\"sex\":\"%s\"}",
    profile,phase,(unsigned long)ctrl12,(unsigned long)ctrl13,wt, m.weightRaw, m.mcuAlive?1:0, m.zEffOhm,
    m.fatPct, m.waterPct, m.bmi, m.ffmKg, m.bmr, m.musPct,
    m.boneKg, m.bodyRes, m.z1,m.z2,m.z3,m.z4,m.z5,
    m.csOk?1:0,
    (unsigned long)m.shortAdc,(unsigned long)m.calA,(unsigned long)m.calB,
    (unsigned long)m.lastScanDurMs, m.bodyValid?1:0, heaterOn?1:0,
    WiFi.status()==WL_CONNECTED?WiFi.RSSI():0,
    sentS0,sentS1,preview,mqtt.connected()?1:0,WiFi.status()==WL_CONNECTED?1:0,
    lampModes[opt.led[0]],lampModes[opt.led[1]],lampModes[opt.led[2]],
    lampModes[opt.led[3]],lampModes[opt.led[4]],
    (unsigned long)uartBytes,(unsigned long)uartFrames,(unsigned long)uartTx,lastCommand,
    lastControl,(unsigned long)maxServiceGap,(unsigned long)maxApiMs,(unsigned long)maxWebMs,
    (unsigned long)resetCause,(unsigned long)wifiDrops,(unsigned long)ESP.getFreeHeap(),
    opt.hold,(unsigned long)linkState.received,linkState.received?(long)(now-linkState.lastRx):-1L,
    (unsigned long)rx.errors,(unsigned long)linkState.probes,(unsigned long)linkState.losses,
    (unsigned long)linkState.maxGap,(unsigned long)(linkState.alive?(now-linkState.since)/1000:0),
    (unsigned long)(linkState.lastRx-linkState.since),(unsigned long)linkState.emptyFrames,
    (unsigned long)(linkState.emptyFrames?linkState.lastRx-linkState.emptySince:0),
    linkState.flagsValid?int(linkState.flags):-1,linkState.externalHint(now,opt.powerMask)?1:0,
    heatAllowed()?1:0,(unsigned long)left,(unsigned long)recoveryCount,(unsigned long)unitAckCount,personOnScale?1:0,
    (unsigned long)(now/1000),cfg.age, cfg.heightM,
    cfg.male ? "\xe7\x94\xb7" : "\xe5\xa5\xb3"); // 男 / 女
  return String(buf);
}

static void pubEntity(const char *domain, const char *key, const char *json) {
  String t = String("homeassistant/") + domain + "/" + S7_DEVICE_ID + "/" + key + "/config";
  String config(json);
  if (strcmp(domain,"sensor")!=0 || strcmp(key,"rssi")==0) {
    config.remove(config.length()-1);
    config += ",\"availability_topic\":\"";
    config += topicBase()+"/availability\"}";
  }
  mqtt.publish(t.c_str(), config.c_str(), true);
  serviceLink();
  yield();
}

static void pubDiscovery() {
  String base = topicBase();
  String state = base + "/live";
  String measured = base + "/state";
  char p[700];

  // Shared device block
  const char *dev =
    ",\"device\":{\"identifiers\":[\"" S7_DEVICE_ID "\"],"
    "\"name\":\"" S7_DEVICE_NAME "\",\"manufacturer\":\"Phicomm\",\"model\":\"S7\","
    "\"sw_version\":\"" FW_VERSION "\"}";

  // --- Sensors ---
  struct SD { const char *key, *name, *unit, *dc, *tpl, *ic; };
  SD sensors[] = {
    {"weight_kg",       "\xe4\xbd\x93\xe9\x87\x8d",  "kg",   "weight",          "weight_kg",               "mdi:scale-bathroom"},
    {"bmi",             "BMI",     "",     "",                "bmi",                     "mdi:human"},
    {"body_fat_percent","\xe4\xbd\x93\xe8\x84\x82\xe7\x8e\x87","%",    "",                "body_fat_percent",        "mdi:percent"},
    {"water_percent",   "\xe6\xb0\xb4\xe5\x88\x86\xe7\x8e\x87",   "%",    "",                "water_percent",           "mdi:water-percent"},
    {"impedance_ohm",   "\xe9\x98\xbb\xe6\x8a\x97","\xce\xa9","",          "impedance_ohm",           "mdi:flash-triangle"},
    {"fat_free_mass_kg","\xe5\x8e\xbb\xe8\x84\x82\xe4\xbd\x93\xe9\x87\x8d","kg","",             "fat_free_mass_kg",        "mdi:arm-flex"},
    {"bmr_kcal",        "\xe5\x9f\xba\xe7\xa1\x80\xe4\xbb\xa3\xe8\xb0\xa2",     "kcal", "",                "bmr_kcal",                "mdi:fire"},
    {"skeletal_muscle_percent","\xe8\x82\x8c\xe8\x82\x89\xe7\x8e\x87","%","",              "skeletal_muscle_percent", "mdi:arm-flex-outline"},
    {"bone_mass_kg",    "\xe9\xaa\xa8\xe9\x87\x8f","kg",  "",                "bone_mass_kg",            "mdi:bone"},
    {"rssi",            "WiFi RSSI","dBm", "signal_strength","rssi",                    "mdi:wifi"},
  };

  for (auto &s : sensors) {
    snprintf(p, sizeof(p),
      "{\"name\":\"%s\",\"unique_id\":\"%s_%s\","
      "\"state_topic\":\"%s\","
      "\"value_template\":\"{{ value_json.%s }}\"",
      s.name, S7_DEVICE_ID, s.key,
      (strcmp(s.key,"rssi")==0 ? state : measured).c_str(), s.tpl);
    String ps(p);
    if (s.unit[0]) { ps += ",\"unit_of_measurement\":\""; ps += s.unit; ps += "\""; }
    if (s.dc[0])   { ps += ",\"device_class\":\""; ps += s.dc; ps += "\""; }
    ps += ",\"state_class\":\"measurement\"";
    ps += ",\"icon\":\""; ps += s.ic; ps += "\"";
    ps += dev;
    ps += "}";
    pubEntity("sensor", s.key, ps.c_str());
  }

  // --- Binary sensors ---
  snprintf(p, sizeof(p),
    "{\"name\":\"MCU \xe5\x9c\xa8\xe7\xba\xbf\",\"unique_id\":\"%s_mcu_alive\","
    "\"state_topic\":\"%s\","
    "\"value_template\":\"{{ 'ON' if value_json.mcu_alive else 'OFF' }}\","
    "\"device_class\":\"connectivity\",\"icon\":\"mdi:chip\""
    "%s}",
    S7_DEVICE_ID, state.c_str(), dev);
  pubEntity("binary_sensor", "mcu_alive", p);

  snprintf(p, sizeof(p),
    "{\"name\":\"CS1258\",\"unique_id\":\"%s_cs_ok\","
    "\"state_topic\":\"%s\","
    "\"value_template\":\"{{ 'ON' if value_json.cs_ok else 'OFF' }}\","
    "\"device_class\":\"connectivity\",\"icon\":\"mdi:integrated-circuit-chip\""
    "%s}",
    S7_DEVICE_ID, state.c_str(), dev);
  pubEntity("binary_sensor", "cs_ok", p);

  // --- Switch: heater ---
  snprintf(p, sizeof(p),
    "{\"name\":\"\xe5\x8a\xa0\xe7\x83\xad\xe5\x99\xa8\",\"unique_id\":\"%s_heater\","
    "\"state_topic\":\"%s\","
    "\"command_topic\":\"%s/cmd/heater\","
    "\"value_template\":\"{{ 'ON' if value_json.heater else 'OFF' }}\","
    "\"payload_on\":\"ON\",\"payload_off\":\"OFF\","
    "\"icon\":\"mdi:radiator\""
    "%s}",
    S7_DEVICE_ID, state.c_str(), base.c_str(), dev);
  pubEntity("switch", "heater", p);

  snprintf(p,sizeof(p),
    "{\"name\":\"MCU 保持唤醒（实验）\",\"unique_id\":\"%s_keep_awake\","
    "\"state_topic\":\"%s\",\"command_topic\":\"%s/cmd/keep_awake\","
    "\"value_template\":\"{{ 'ON' if value_json.keep_awake else 'OFF' }}\"%s}",
    S7_DEVICE_ID,state.c_str(),base.c_str(),dev);
  pubEntity("switch","keep_awake",p);

  String choices="[";
  for (unsigned j=0;j<modeCount;++j) {
    if (j) choices+=",";
    choices+="\""; choices+=lampModes[j]; choices+="\"";
  }
  choices+="]";
  for (int i=0;i<5;++i) {
    char key[8]; snprintf(key,sizeof(key),"led%d",i);
    snprintf(p,sizeof(p),
      "{\"name\":\"面板 %s\",\"unique_id\":\"%s_%s\","
      "\"state_topic\":\"%s\",\"command_topic\":\"%s/cmd/%s\","
      "\"value_template\":\"{{ value_json.%s }}\",\"options\":%s%s}",
      lampNames[i],S7_DEVICE_ID,key,state.c_str(),base.c_str(),key,key,choices.c_str(),dev);
    pubEntity("select",key,p);
  }

  // --- Button: scan impedance ---
  snprintf(p, sizeof(p),
    "{\"name\":\"\xe6\xb5\x8b\xe9\x87\x8f\xe9\x98\xbb\xe6\x8a\x97\",\"unique_id\":\"%s_scan_impedance\","
    "\"command_topic\":\"%s/cmd/impedance\","
    "\"payload_press\":\"1\","
    "\"icon\":\"mdi:flash-triangle-outline\""
    "%s}",
    S7_DEVICE_ID, base.c_str(), dev);
  pubEntity("button", "scan_impedance", p);

  // --- Number: age (box mode, not slider) ---
  snprintf(p, sizeof(p),
    "{\"name\":\"\xe5\xb9\xb4\xe9\xbe\x84\",\"unique_id\":\"%s_age\","
    "\"state_topic\":\"%s\","
    "\"command_topic\":\"%s/cmd/age\","
    "\"value_template\":\"{{ value_json.age }}\","
    "\"min\":10,\"max\":99,\"step\":1,\"mode\":\"box\","
    "\"icon\":\"mdi:calendar-account\""
    "%s}",
    S7_DEVICE_ID, state.c_str(), base.c_str(), dev);
  pubEntity("number", "age", p);

  // --- Number: height (box mode, cm) ---
  snprintf(p, sizeof(p),
    "{\"name\":\"\xe8\xba\xab\xe9\xab\x98\",\"unique_id\":\"%s_height\","
    "\"state_topic\":\"%s\","
    "\"command_topic\":\"%s/cmd/height\","
    "\"value_template\":\"{{ (value_json.height_m * 100) | round(0) }}\","
    "\"min\":100,\"max\":250,\"step\":1,\"mode\":\"box\","
    "\"unit_of_measurement\":\"cm\","
    "\"icon\":\"mdi:human-male-height\""
    "%s}",
    S7_DEVICE_ID, state.c_str(), base.c_str(), dev);
  pubEntity("number", "height", p);

  // --- Select: sex (Chinese options) ---
  snprintf(p, sizeof(p),
    "{\"name\":\"\xe6\x80\xa7\xe5\x88\xab\",\"unique_id\":\"%s_sex\","
    "\"state_topic\":\"%s\","
    "\"command_topic\":\"%s/cmd/sex\","
    "\"value_template\":\"{{ value_json.sex }}\","
    "\"options\":[\"\xe7\x94\xb7\",\"\xe5\xa5\xb3\"],"
    "\"icon\":\"mdi:gender-male-female\""
    "%s}",
    S7_DEVICE_ID, state.c_str(), base.c_str(), dev);
  pubEntity("select", "sex", p);
}

static void pubState() {
  if (!mqtt.connected()) return;
  String body=stateJson();
  bool ok=mqtt.publish((topicBase()+"/live").c_str(),body.c_str(),true);
  if (haveResult && (!personOnScale || measurementDone || weightSettled)) {
    ok=mqtt.publish((topicBase()+"/state").c_str(),body.c_str(),true) && ok;
  }
  dirty=!ok;
  lastPub=millis();
}

static void mqttCb(char *topic, byte *payload, unsigned int length) {
  if (length>32) return;
  String t(topic), msg;
  for (unsigned i=0;i<length;i++) msg+=(char)payload[i];
  msg.trim();
  String b=topicBase();
  for (int i=0;i<5;++i) {
    if (t==b+"/cmd/led"+String(i)) {
      if (!wifiClient.packet.freshPublish()) return;
      for (unsigned j=0;j<modeCount;j++) if (msg==lampModes[j]) {
        preview=-1; opt.led[i]=j; saveConfig(); mcuSendStatus10(); pubState();
        break;
      }
      return;
    }
  }
  if (t==b+"/cmd/impedance") {
    if (wifiClient.packet.freshPublish() && msg=="1") scanNow();
    pubState();
  } else if (t==b+"/cmd/heater") {
    if (msg=="OFF" || msg=="0") heaterOff();
    else if (wifiClient.packet.freshPublish() && (msg=="ON" || msg=="1")) requestHeat(true,true);
    pubState();
  } else if (t==b+"/cmd/keep_awake") {
    if (wifiClient.packet.freshPublish() && (msg=="OFF" || msg=="ON")) {
      opt.hold=msg=="ON";
      if (!opt.hold) heaterOff();
      saveConfig();
      mcuSendStatus10();
    }
    pubState();
  }
  else if (t == b + "/cmd/age") {
    int v = msg.toInt();
    if (v >= 10 && v <= 99) { cfg.age = (uint8_t)v; saveConfig(); calcBodyComp(); pubState(); }
  }
  else if (t == b + "/cmd/height") {
    float v = msg.toFloat();
    if (v > 3.0f) v /= 100.0f;  // accept cm (>3) or m (<3)
    if (v >= 1.0f && v <= 2.5f) { cfg.heightM = v; saveConfig(); calcBodyComp(); pubState(); }
  }
  else if (t == b + "/cmd/sex") {
    // Accept: "男", "male", "1" → male;  "女", "female", "0" → female
    if (msg == "\xe7\x94\xb7" || msg == "male" || msg == "1") {
      cfg.male = 1; saveConfig(); calcBodyComp(); pubState();
    } else if (msg == "\xe5\xa5\xb3" || msg == "female" || msg == "0") {
      cfg.male = 0; saveConfig(); calcBodyComp(); pubState();
    }
  }
}

static void connectMqtt() {
  if (!cfg.mqttHost[0] || WiFi.status() != WL_CONNECTED) return;
  if (mqtt.connected() || millis() - lastMqttMs < MQTT_RECONNECT_MS) return;
  lastMqttMs = millis();
  mqtt.setServer(cfg.mqttHost, cfg.mqttPort ? cfg.mqttPort : 1883);
  mqtt.setCallback(mqttCb);
  mqtt.setSocketTimeout(1);
  wifiClient.setTimeout(1000);
  wifiClient.packet={};
  String cid=String(S7_DEVICE_ID)+"-"+String(ESP.getChipId(),HEX);
  String will=topicBase()+"/availability";
  if (mqtt.connect(cid.c_str(),cfg.mqttUser[0]?cfg.mqttUser:nullptr,
                   cfg.mqttUser[0]?cfg.mqttPass:nullptr,will.c_str(),0,true,"offline")) {
    if (!mqtt.subscribe((topicBase()+"/cmd/#").c_str())) { mqtt.disconnect(); return; }
    pubDiscovery();
    pubState();
    mqtt.publish(will.c_str(),"online",true);
  }
}

static void startAP() {
  if (apOn) return;
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP((String("S7-") + String(ESP.getChipId(), HEX)).c_str());
  apOn = true;
}
static void stopAP() {
  if (!apOn) return;
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  apOn = false;
}
static void setupOTA() {
  if (otaOn) return;
  ArduinoOTA.setHostname(S7_DEVICE_ID);
  if (cfg.otaPass[0]) ArduinoOTA.setPassword(cfg.otaPass);
  ArduinoOTA.onStart(heaterOff);
  Update.onStart(heaterOff);
  ArduinoOTA.begin();
  otaOn = true;
}

// ============================================================
//  Web UI
// ============================================================
static void handleRoot() {
  String p; p.reserve(16384);
  p+=F("<!DOCTYPE html><html><head><meta charset=utf-8>"
       "<meta name=viewport content='width=device-width,initial-scale=1'>"
       "<title>\xe6\x96\x90\xe8\xae\xaf S7 \xe4\xbd\x93\xe8\x84\x82\xe7\xa7\xa4</title><style>"
       "*{box-sizing:border-box;margin:0;padding:0}"
       "body{font-family:-apple-system,system-ui,'PingFang SC','Microsoft YaHei',sans-serif;"
       "background:#f5f5f5;color:#333;line-height:1.6}"
       ".wrap{max-width:800px;margin:0 auto;padding:16px}"
       "header{background:#fff;padding:16px 20px;border-bottom:1px solid #e0e0e0;margin-bottom:16px;"
       "border-radius:0 0 8px 8px;box-shadow:0 1px 3px rgba(0,0,0,.08)}"
       "header h1{font-size:20px;font-weight:600;color:#1a1a1a}"
       "header .sub{font-size:12px;color:#999;margin-top:2px}"
       ".status{display:flex;gap:12px;flex-wrap:wrap;margin-top:8px;font-size:13px}"
       ".status span{display:inline-flex;align-items:center;gap:4px}"
       ".dot{width:8px;height:8px;border-radius:50%;display:inline-block}"
       ".dot.on{background:#52c41a}.dot.off{background:#ff4d4f}"
       ".grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(150px,1fr));gap:10px;margin:16px 0}"
       ".card{background:#fff;border-radius:8px;padding:14px 16px;"
       "box-shadow:0 1px 3px rgba(0,0,0,.06);border:1px solid #f0f0f0}"
       ".card .label{font-size:12px;color:#999;margin-bottom:4px}"
       ".card .val{font-size:24px;font-weight:700;color:#1a1a1a}"
       ".card .unit{font-size:13px;font-weight:400;color:#999;margin-left:2px}"
       ".actions{display:flex;gap:8px;flex-wrap:wrap;margin:16px 0}"
       "button,input[type=submit]{font:inherit;border-radius:6px;border:1px solid #d9d9d9;background:#fff;"
       "color:#333;padding:8px 20px;cursor:pointer;font-size:14px;transition:all .2s}"
       "button:hover,input[type=submit]:hover{border-color:#1677ff;color:#1677ff}"
       ".btn-primary{background:#1677ff;color:#fff;border-color:#1677ff}"
       ".btn-primary:hover{background:#4096ff}"
       ".btn-danger{border-color:#ff4d4f;color:#ff4d4f}"
       ".btn-danger:hover{background:#ff4d4f;color:#fff}"
       ".section{background:#fff;border-radius:8px;padding:20px;"
       "box-shadow:0 1px 3px rgba(0,0,0,.06);border:1px solid #f0f0f0;margin-bottom:16px}"
       ".section h2{font-size:16px;font-weight:600;color:#1a1a1a;padding-bottom:10px;"
       "border-bottom:1px solid #f0f0f0;margin-bottom:14px}"
       "label{display:block;margin-bottom:10px;font-size:14px;color:#666}"
       "label span{display:block;margin-bottom:4px}"
       "input,select{font:inherit;width:100%;border-radius:6px;border:1px solid #d9d9d9;"
       "background:#fff;color:#333;padding:8px 12px;font-size:14px;transition:border .2s}"
       "input:focus,select:focus{outline:none;border-color:#1677ff;box-shadow:0 0 0 2px rgba(22,119,255,.1)}"
       ".row2{display:grid;grid-template-columns:1fr 1fr;gap:12px}"
       "@media(max-width:600px){.row2{grid-template-columns:1fr}}"
       "details{margin-top:16px}summary{cursor:pointer;font-size:14px;color:#1677ff}"
       "pre{background:#fafafa;padding:10px;border-radius:6px;overflow:auto;"
       "font-size:11px;line-height:1.5;border:1px solid #f0f0f0;margin-top:8px;color:#666}"
       "a{color:#1677ff;text-decoration:none}a:hover{text-decoration:underline}"
       ".note{background:#fffbe6;border:1px solid #ffe58f;border-radius:6px;padding:10px 14px;"
       "font-size:13px;color:#ad6800;margin:12px 0}"
       "#lamps button{padding:7px 10px}#lamps select{min-width:0}#lamps span{font-size:14px}"
       "</style>"
       "<script>"
       "async function act(u){let r=await fetch(u,{method:'POST'});if(!r.ok)alert(await r.text());rf()}"
       "async function rf(){try{let r=await fetch('/api/state');let j=await r.json();"
       "for(const k in j){let e=document.querySelector('[data-k=\"'+k+'\"]');if(e)e.textContent=j[k]}document.querySelectorAll('[data-bit]').forEach(e=>e.className='dot '+(j.s0&(1<<e.dataset.bit)?'on':'off'));document.querySelectorAll('#lamps select').forEach((e,i)=>{if(document.activeElement!==e)e.selectedIndex=Array.from(e.options).findIndex(o=>o.text===j['led'+i])});document.querySelectorAll('[data-dot]').forEach(e=>e.className='dot '+(j[e.dataset.dot]?'on':'off'))}catch(e){document.querySelector('[data-k=rx_age_ms]').textContent='连接中断'}}"
       "setInterval(rf,1300);window.onload=rf;"
       "</script></head><body>");

  // Header
  p+=F("<header><div class=wrap>"
       "<h1>\xe6\x96\x90\xe8\xae\xaf S7 \xe4\xbd\x93\xe8\x84\x82\xe7\xa7\xa4</h1>"
       "<div class=sub>\xe5\x9b\xba\xe4\xbb\xb6 v" FW_VERSION " \xc2\xb7 ");
  if (WiFi.status()==WL_CONNECTED) p+=WiFi.localIP().toString();
  else p+=F("\xe6\x9c\xaa\xe8\xbf\x9e\xe6\x8e\xa5");
  p+=F("</div><div class=status>");
  p+=F("<span><i data-dot=wifi class='dot "); p+=WiFi.status()==WL_CONNECTED?F("on"):F("off");
  p+=F("'></i>WiFi</span>");
  p+=F("<span><i data-dot=mqtt class='dot "); p+=mqtt.connected()?F("on"):F("off");
  p+=F("'></i>MQTT</span>");
  p+=F("<span><i data-dot=mcu_alive class='dot "); p+=m.mcuAlive?F("on"):F("off");
  p+=F("'></i>MCU</span>");
  p+=F("<span><i data-dot=cs_ok class='dot "); p+=m.csOk?F("on"):F("off");
  p+=F("'></i>CS1258</span>");
  p+=F("</div></div></header><div class=wrap>");

  // Measurement cards
  p+=F("<div class=grid>");
  struct Card{const char*k,*l,*u;};
  Card cards[]={
    {"weight_kg",    "\xe4\xbd\x93\xe9\x87\x8d","kg"},
    {"impedance_ohm","\xe9\x98\xbb\xe6\x8a\x97","\xce\xa9"},
    {"body_fat_percent","\xe4\xbd\x93\xe8\x84\x82\xe7\x8e\x87","%"},
    {"water_percent", "\xe6\xb0\xb4\xe5\x88\x86\xe7\x8e\x87","%"},
    {"bmi",           "BMI",""},
    {"fat_free_mass_kg","\xe5\x8e\xbb\xe8\x84\x82\xe4\xbd\x93\xe9\x87\x8d","kg"},
    {"bmr_kcal",      "\xe5\x9f\xba\xe7\xa1\x80\xe4\xbb\xa3\xe8\xb0\xa2","kcal"},
    {"skeletal_muscle_percent","\xe8\x82\x8c\xe8\x82\x89\xe7\x8e\x87","%"},
    {"bone_mass_kg",  "\xe9\xaa\xa8\xe9\x87\x8f","kg"}
  };
  for(auto&c:cards){
    p+=F("<div class=card><div class=label>"); p+=c.l;
    p+=F("</div><div class=val><span data-k='"); p+=c.k;
    p+=F("'>-</span>");
    if(c.u[0]){ p+=F("<span class=unit>"); p+=c.u; p+=F("</span>"); }
    p+=F("</div></div>");
  }
  p+=F("</div>");

  // Action buttons
  p+=F("<div class=actions>"
       "<button class=btn-primary onclick=\"act('/impedance')\">\xe6\xb5\x8b\xe9\x87\x8f\xe9\x98\xbb\xe6\x8a\x97</button>"
       "<button onclick=\"act('/heater?on=1')\">\xe5\xbc\x80\xe5\x90\xaf\xe5\x8a\xa0\xe7\x83\xad</button>"
       "<button class=btn-danger onclick=\"act('/heater?on=0')\">\xe5\x85\xb3\xe9\x97\xad\xe5\x8a\xa0\xe7\x83\xad</button>"
       "</div>");

  p+=F("<div class=section><h2>称重 MCU 实时诊断</h2>"
       "单轮模式（十进制） <b data-k=profile>–</b> · 配网阶段 <b data-k=phase>–</b> · 12 / 13 请求 <b data-k=ctrl12>–</b> / <b data-k=ctrl13>–</b><br>"
       "保持唤醒 <b data-k=keep_awake>–</b> · 连续收帧 <b data-k=continuous_s>–</b> 秒 · "
       "上次收帧距今 <b data-k=rx_age_ms>–</b> ms<br>"
       "本轮首末帧间隔 <b data-k=session_ms>–</b> ms · 下秤后空秤帧 <b data-k=empty_frames>–</b> 帧 · "
       "空秤首末帧间隔 <b data-k=empty_ms>–</b> ms<br>"
       "ESP 已运行 <b data-k=uptime_s>–</b> 秒 · 复位原因码 <b data-k=reset_cause>–</b> · Wi-Fi 断连 <b data-k=wifi_drops>–</b> 次<br>"
       "串口接收 <b data-k=uart_bytes>–</b> 字节 · 有效帧 <b data-k=uart_frames>–</b> · 已发 <b data-k=uart_tx>–</b> 帧<br>"
       "最近非称重命令 <b data-k=last_ctrl>–</b> · 串口轮询最长间隔 <b data-k=max_service_ms>–</b> ms<br>"
       "网页处理最长耗时 <b data-k=max_web_ms>–</b> ms · 状态接口最长耗时 <b data-k=max_api_ms>–</b> ms<br>"
       "称重帧 <b data-k=rx10>–</b> · 主动发送 <b data-k=probes>–</b> · "
       "掉线 <b data-k=losses>–</b> · 坏帧 <b data-k=rx_errors>–</b><br>"
       "控制字（十进制） <b data-k=flags>–</b> · 重发单位 <b data-k=resync_count>–</b> · 应答 <b data-k=unit_ack>–</b><br>"
       "供电标志匹配 <b data-k=power_hint>–</b> · 允许预热 <b data-k=heat_ready>–</b> · "
       "加热输出 <b data-k=heater>–</b> · 剩余 <b data-k=heat_left_s>–</b> 秒"
       "<div class=note>连续 5 秒无有效称重帧会标记离线。发送保活不会增加收帧数。</div>"
       "<button onclick=\"act('/unit?v=0')\">面板单位 0</button> "
       "<button onclick=\"act('/unit?v=1')\">面板单位 1</button></div>");

  p+=F("<div class=section><h2>面板指示灯 · 实验</h2>"
       "<p>逐项试闪 6 秒，观察秤面变化。圆点显示发送的状态位，实物可能反相、共用或忽略该位。</p>"
       "<div id=lamps>");
  for (int i=0;i<5;i++) {
    p+=F("<div style='display:grid;grid-template-columns:1.1fr 1fr auto;align-items:center;gap:6px;margin:10px 0'>"
         "<span><i class='dot off' data-bit=");p+=String(i);p+=F("></i> ");
    p+=lampNames[i];p+=F("</span><select aria-label='");p+=lampNames[i];
    p+=F("' onchange=\"act('/panel?i=");p+=String(i);p+=F("&m='+this.value)\">");
    for(unsigned j=0;j<modeCount;++j) {
      p+=F("<option value=");p+=String(j);
      if(j==opt.led[i])p+=F(" selected");
      p+=">";p+=lampModes[j];p+=F("</option>");
    }
    p+=F("</select><button onclick=\"act('/panel?test=");p+=String(i);
    p+=F("')\">试闪</button></div>");
  }
  p+=F("</div><p>最近发送 S0 / S1（十进制） <b data-k=s0>–</b> / <b data-k=s1>–</b></p>"
       "<button onclick=\"act('/panel?reset=1')\">全部恢复自动</button>"
       "<p>选择后立即保存。试闪不写入配置。加热、待机和工厂模式不受这里的设置控制。</p></div>");

  // Debounce status hint
  if (personOnScale && !measurementDone) {
    p+=F("<div class=note>\xe8\xaf\xb7\xe4\xbf\x9d\xe6\x8c\x81\xe9\x9d\x99\xe6\xad\xa2\xef\xbc\x8c\xe6\xad\xa3\xe5\x9c\xa8\xe7\xad\x89\xe5\xbe\x85\xe4\xbd\x93\xe9\x87\x8d\xe7\xa8\xb3\xe5\xae\x9a\xe2\x80\xa6</div>"); // 请保持静止，正在等待体重稳定…
  }

  // Settings form
  p+=F("<form method=post action=/save>");

  // Profile
  p+=F("<div class=section><h2>\xe7\x94\xa8\xe6\x88\xb7\xe8\xb5\x84\xe6\x96\x99</h2><div class=row2>");
  p+=F("<label><span>\xe6\x80\xa7\xe5\x88\xab</span><select name=sex>"
       "<option value=1"); if(cfg.male) p+=F(" selected"); p+=F(">\xe7\x94\xb7</option>"
       "<option value=0"); if(!cfg.male) p+=F(" selected"); p+=F(">\xe5\xa5\xb3</option></select></label>");
  p+=F("<label><span>\xe5\xb9\xb4\xe9\xbe\x84</span><input name=age type=number min=10 max=99 value='"); p+=String(cfg.age);
  p+=F("'></label><label><span>\xe8\xba\xab\xe9\xab\x98 (m)</span><input name=ht type=number step=0.01 min=1.0 max=2.5 value='"); p+=String(cfg.heightM,2);
  p+=F("'></label></div></div>");

  // WiFi
  p+=F("<div class=section><h2>WiFi \xe8\xae\xbe\xe7\xbd\xae</h2><div class=row2>");
  p+=F("<label><span>SSID</span><input name=ssid value='"); p+=esc(cfg.ssid);
  p+=F("'></label><label><span>\xe5\xaf\x86\xe7\xa0\x81</span><input name=pass type=password autocomplete=new-password placeholder='留空保留原密码");
  p+=F("'></label></div></div>");

  // MQTT
  p+=F("<div class=section><h2>MQTT \xe8\xae\xbe\xe7\xbd\xae</h2><div class=row2>");
  p+=F("<label><span>\xe6\x9c\x8d\xe5\x8a\xa1\xe5\x99\xa8</span><input name=mh value='"); p+=esc(cfg.mqttHost);
  p+=F("'></label><label><span>\xe7\xab\xaf\xe5\x8f\xa3</span><input name=mp type=number value='"); p+=String(cfg.mqttPort);
  p+=F("'></label><label><span>\xe7\x94\xa8\xe6\x88\xb7\xe5\x90\x8d</span><input name=mu value='"); p+=esc(cfg.mqttUser);
  p+=F("'></label><label><span>\xe5\xaf\x86\xe7\xa0\x81</span><input name=mw type=password autocomplete=new-password placeholder='留空保留原密码");
  p+=F("'></label></div></div>");

  p+=F("<div class=section><h2>面板与待机</h2><label>保持 MCU 唤醒（实验）<select name=hold>"
       "<option value=1"); if(opt.hold)p+=F(" selected");p+=F(">收帧后才补发，失联即停</option>"
       "<option value=0"); if(!opt.hold)p+=F(" selected");p+=F(">v1.0 兼容，默认仅应答</option></select></label>"
       "<label>空秤失联前的额外尝试<select name=resync><option value=0>关闭</option>"
       "<option value=1");if(opt.resync)p+=F(" selected");
  p+=F(">静默 3 秒后重发原单位（实验）</option></select></label>"
       "<p>此选项会发送单位命令，每半小时最多一次。默认关闭。</p>");
  p+=F("</div>");
  // Heater
  p+=F("<div class=section><h2>\xe5\x8a\xa0\xe7\x83\xad\xe5\x99\xa8</h2><div class=row2>");
  p+=F("<label>加热输出<select name=hp><option value=-1>禁用</option><option value=13");
  if(cfg.heaterPin==13)p+=F(" selected");
  p+=F(">GPIO13 高电平</option></select></label>"
       "<label>最大加热时间（秒）<input name=hmax type=number min=1 max=600 value='");
  p+=String(cfg.heaterMaxSec);
  p+=F("'></label><label>已验证的外接电源标志<select name=power><option value=0>未知，禁止加热</option>");
  for (int mask=128;mask>=32;mask/=2) {
    p+=F("<option value=");p+=String(mask);if(opt.powerMask==mask)p+=F(" selected");
    p+=F(">掩码 ");p+=String(mask);p+=F("</option>");
  }
  p+=F("</select></label></div><div class=note>只有确认插拔 USB 与对应位一致后才可选用。"
       "仅限有人看护的空秤预热，无温控反馈。上秤、失联或更新均会停止，需重新手动开启。</div></div>");

  // OTA
  p+=F("<div class=section><h2>\xe5\x9b\xba\xe4\xbb\xb6\xe5\x8d\x87\xe7\xba\xa7</h2>");
  p+=F("<label><span>OTA \xe5\xaf\x86\xe7\xa0\x81</span><input name=op type=password autocomplete=new-password placeholder='留空保留原密码");
  p+=F("'></label><p style='margin-top:8px'><a href=/update>\xe7\xbd\x91\xe9\xa1\xb5\xe5\x8d\x87\xe7\xba\xa7 (Web Update)</a></p></div>");

  // Save
  p+=F("<div style='margin:20px 0'><input type=submit class=btn-primary value='"
       "\xe4\xbf\x9d\xe5\xad\x98\xe8\xae\xbe\xe7\xbd\xae'></div></form>");

  // Advanced (collapsible)
  p+=F("<details><summary>\xe9\xab\x98\xe7\xba\xa7\xe8\xae\xbe\xe7\xbd\xae / \xe8\xb0\x83\xe8\xaf\x95\xe4\xbf\xa1\xe6\x81\xaf</summary>");

  p+=F("<div class=section style='margin-top:12px'><h2>\xe4\xb8\xb2\xe5\x8f\xa3\xe6\xa0\xa1\xe5\x87\x86</h2>"
       "<form method=post action=/save><div class=row2>");
  p+=F("<label><span>\xe6\xb3\xa2\xe7\x89\xb9\xe7\x8e\x87</span><select name=baud>");
  const uint32_t bauds[]={9600,19200,38400,57600,74880,115200};
  for(auto b:bauds){p+=F("<option value=");p+=String(b);if(b==cfg.mcuBaud)p+=F(" selected");p+=">";p+=String(b);p+=F("</option>");}
  p+=F("</select></label>");
  p+=F("<label><span>\xe4\xbd\x93\xe9\x87\x8d\xe9\xab\x98\xe5\xad\x97\xe8\x8a\x82</span><input name=whi type=number value='"); p+=String(cfg.weightHi);
  p+=F("'></label><label><span>\xe4\xbd\x93\xe9\x87\x8d\xe4\xbd\x8e\xe5\xad\x97\xe8\x8a\x82</span><input name=wlo type=number value='"); p+=String(cfg.weightLo);
  p+=F("'></label><label><span>\xe9\x99\xa4\xe6\x95\xb0</span><input name=wdiv type=number step=0.01 value='"); p+=String(cfg.weightDiv,2);
  p+=F("'></label><label><span>\xe5\x81\x8f\xe7\xa7\xbb (kg)</span><input name=woff type=number step=0.01 value='"); p+=String(cfg.weightOffset,2);
  p+=F("'></label><label><span>\xe9\x98\xbb\xe6\x8a\x97\xe7\xb3\xbb\xe6\x95\xb0</span><input name=zs type=number step=0.001 value='"); p+=String(cfg.zScale,3);
  p+=F("'></label><label><span>\xe9\x98\xbb\xe6\x8a\x97\xe5\x81\x8f\xe7\xa7\xbb</span><input name=zo type=number step=0.1 value='"); p+=String(cfg.zOffset,1);
  p+=F("'></label></div><input type=submit value='\xe4\xbf\x9d\xe5\xad\x98'></form></div>");

  // CS1258 debug
  p+=F("<div class=section><h2>CS1258 \xe8\xb0\x83\xe8\xaf\x95\xe6\x97\xa5\xe5\xbf\x97</h2><pre>");
  p+=m.csLog;
  p+=F("\nshort_adc: "); p+=String(m.shortAdc);
  p+=F("  cal_a: "); p+=String(m.calA);
  p+=F("  cal_b: "); p+=String(m.calB);
  struct ChD{const char*n;ChResult*r;};
  ChD chs[]={{"EB lrLeg",&m.lrLeg},{"BE rlLeg",&m.rlLeg},{"14 lrHand",&m.lrHand},
    {"DB rLeg",&m.rLeg},{"8E lLeg",&m.lLeg},{"3C lhLl",&m.lhLl},
    {"28 lhRl",&m.lhRl},{"7D rhLl",&m.rhLl},{"69 rhRl",&m.rhRl}};
  for(auto&c:chs){char ln[60];snprintf(ln,sizeof(ln),"\n  %s: raw=%lu ohm=%u",c.n,(unsigned long)c.r->raw,c.r->ohm);p+=ln;}
  p+=F("\nbodyRes:"); p+=String(m.bodyRes);
  p+=F(" zEff:"); p+=String(m.zEffOhm,1);
  p+=F(" valid:"); p+=m.bodyValid?F("YES"):F("NO");
  p+=F("</pre></div>");

  // MCU debug
  p+=F("<div class=section><h2>MCU \xe8\xb0\x83\xe8\xaf\x95</h2><pre>");
  p+=F("\xe6\xb3\xa2\xe7\x89\xb9\xe7\x8e\x87: "); p+=String(cfg.mcuBaud);
  p+=F("\n\xe4\xb8\x8a\xe6\xac\xa1 0x10 ("); p+=String(m.lastCmd10Len); p+=F("B): ");
  p+=m.lastCmd10Len?hexDump(m.lastCmd10,m.lastCmd10Len):F("(\xe6\x97\xa0)");
  if(m.lastCmd10Len>3){uint8_t pl=m.lastCmd10[1]>1?m.lastCmd10[1]-1:0;p+=F("\npayload:");
    for(uint8_t i=0;i<pl&&(3+i)<m.lastCmd10Len;i++){char t[16];snprintf(t,sizeof(t)," [%u]=%02X",i,m.lastCmd10[3+i]);p+=t;}}
  p+=F("</pre></div>");

  p+=F("</details>");

  // Footer
  p+=F("<div style='text-align:center;color:#ccc;font-size:12px;padding:20px 0'>"
       "\xe6\x96\x90\xe8\xae\xaf S7 \xe4\xbd\x93\xe8\x84\x82\xe7\xa7\xa4 &middot; "
       "<a href=/api/state>JSON API</a></div>");

  p+=F("</div></body></html>");
  web.send(200, "text/html; charset=utf-8", p);
}

static void applySave() {
  heaterOff();
  if (web.arg("op").length() && web.arg("op")!=cfg.otaPass) {
    webOtaChanged=true;
    restartAt=millis()+2000;
  }
  if(web.hasArg("ssid"))cpStr(cfg.ssid,sizeof(cfg.ssid),web.arg("ssid").c_str());
  if(web.arg("pass").length())cpStr(cfg.pass,sizeof(cfg.pass),web.arg("pass").c_str());
  if(web.hasArg("mh"))cpStr(cfg.mqttHost,sizeof(cfg.mqttHost),web.arg("mh").c_str());
  if(web.hasArg("mp"))cfg.mqttPort=(uint16_t)web.arg("mp").toInt();
  if(web.hasArg("mu"))cpStr(cfg.mqttUser,sizeof(cfg.mqttUser),web.arg("mu").c_str());
  if(web.arg("mw").length())cpStr(cfg.mqttPass,sizeof(cfg.mqttPass),web.arg("mw").c_str());
  if(web.arg("op").length())cpStr(cfg.otaPass,sizeof(cfg.otaPass),web.arg("op").c_str());
  if(web.hasArg("sex"))cfg.male=web.arg("sex").toInt()?1:0;
  if(web.hasArg("age"))cfg.age=(uint8_t)web.arg("age").toInt();
  if(web.hasArg("ht"))cfg.heightM=web.arg("ht").toFloat();
  if(web.hasArg("baud")){uint32_t b=(uint32_t)web.arg("baud").toInt();if(b>=9600&&b<=115200)cfg.mcuBaud=b;}
  if(web.hasArg("whi"))cfg.weightHi=(uint8_t)web.arg("whi").toInt();
  if(web.hasArg("wlo"))cfg.weightLo=(uint8_t)web.arg("wlo").toInt();
  if(web.hasArg("wdiv")){float d=web.arg("wdiv").toFloat();if(d>0)cfg.weightDiv=d;}
  if(web.hasArg("woff"))cfg.weightOffset=web.arg("woff").toFloat();
  if(web.hasArg("zs"))cfg.zScale=web.arg("zs").toFloat();
  if(web.hasArg("zo"))cfg.zOffset=web.arg("zo").toFloat();
  if(web.hasArg("resync"))opt.resync=web.arg("resync")=="1";
  if(web.hasArg("hold"))opt.hold=web.arg("hold")=="1";
  if(web.hasArg("power")) {
    String v=web.arg("power");
    opt.powerMask=v=="128"?128:v=="64"?64:v=="32"?32:0;
  }
  if(web.hasArg("hp"))cfg.heaterPin=web.arg("hp")=="13"?13:-1;
  if(web.hasArg("hmax")){int v=web.arg("hmax").toInt();if(v>0&&v<=600)cfg.heaterMaxSec=(uint16_t)v;}
  saveConfig();
  calcBodyComp();
}



static void sendSaveOk() {
  String p;
  p += F("<!DOCTYPE html><html><head><meta charset=utf-8>"
    "<meta name=viewport content='width=device-width,initial-scale=1'>"
    "<title>\xe4\xbf\x9d\xe5\xad\x98\xe6\x88\x90\xe5\x8a\x9f</title>"
    "<style>body{background:#1a1a2e;color:#e0e0e0;font-family:system-ui;display:flex;"
    "justify-content:center;align-items:center;min-height:100vh;margin:0}"
    ".box{text-align:center;background:#16213e;padding:2em 3em;border-radius:12px;"
    "box-shadow:0 4px 20px rgba(0,0,0,.4)}"
    "h2{color:#4fc3f7;margin-top:0}p{margin:.8em 0;font-size:1.1em}"
    ".hint{color:#999;font-size:.9em}a{color:#4fc3f7}</style></head><body>"
    "<div class=box><h2>\xe8\xae\xbe\xe7\xbd\xae\xe5\xb7\xb2\xe4\xbf\x9d\xe5\xad\x98</h2>"
    "<p>\xe6\xad\xa3\xe5\x9c\xa8\xe8\xbf\x9e\xe6\x8e\xa5 WiFi\xe2\x80\xa6</p>");
  // 设置已保存 / 正在连接 WiFi...
  if (cfg.ssid[0]) {
    p += F("<p>SSID: <b>");
    p += esc(String(cfg.ssid));
    p += F("</b></p>"
      "<p class=hint>\xe8\xae\xbe\xe5\xa4\x87\xe5\xb0\x86\xe8\x87\xaa\xe5\x8a\xa8\xe5\x85\xb3\xe9\x97\xad\xe7\x83\xad\xe7\x82\xb9\xe3\x80\x82</p>"
      "<p class=hint>\xe8\xaf\xb7\xe8\xbf\x9e\xe6\x8e\xa5\xe5\x88\xb0\xe5\x90\x8c\xe4\xb8\x80 WiFi \xe5\x90\x8e\xe8\xae\xbf\xe9\x97\xae\xe7\xa7\xa4\xe7\x9a\x84\xe6\x96\xb0 IP\xe3\x80\x82</p>");
    // 设备将自动关闭热点。请连接到同一 WiFi 后访问秤的新 IP。
  } else {
    p += F("<p class=hint>\xe6\x9c\xaa\xe8\xae\xbe\xe7\xbd\xae WiFi\xef\xbc\x8c\xe7\x83\xad\xe7\x82\xb9\xe4\xbb\x8d\xe7\x84\xb6\xe5\xbc\x80\xe5\x90\xaf\xe3\x80\x82</p>");
    // 未设置 WiFi，热点仍然开启。
  }
  p += F("<p style='margin-top:1.5em'><a href='/'>\xe8\xbf\x94\xe5\x9b\x9e\xe9\xa6\x96\xe9\xa1\xb5</a></p>"
    "</div></body></html>");
  // 返回首页
  web.send(200, "text/html", p);
}

static bool requireAdmin() {
  if (!cfg.otaPass[0] || web.authenticate("admin",cfg.otaPass)) return true;
  web.requestAuthentication();
  return false;
}
static void setupWeb() {
  web.on("/trial",HTTP_POST,[]{
    if(!requireAdmin()) return;
    String v=web.arg("mode");
    unsigned p=v=="14"?20:v=="1C"?28:v=="34"?52:v=="3C"?60:v=="stock"?1:0;
    if(!p && v!="off"){web.send(400,"text/plain","invalid");return;}
    if(p && (m.mcuAlive || heaterOn || scanning || Update.isRunning())){
      web.send(409,"text/plain","busy");return;
    }
    endTrial();profile=p;armedAt=millis();
    web.send(200,"text/plain","OK");
  });
  if(cfg.otaPass[0])httpUpdater.setup(&web,"/update","admin",cfg.otaPass);
  else httpUpdater.setup(&web,"/update");
  web.on("/",HTTP_GET,[]{ if (requireAdmin()) handleRoot(); });
  web.on("/api/state",HTTP_GET,[]{
    const uint32_t started=millis();
    // Bound slow polling clients without changing upload or OTA timeouts.
    web.client().setTimeout(250);
    web.send(200,"application/json",stateJson());
    uint32_t elapsed=millis()-started;
    if (elapsed>maxApiMs) maxApiMs=elapsed;
  });
  // Toggle the experiment without reconnecting Wi-Fi or wiping the counters.
  web.on("/hold",HTTP_POST,[]{
    if (!requireAdmin()) return;
    String v=web.arg("on");
    if (v!="0" && v!="1") {web.send(400,"text/plain","Expected on=0 or 1"); return;}
    opt.hold=v=="1";
    if (!opt.hold) heaterOff();
    saveConfig();
    pubState();
    web.send(200,"text/plain","OK");
  });
  web.on("/save",HTTP_POST,[]{
    if (!requireAdmin()) return;
    uint32_t oldBaud=cfg.mcuBaud;
    heaterOff();
    if (mqtt.connected()) {
      mqtt.publish((topicBase()+"/availability").c_str(),"offline",true);
      mqtt.disconnect();
    }
    applySave();
    if(cfg.mcuBaud!=oldBaud){Serial.end();Serial.begin(cfg.mcuBaud);}
    endTrial();rx={}; linkState={}; m.mcuAlive=false;
    releaseScale();
    sendSaveOk();
    wifiReconnectPending=true; wifiReconnectAt=millis()+500;
  });
  web.on("/panel",HTTP_POST,[]{
    if (!requireAdmin()) return;
    auto oneDigit=[](String v,int limit) {
      return v.length()==1 && v[0]>='0' && v[0]<'0'+limit ? v[0]-'0' : -1;
    };
    int t=oneDigit(web.arg("test"),5);
    int i=oneDigit(web.arg("i"),5), mode=oneDigit(web.arg("m"),modeCount);
    if (t>=0) {
      if (!m.mcuAlive) { web.send(409,"text/plain; charset=utf-8","请先唤醒称重 MCU"); return; }
      preview=t; previewStart=millis();
    } else if(web.arg("reset")=="1" || (i>=0 && mode>=0)) {
      preview=-1;
      if (web.arg("reset")=="1") memset(opt.led,0,sizeof(opt.led));
      else opt.led[i]=mode;
      saveConfig();
    } else { web.send(400,"text/plain","Invalid LED setting"); return; }
    mcuSendStatus10();
    pubState();
    web.send(200,"text/plain","OK");
  });
  web.on("/unit",HTTP_POST,[]{
    if (!requireAdmin()) return;
    String unit=web.arg("v");
    if ((unit=="0" || unit=="1") && setPanelUnit(unit=="1")) web.send(202,"text/plain","OK");
    else web.send(409,"text/plain; charset=utf-8","需要空秤、加热关闭且收到完整状态帧，请稍后重试。");
  });
  web.on("/impedance",HTTP_POST,[]{
    if (!requireAdmin()) return;
    bool ok=scanNow(); pubState();
    web.send(ok?200:409,"text/plain; charset=utf-8",ok?"OK":"请站稳并接触电极，查看阻抗调试信息。");
  });
  web.on("/heater",HTTP_POST,[]{
    if (!requireAdmin()) return;
    bool ok=requestHeat(web.arg("on")=="1",false); pubState();
    web.send(ok?200:409,"text/plain; charset=utf-8",ok?"OK":"预热已锁定，请检查外接电源、保持唤醒、空秤及 GPIO 设置。");
  });
  web.begin();
}

void setup() {
  digitalWrite(13,LOW); pinMode(13,OUTPUT); heaterOff();
  resetCause=ESP.getResetInfoPtr()->reason;
  loadConfig();
  Serial.setRxBufferSize(1024);
  Serial.begin(cfg.mcuBaud);
  pinMode(PIN_CS,OUTPUT); pinMode(PIN_CLK,OUTPUT); pinMode(PIN_DIO,INPUT);
  digitalWrite(PIN_CS,HIGH); digitalWrite(PIN_CLK,HIGH);
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.hostname(S7_DEVICE_ID);
  if(cfg.ssid[0]) WiFi.begin(cfg.ssid,cfg.pass);
  else startAP();
  setupWeb();
  setupOTA();
}

void loop() {
  serviceLink();
  bool up=WiFi.status()==WL_CONNECTED;
  if (wifiPreviouslyUp && !up) ++wifiDrops;
  wifiPreviouslyUp=up;
  if (webOtaChanged && (int32_t)(millis()-restartAt)>=0) { heaterOff(); ESP.restart(); return; }
  if (wifiReconnectPending && (int32_t)(millis()-wifiReconnectAt)>=0) {
    wifiReconnectPending=false;
    if(cfg.ssid[0]) WiFi.begin(cfg.ssid,cfg.pass);
    else { WiFi.disconnect(); startAP(); }
    lastWifiMs=millis();
  }
  if(cfg.ssid[0] && WiFi.status()!=WL_CONNECTED && !wifiReconnectPending &&
      millis()-lastWifiMs>WIFI_RETRY_MS) {
    lastWifiMs=millis();
    WiFi.begin(cfg.ssid,cfg.pass);
  }
  if (!wifiReconnectPending && !heaterOn) connectMqtt();
  serviceLink();
  mqtt.loop();
  serviceLink();
  uint32_t webStart=millis();
  web.handleClient();
  uint32_t webMs=millis()-webStart;
  if (webMs>maxWebMs) maxWebMs=webMs;
  serviceLink();
  ArduinoOTA.handle();
  serviceLink();
  static uint32_t staConnectedSince=0;
  if (WiFi.status()==WL_CONNECTED) {
    if (!staConnectedSince) staConnectedSince=millis();
    if (apOn && millis()-staConnectedSince>10000) stopAP();
  } else {
    staConnectedSince=0;
    if (!apOn && cfg.ssid[0] && millis()>60000) startAP();
  }

  // Only a fresh measurement can complete the stability interval.
  if (newSample && personOnScale && m.mcuAlive && !measurementDone) {
    newSample=false;
    if (m.lastFrameMs-weightStableSince >= WEIGHT_STABLE_MS) {
      if (!weightSettled) {
        weightSettled=haveResult=true;
        finalWeight=stableWeight;
        m.bodyValid=false;
        m.zEffOhm=m.ffmKg=m.fatPct=m.waterPct=m.bmr=m.musKg=m.musPct=m.boneKg=0;
        calcBodyComp();
        dirty=true;
      }
      if (!m.csInitAttempts || millis()-m.lastImpedMs >= IMPEDANCE_COOL_MS) scanNow();
    }
  }
  if (mqtt.connected() && ((dirty && millis()-lastPub>=200) ||
      millis()-lastPub >= (heaterOn || personOnScale ? 3000u : 30000u))) pubState();
  yield();
}
