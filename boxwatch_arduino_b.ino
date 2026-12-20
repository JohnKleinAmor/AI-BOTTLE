// =======================================================================================
// BoxWatch - ARDUINO PRO MINI "B"  (sensors, display, network side)        CpE 414
// ---------------------------------------------------------------------------------------
// Board: Arduino Pro Mini 3.3 V / 8 MHz (ATmega328P).
//
//   D2  <- ESP-01S TX  (INT0: wake-up pin)      D9   green LED        A1  buzzer
//   D3  -> ESP-01S RX                           D10  red LED          A2  <- Arduino A TX (link)
//   D4  HX711 DT   D5 HX711 SCK                                       A3  -> Arduino A RX (link)
//   D6  IR sensor  D7 reed switch                                     A4/A5 LCD I2C
//   Unused (input with pull-up): D0, D1, D8, D11, D12, A0.   A6/A7 are analog-only pins.
//
// MEMORY FIXES in this version
//   * SD card removed. Offline readings are saved in the internal EEPROM (140 rows).
//   * All LCD text is stored in flash with F() instead of RAM.
//
// Libraries: BoxSensors, BoxComm, and from the Library Manager: LiquidCrystal I2C
// (Frank de Brabander). Wire and EEPROM come with the IDE.
// Tip: in SoftwareSerial.h set _SS_MAX_RX_BUFF to 32 to save 64 more bytes of RAM.
// =======================================================================================

#include <Wire.h>
#include <EEPROM.h>
#include <SoftwareSerial.h>
#include <LiquidCrystal_I2C.h>
#include <avr/sleep.h>
#include <avr/power.h>
#include <avr/pgmspace.h>
#include <BoxSensors.h>   // our sensor library
#include <BoxComm.h>      // our communication protocol library

// ------------------------------------------------------------------ pins
const uint8_t PIN_ESP_RX = 2;      // Arduino receives here  (ESP_TX_D2)  also INT0
const uint8_t PIN_ESP_TX = 3;      // Arduino sends here     (ESP_RX_D3)
const uint8_t PIN_CELL_DT = 4;
const uint8_t PIN_CELL_SCK = 5;
const uint8_t PIN_IR = 6;
const uint8_t PIN_REED = 7;
const uint8_t PIN_LED_GREEN = 9;
const uint8_t PIN_LED_RED = 10;
const uint8_t PIN_BUZZER = A1;
const uint8_t PIN_LINK_RX = A2;    // <- Arduino A
const uint8_t PIN_LINK_TX = A3;    // -> Arduino A
const uint8_t UNUSED_PINS[] = {0, 1, 8, 11, 12, A0};   // never leave a pin floating

// ------------------------------------------------------------------ settings you may change
const float SCALE_FACTOR = 420.0;          // load cell calibration
const long PARCEL_MIN_G = 20;              // IR says empty but more than this = parcel
const bool IR_ACTIVE_LOW = true;           // false if "Parcel" shows when the box is empty
const bool REED_CLOSED_LOW = true;         // false if "Door" is backwards on the website
const uint8_t LCD_ADDRESS = 0x27;          // try 0x3F if the LCD stays blank
const uint16_t STATUS_MS = 5000;           // live data period (AUTO)
const uint16_t UNLOCK_MS = 8000;           // how long the door stays unlocked
const uint32_t ESP_BAUD = 9600;            // must match the ESP-01S sketch
const uint32_t LINK_BAUD = 9600;           // must match Arduino A

// ------------------------------------------------------------------ the three modes
enum Mode : uint8_t { MODE_AUTO, MODE_MAINTENANCE, MODE_SLEEP };
enum Flow : uint8_t { FLOW_IDLE, FLOW_UNLOCKED, FLOW_DOOR_OPEN, FLOW_SETTLE };
enum Purpose : uint8_t { FOR_RIDER, FOR_OWNER };
enum Job : uint8_t { JOB_NONE, JOB_STATUS, JOB_LOG, JOB_SYNC, JOB_KEYPAD, JOB_RFID, JOB_DEPOSIT, JOB_RETRIEVED, JOB_ALERT };
enum SleepPhase : uint8_t { SL_NONE, SL_TELL_SERVER, SL_WAIT_PEER };

// ------------------------------------------------------------------ objects
SoftwareSerial espSerial(PIN_ESP_RX, PIN_ESP_TX);
SoftwareSerial linkSerial(PIN_LINK_RX, PIN_LINK_TX);
LiquidCrystal_I2C lcd(LCD_ADDRESS, 16, 2);

LoadCellSensor loadCell(PIN_CELL_DT, PIN_CELL_SCK, SCALE_FACTOR);
IrSensor ir(PIN_IR, IR_ACTIVE_LOW);
ReedSensor reed(PIN_REED, REED_CLOSED_LOW);
Led ledGreen(PIN_LED_GREEN);
Led ledRed(PIN_LED_RED);
Buzzer buzzer(PIN_BUZZER);

char ioBuf[224];                           // JSON out, then the server's answer back in
EspBridge esp(espSerial, ioBuf, sizeof(ioBuf), 4000);
BoxLink peer(linkSerial);                  // Arduino A

// ------------------------------------------------------------------ state
Mode mode = MODE_AUTO;
Flow flow = FLOW_IDLE;
Purpose purpose = FOR_RIDER;
SleepPhase sleepPhase = SL_NONE;
Job curJob = JOB_NONE;

unsigned long flowSince = 0, settleUntil = 0, msgUntil = 0, alarmUntil = 0, alarmToggle = 0;
unsigned long lastStatusMs = 0, lastLogMs = 0, lastSyncTry = 0, sleepPhaseSince = 0, lastReminder = 0;
bool solenoidOn = false;                   // what we last told Arduino A (true = unlocked)
unsigned long solenoidOffAt = 0;           // we know when a timed unlock ends
bool forcedReported = false, serverOk = false, learning = false, chkPending = false, asleepFlag = false;

// requests waiting to go out (only one HTTP request runs at a time)
bool wantStatus = true, wantLog = false, wantSync = false, wantKeypad = false, wantRfid = false;
bool wantDeposit = false, wantRetrieved = false, wantAlert = false;
uint8_t depositTries = 0, alertTries = 0;
uint8_t syncRows = 0;                      // rows in the batch being synced
char code[22] = "";                        // order number being typed
char uidBuf[22] = "";
char alertReason = 'f';                    // f = forced, t = tamper
bool depositParcel = false;
long depositWeight = 0;

// time: the server tells us the epoch time in every answer; we count on from there
uint32_t epochBase = 0;
unsigned long epochSyncMs = 0;
bool timeKnown = false;
uint16_t logEverySec = 180;                // the website sets this (3-5 min)

// ------------------------------------------------------------------ EEPROM backlog
// Readings taken while the server is unreachable. 140 rows x 7 bytes (time 4, weight 2, flags 1).
struct LogRow { uint32_t t; long weightG; uint8_t parcel, door, locked; };
LogRow logRow;
uint16_t pendingRows = 0;

const uint16_t EE_BASE = 16, EE_ROW = 7, EE_SLOTS = 140;
uint8_t syncIdx[2];

volatile bool wokeByEsp = false;
void wakeISR() {                            // INT0: the ESP-01S pulled D2 low
  EIMSK &= ~_BV(INT0);                      // one shot: stop the LOW-level interrupt re-firing
  wokeByEsp = true;
}

// ======================================================================= small helpers
uint32_t epochNow() { return epochBase + (millis() - epochSyncMs) / 1000UL; }
const char* modeName(Mode m) { return m == MODE_AUTO ? "AUTO" : m == MODE_MAINTENANCE ? "MAINTENANCE" : "SLEEP"; }
bool parcelInside() { return ir.present() || loadCell.grams() > PARCEL_MIN_G; }

void onListen(bool toEsp) {                 // SoftwareSerial listens on ONE pin at a time
  if (toEsp) espSerial.listen(); else linkSerial.listen();
}

// ---- LCD helpers: text can live in RAM (const char*) or flash (F("..."))
void lcdLineX(uint8_t row, const char* text, bool fromFlash) {
  char line[17];
  uint8_t i = 0;
  while (i < 16) {
    char c = fromFlash ? (char)pgm_read_byte(text + i) : text[i];
    if (!c) break;
    line[i++] = c;
  }
  while (i < 16) line[i++] = ' ';
  line[16] = 0;
  lcd.setCursor(0, row);
  lcd.print(line);
}

void lcdShow(const char* a, const char* b, uint16_t h = 0) {
  lcdLineX(0, a, false); lcdLineX(1, b, false);
  msgUntil = h ? millis() + h : 0;
}
void lcdShow(const __FlashStringHelper* a, const __FlashStringHelper* b, uint16_t h = 0) {
  lcdLineX(0, (const char*)a, true); lcdLineX(1, (const char*)b, true);
  msgUntil = h ? millis() + h : 0;
}
void lcdShow(const __FlashStringHelper* a, const char* b, uint16_t h = 0) {
  lcdLineX(0, (const char*)a, true); lcdLineX(1, b, false);
  msgUntil = h ? millis() + h : 0;
}
void lcdShow(const char* a, const __FlashStringHelper* b, uint16_t h = 0) {
  lcdLineX(0, a, false); lcdLineX(1, (const char*)b, true);
  msgUntil = h ? millis() + h : 0;
}

void showIdle() {
  msgUntil = 0;
  if (mode == MODE_MAINTENANCE) return lcdShow(F("Maintenance"), F("Auto mode paused"));
  if (learning) return lcdShow(F("Tap your card"), F("to enroll it"));
  if (code[0]) {
    char shown[17];
    uint8_t n = strlen(code);
    strncpy(shown, n > 16 ? code + n - 16 : code, 16);
    shown[n > 16 ? 16 : n] = 0;
    return lcdShow(F("Order no. then #"), shown);
  }
  lcdShow(serverOk ? F("BoxWatch ready") : F("Offline: saving"), F("Enter order no."));
}

void startAlarm(uint16_t ms) { alarmUntil = millis() + ms; alarmToggle = 0; }

void lockDoor() {                            // tell Arduino A to release the relay
  peer.send('L');
  solenoidOn = false;
}

void unlockDoor(uint32_t ms) {               // 0 = hold (maintenance, A caps it at 60 s)
  char arg[12];
  ultoa(ms, arg, 10);
  peer.send('U', arg);
  solenoidOn = true;
  solenoidOffAt = ms ? millis() + ms : 0;
}

void startUnlock(Purpose why, const char* line1) {
  purpose = why;
  unlockDoor(UNLOCK_MS);
  ledGreen.set(true);
  buzzer.beep(120);
  lcdShow(line1, F("Pull door now"));
  flow = FLOW_UNLOCKED;
  flowSince = millis();
}

// ======================================================================= EEPROM backlog
bool eeValid(uint8_t i) {
  uint32_t t;
  EEPROM.get(EE_BASE + i * EE_ROW, t);
  return t > 1577836800UL && t < 4000000000UL;      // erased (0xFFFFFFFF) or cleared (0) = free slot
}

void eeCountPending() {
  pendingRows = 0;
  for (uint8_t i = 0; i < EE_SLOTS; i++) if (eeValid(i)) pendingRows++;
}

void eeAppend(const LogRow& r) {
  for (uint8_t i = 0; i < EE_SLOTS; i++) {
    if (eeValid(i)) continue;
    uint16_t a = EE_BASE + i * EE_ROW;
    long wl = r.weightG;
    if (wl > 32767L) wl = 32767L;
    if (wl < -32768L) wl = -32768L;
    int16_t w = (int16_t)wl;
    uint8_t f = r.parcel | (r.door << 1) | (r.locked << 2);
    EEPROM.put(a + 4, w);
    EEPROM.update(a + 6, f);
    EEPROM.put(a, r.t);                              // time last, so a half-written row stays invalid
    pendingRows++;
    return;
  }                                                  // full: the newest reading is dropped
}

uint8_t eeReadRows(LogRow* rows, uint8_t maxRows) {
  uint8_t n = 0;
  for (uint8_t i = 0; i < EE_SLOTS && n < maxRows; i++) {
    if (!eeValid(i)) continue;
    uint16_t a = EE_BASE + i * EE_ROW;
    int16_t w;
    EEPROM.get(a, rows[n].t);
    EEPROM.get(a + 4, w);
    uint8_t f = EEPROM.read(a + 6);
    rows[n].weightG = w;
    rows[n].parcel = f & 1;
    rows[n].door = (f >> 1) & 1;
    rows[n].locked = (f >> 2) & 1;
    syncIdx[n++] = i;
  }
  return n;
}

void eeClearSynced(uint8_t n) {
  for (uint8_t k = 0; k < n; k++) {
    uint32_t zero = 0;
    EEPROM.put(EE_BASE + syncIdx[k] * EE_ROW, zero);
  }
}

// ======================================================================= requests to the server
void buildStatus() {
  snprintf_P(ioBuf, sizeof(ioBuf),
             PSTR("{\"doorClosed\":%d,\"locked\":%d,\"parcel\":%d,\"weightG\":%ld,\"mode\":\"%s\","
                  "\"out\":{\"sol\":%d,\"buz\":%d,\"lg\":%d,\"lr\":%d},\"pending\":%u,\"chk\":%d,\"asleep\":%d}"),
             reed.closed() ? 1 : 0, solenoidOn ? 0 : 1, parcelInside() ? 1 : 0, loadCell.grams(),
             modeName(mode), solenoidOn ? 1 : 0, buzzer.get() ? 1 : 0, ledGreen.get() ? 1 : 0,
             ledRed.get() ? 1 : 0, pendingRows, chkPending ? 1 : 0, asleepFlag ? 1 : 0);
}

bool startJob(Job j, const char* path) {
  if (!esp.request(path)) return false;
  curJob = j;
  return true;
}

void startNextJob() {
  if (esp.state() != EspBridge::IDLE) return;
  // In SLEEP preparation only the "I am going to sleep" status may go out.
  if (sleepPhase == SL_TELL_SERVER) {
    if (wantStatus) { wantStatus = false; buildStatus(); startJob(JOB_STATUS, "/status"); }
    return;
  }
  if (wantAlert) {
    snprintf_P(ioBuf, sizeof(ioBuf), PSTR("{\"reason\":\"%s\"}"), alertReason == 't' ? "tamper" : "forced");
    wantAlert = false;
    startJob(JOB_ALERT, "/alert");
  } else if (wantKeypad) {
    snprintf_P(ioBuf, sizeof(ioBuf), PSTR("{\"code\":\"%s\"}"), code);
    wantKeypad = false;
    startJob(JOB_KEYPAD, "/keypad");
  } else if (wantRfid) {
    snprintf_P(ioBuf, sizeof(ioBuf), PSTR("{\"uid\":\"%s\"}"), uidBuf);
    wantRfid = false;
    startJob(JOB_RFID, "/rfid");
  } else if (wantDeposit || wantRetrieved) {
    snprintf_P(ioBuf, sizeof(ioBuf), PSTR("{\"parcel\":%d,\"weightG\":%ld}"), depositParcel ? 1 : 0, depositWeight);
    bool dep = wantDeposit;
    startJob(dep ? JOB_DEPOSIT : JOB_RETRIEVED, dep ? "/deposit" : "/retrieved");
  } else if (wantLog) {
    logRow.t = epochNow();
    logRow.weightG = loadCell.grams();
    logRow.parcel = parcelInside() ? 1 : 0;
    logRow.door = reed.closed() ? 1 : 0;
    logRow.locked = solenoidOn ? 0 : 1;
    snprintf_P(ioBuf, sizeof(ioBuf), PSTR("{\"rows\":[{\"t\":%lu,\"weightG\":%ld,\"parcel\":%d,\"door\":%d,\"locked\":%d}]}"),
               (unsigned long)logRow.t, logRow.weightG, logRow.parcel, logRow.door, logRow.locked);
    wantLog = false;
    startJob(JOB_LOG, "/log");
  } else if (wantSync) {
    LogRow rows[2];
    uint8_t n = eeReadRows(rows, 2);
    wantSync = false;
    if (!n) { pendingRows = 0; return; }             // nothing left to send
    int len = snprintf_P(ioBuf, sizeof(ioBuf), PSTR("{\"buffered\":1,\"rows\":["));
    for (uint8_t i = 0; i < n; i++) {
      len += snprintf_P(ioBuf + len, sizeof(ioBuf) - len, PSTR("%s{\"t\":%lu,\"weightG\":%ld,\"parcel\":%d,\"door\":%d,\"locked\":%d}"),
                        i ? "," : "", (unsigned long)rows[i].t, rows[i].weightG, rows[i].parcel, rows[i].door, rows[i].locked);
    }
    snprintf_P(ioBuf + len, sizeof(ioBuf) - len, PSTR("]}"));
    syncRows = n;                                    // remember how many rows this batch holds
    startJob(JOB_SYNC, "/log");
  } else if (wantStatus) {
    wantStatus = false;
    buildStatus();
    chkPending = false;                              // the check flag goes out once
    startJob(JOB_STATUS, "/status");
  }
}

void applyAct(const char* body) {            // MAINTENANCE: output commands from the website
  char name[12];
  uint8_t value;
  const char* p = body;
  while ((p = jsonNextAct(p, name, sizeof(name), &value)) != nullptr) {
    if (mode != MODE_MAINTENANCE) continue;
    if (!strcmp_P(name, PSTR("solenoid"))) { if (value) unlockDoor(0); else lockDoor(); }
    else if (!strcmp_P(name, PSTR("buzzer"))) buzzer.set(value);
    else if (!strcmp_P(name, PSTR("ledGreen"))) ledGreen.set(value);
    else if (!strcmp_P(name, PSTR("ledRed"))) ledRed.set(value);
  }
}

void setMode(Mode m) {
  if (m == mode) return;
  mode = m;
  flow = FLOW_IDLE;
  code[0] = 0;
  ledGreen.set(false); ledRed.set(false); buzzer.set(false);
  lockDoor();
  peer.send('M', m == MODE_AUTO ? "A" : m == MODE_MAINTENANCE ? "M" : "S");
  showIdle();
  wantStatus = true;
}

void beginSleep() {
  if (sleepPhase != SL_NONE || flow != FLOW_IDLE || !reed.closed()) return;   // not while the door is in use
  setMode(MODE_SLEEP);
  lcdShow(F("Going to sleep"), F("Bye!"));
  asleepFlag = true;                          // the next status tells the server "asleep"
  sleepPhase = SL_TELL_SERVER;
  sleepPhaseSince = millis();
  wantStatus = true;
}

void handleStatusReply(const char* body) {
  long t = jsonLong(body, "t", 0);
  if (t > 1577836800L) { epochBase = t; epochSyncMs = millis(); timeKnown = true; }
  long every = jsonLong(body, "every", 180);
  logEverySec = (every < 180) ? 180 : (every > 300) ? 300 : (uint16_t)every;

  char m[14];
  if (jsonText(body, "mode", m, sizeof(m)) && sleepPhase == SL_NONE) {
    if (!strcmp_P(m, PSTR("SLEEP"))) beginSleep();
    else if (!strcmp_P(m, PSTR("MAINTENANCE"))) setMode(MODE_MAINTENANCE);
    else if (!strcmp_P(m, PSTR("AUTO"))) setMode(MODE_AUTO);
  }
  if (jsonLong(body, "chk", 0) == 1) { chkPending = true; wantStatus = true; }   // fresh readings now
  bool l = jsonLong(body, "learn", 0) == 1;
  if (l != learning) { learning = l; if (mode == MODE_AUTO && flow == FLOW_IDLE) showIdle(); }
  if (jsonLong(body, "unlock", 0) == 1 && mode == MODE_AUTO && flow == FLOW_IDLE) startUnlock(FOR_OWNER, "Remote unlock");
  applyAct(body);
}

void finishJob() {
  bool ok = esp.state() == EspBridge::DONE;
  const char* body = esp.body();
  char msg[17];
  switch (curJob) {
    case JOB_STATUS:
      serverOk = ok;
      if (ok) handleStatusReply(body);
      if (sleepPhase == SL_TELL_SERVER) { sleepPhase = SL_WAIT_PEER; sleepPhaseSince = millis(); }
      break;
    case JOB_LOG:
      serverOk = ok;
      if (!ok) eeAppend(logRow);              // server down: keep the reading in EEPROM
      break;
    case JOB_SYNC:
      if (ok && jsonLong(body, "ok", 0) == 1) {
        eeClearSynced(syncRows);
        pendingRows = (pendingRows > syncRows) ? pendingRows - syncRows : 0;
        if (pendingRows) wantSync = true;     // more rows: next batch
      }
      serverOk = ok;
      break;
    case JOB_KEYPAD:
      code[0] = 0;
      if (!ok) { ledRed.set(true); lcdShow(F("No connection"), F("Try again later"), 1500); buzzer.beep(500); break; }
      jsonText(body, "msg", msg, sizeof(msg));
      if (jsonLong(body, "open", 0) == 1) { startUnlock(FOR_RIDER, msg); }
      else {
        ledRed.set(true);
        lcdShow(msg, F("Try again"), 1500);
        if (jsonLong(body, "alarm", 0) == 1) startAlarm(2500); else buzzer.beep(500);
      }
      break;
    case JOB_RFID:
      if (!ok) { ledRed.set(true); lcdShow(F("No connection"), F("Try again later"), 1500); buzzer.beep(500); break; }
      jsonText(body, "msg", msg, sizeof(msg));
      if (jsonLong(body, "open", 0) == 1) { startUnlock(FOR_OWNER, msg); }
      else if (jsonLong(body, "ok", 0) == 1) { learning = false; ledGreen.set(true); lcdShow(msg, "", 1500); buzzer.beep(120); }
      else {
        ledRed.set(true);
        lcdShow(msg, F("Access denied"), 1500);
        if (jsonLong(body, "alarm", 0) == 1) startAlarm(2500); else buzzer.beep(500);
      }
      break;
    case JOB_DEPOSIT:
    case JOB_RETRIEVED:
      if (ok) {
        jsonText(body, "msg", msg, sizeof(msg));
        lcdShow(msg, depositParcel ? F("Parcel inside") : F("Box is empty"), 2500);
        wantDeposit = wantRetrieved = false;
        buzzer.beep(120);
      } else if (++depositTries >= 5) {       // give up after 5 tries
        wantDeposit = wantRetrieved = false;
        lcdShow(F("Door locked"), F("Not sent: offline"), 2500);
      }
      break;
    case JOB_ALERT:
      if (!ok && ++alertTries < 3) wantAlert = true;
      break;
    default:
      break;
  }
  curJob = JOB_NONE;
}

// ======================================================================= link to Arduino A
void handlePeer() {
  if (!peer.available()) return;
  char t = peer.type();
  char arg[BoxLink::ARG];
  strncpy(arg, peer.arg(), sizeof(arg) - 1);
  arg[sizeof(arg) - 1] = 0;
  peer.consume();

  if (t == 'K' && mode != MODE_SLEEP) {
    char k = arg[0];
    buzzer.beep(30);
    if (mode == MODE_MAINTENANCE) {            // keypad test: show the key on the LCD
      char l[17] = "Key pressed: ";
      l[13] = k; l[14] = 0;
      lcdShow(F("Keypad works"), l, 1500);
    } else if (flow == FLOW_IDLE) {
      uint8_t n = strlen(code);
      if (k >= '0' && k <= '9') { if (n < 20) { code[n] = k; code[n + 1] = 0; } showIdle(); }
      else if (k == '*') { code[0] = 0; showIdle(); }
      else if (k == '#') {
        if (n < 4) { lcdShow(F("Code too short"), F("Try again"), 1200); code[0] = 0; buzzer.beep(300); }
        else { wantKeypad = true; lcdShow(F("Checking..."), code); }
      }
    }
  } else if (t == 'R' && mode != MODE_SLEEP) {
    if (mode == MODE_MAINTENANCE) {            // RFID test: show the card number
      lcdShow(F("RFID works"), arg + (strlen(arg) > 16 ? strlen(arg) - 16 : 0), 2000);
    } else if (flow == FLOW_IDLE) {
      strncpy(uidBuf, arg, sizeof(uidBuf) - 1);
      uidBuf[sizeof(uidBuf) - 1] = 0;
      wantRfid = true;
      lcdShow(F("Reading card..."), uidBuf);
    }
  }
}

// ======================================================================= the three modes
void runAuto() {
  unsigned long now = millis();
  switch (flow) {
    case FLOW_IDLE:
      if (!reed.closed()) {                    // door open while locked = forced
        if (!forcedReported) {
          forcedReported = true;
          alertReason = 'f'; wantAlert = true; alertTries = 0;
          lcdShow(F("ALERT: door"), F("forced open"));
          startAlarm(3000);
          wantStatus = true;
        }
      } else if (forcedReported) {
        forcedReported = false;
        showIdle();
      }
      break;
    case FLOW_UNLOCKED:
      if (!reed.closed()) {
        flow = FLOW_DOOR_OPEN; flowSince = now; lastReminder = now;
        lcdShow(purpose == FOR_RIDER ? F("Put parcel in") : F("Take parcel"), F("then close door"));
      } else if (now - flowSince > UNLOCK_MS) {
        lockDoor(); ledGreen.set(false); flow = FLOW_IDLE;
        lcdShow(F("Time is up"), F("Locked again"), 1200); buzzer.beep(300);
      }
      break;
    case FLOW_DOOR_OPEN:
      if (solenoidOn && now - flowSince > 2000) lockDoor();          // don't keep the coil hot
      if (reed.closed() && reed.stableFor() > 1000) {                // closed for a full second
        lockDoor();
        flow = FLOW_SETTLE;
        settleUntil = now + 1500;                                    // let the load cell settle
        lcdShow(F("Door closed"), F("Checking..."));
      } else if (!reed.closed() && now - flowSince > 60000UL && now - lastReminder > 10000UL) {
        lastReminder = now;                                          // "please close the door"
        buzzer.beep(80);
      }
      break;
    case FLOW_SETTLE:
      if ((long)(now - settleUntil) >= 0) {
        depositParcel = parcelInside();
        depositWeight = loadCell.grams();
        depositTries = 0;
        if (purpose == FOR_RIDER) wantDeposit = true; else wantRetrieved = true;
        ledGreen.set(true);
        flow = FLOW_IDLE;
        forcedReported = false;
      }
      break;
  }

  // Door finished? let the green LED go out a little later
  if (flow == FLOW_IDLE && ledGreen.get() && !wantDeposit && !wantRetrieved && curJob != JOB_DEPOSIT && curJob != JOB_RETRIEVED && msgUntil == 0)
    ledGreen.set(false);

  if (now - lastStatusMs >= STATUS_MS) { lastStatusMs = now; wantStatus = true; }

  // DATA LOGGING every logEverySec (3-5 minutes). Needs the time from the server once.
  if (timeKnown && now - lastLogMs >= (unsigned long)logEverySec * 1000UL) { lastLogMs = now; wantLog = true; }

  // AUTO SYNC: rows saved in EEPROM go to the server as soon as it answers again.
  if (pendingRows && serverOk && !wantSync && curJob == JOB_NONE && now - lastSyncTry > 3000UL) {
    lastSyncTry = now;
    wantSync = true;
  }
}

void runMaintenance() {
  // Automatic operation is paused: no door logic, no logging. We only keep reporting so the
  // website sees readings and can confirm each output command.
  unsigned long now = millis();
  if (now - lastStatusMs >= STATUS_MS) { lastStatusMs = now; wantStatus = true; }
}

void goToSleep();
void wakeUp();

void runSleep() {
  unsigned long now = millis();
  if (sleepPhase == SL_WAIT_PEER) {
    // wait until Arduino A confirmed "sleep" (or 2 s), then tell the ESP-01S and power down
    if ((peer.idle() && esp.state() == EspBridge::IDLE) || now - sleepPhaseSince > 2000) {
      esp.sendLine("Z");                       // "I'm asleep - you handle the website now"
      goToSleep();
      wakeUp();
    }
  } else if (sleepPhase == SL_NONE) {
    setMode(MODE_AUTO);                        // safety net: never stay in SLEEP without sleeping
  }
}

// ======================================================================= low power
// POWER-DOWN SLEEP with the brown-out detector switched off (CpE 414 rubric).
//   * only this Arduino sleeps; the ESP-01S stays awake and holds the Wi-Fi connection
//   * the ESP-01S pulls D2 (INT0) LOW to wake us; D2 is the ESP's TX line
void goToSleep() {
  lcdShow(F("Sleeping..."), F(""));
  lcd.noBacklight();
  ledGreen.set(false); ledRed.set(false); buzzer.set(false);
  loadCell.powerDown();                         // HX711 asleep through its SCK pin
  espSerial.end();                              // free D2 for the INT0 interrupt
  linkSerial.end();
  pinMode(PIN_ESP_RX, INPUT);                   // the ESP drives this line
  wokeByEsp = false;

  power_adc_disable();                          // switch off what we don't need while asleep
  power_spi_disable();
  power_twi_disable();
  power_timer1_disable();
  power_timer2_disable();

  set_sleep_mode(SLEEP_MODE_PWR_DOWN);          // deepest sleep: only an external interrupt wakes us
  noInterrupts();
  sleep_enable();
  EIFR = _BV(INTF0);                            // forget any old INT0 event
  attachInterrupt(digitalPinToInterrupt(PIN_ESP_RX), wakeISR, LOW);
  sleep_bod_disable();                          // BOD OFF, called right before sleep_cpu()
  interrupts();                                 // (the instruction after sei always runs: BOD stays off)
  sleep_cpu();                                  // ---- asleep here until the ESP-01S pulls INT0 low ----
  sleep_disable();

  detachInterrupt(digitalPinToInterrupt(PIN_ESP_RX));
  power_timer2_enable();
  power_timer1_enable();
  power_twi_enable();
  power_spi_enable();
}

void wakeUp() {
  Wire.begin();
  lcd.init();
  lcd.backlight();
  espSerial.begin(ESP_BAUD);
  linkSerial.begin(LINK_BAUD);
  linkSerial.listen();
  loadCell.powerUp();
  asleepFlag = false;
  sleepPhase = SL_NONE;
  timeKnown = false;                            // millis() stood still while asleep: get the time again
  mode = MODE_AUTO;                             // waking up returns to AUTO
  flow = FLOW_IDLE;
  peer.clearQueue();
  peer.send('M', "A");                          // wake Arduino A (repeats until it answers)
  lcdShow(F("Waking up..."), F("Back to Auto"), 1500);
  wantStatus = true;                            // tells the server "awake" -> sleep log closes
  lastStatusMs = lastLogMs = millis();
}

// ======================================================================= Arduino
void setup() {
  // LOW POWER: no pin is left floating
  for (uint8_t i = 0; i < sizeof(UNUSED_PINS); i++) pinMode(UNUSED_PINS[i], INPUT_PULLUP);
  power_adc_disable();                          // we never use the ADC

  ledGreen.begin(); ledRed.begin(); buzzer.begin();
  ir.begin(); reed.begin(); loadCell.begin();

  Wire.begin();
  lcd.init();
  lcd.backlight();
  lcdShow(F("BoxWatch"), F("Starting..."));

  espSerial.begin(ESP_BAUD);
  linkSerial.begin(LINK_BAUD);
  esp.onListen(onListen);
  linkSerial.listen();

  eeCountPending();

  lcdShow(F("Zeroing scale"), F("Keep box empty"));
  loadCell.tare();                              // the box must be EMPTY when it is switched on
  peer.send('M', "A");
  lastStatusMs = lastLogMs = millis();
  showIdle();
}

void loop() {
  // 1. sensors, outputs and communication run on every pass (nothing blocks)
  loadCell.update();
  ir.update();
  reed.update();
  buzzer.update();
  peer.service();
  esp.service();
  handlePeer();

  if (solenoidOn && solenoidOffAt && (long)(millis() - solenoidOffAt) >= 0) solenoidOn = false;   // A relocked itself

  if (esp.done()) { finishJob(); esp.release(); }
  if (esp.state() == EspBridge::IDLE) startNextJob();

  // 2. what the box does depends on the mode
  switch (mode) {
    case MODE_AUTO:        runAuto();        break;
    case MODE_MAINTENANCE: runMaintenance(); break;
    case MODE_SLEEP:       runSleep();       break;
  }

  // 3. alarm pattern (red LED + buzzer) without delay()
  if (alarmUntil) {
    unsigned long now = millis();
    if ((long)(now - alarmUntil) >= 0) { alarmUntil = 0; ledRed.set(false); buzzer.set(false); }
    else if (now - alarmToggle >= 200) { alarmToggle = now; bool on = !ledRed.get(); ledRed.set(on); buzzer.set(on); }
  }

  // 4. messages go back to the idle screen by themselves
  if (msgUntil && (long)(millis() - msgUntil) >= 0 && mode != MODE_SLEEP) {
    if (!alarmUntil && flow == FLOW_IDLE) { ledRed.set(false); showIdle(); }
    else msgUntil = 0;
  }
}
