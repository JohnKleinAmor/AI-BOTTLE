// BoxWatch - Smart Parcel-Receiving Box controller (Arduino Uno / ATmega328P)
// ------------------------------------------------------------------------------------
// Rider:  types the order number (the digits of the parcel's tracking number) on the
//         keypad and presses #. The server checks it, the solenoid unlocks, the rider puts
//         the parcel in and closes the door. The IR sensor and load cell confirm the parcel.
// Owner:  taps the registered RFID card, or presses "Unlock box" on the website if the
//         card is lost. After the door closes the box reports whether it's empty.
// Alerts: 3 wrong order numbers, an unknown RFID card, or the door opening while locked.
//
// Talks to the server through the ESP-01S (see boxwatch_esp01s.ino) on pins A1/A2.
// Wiring, libraries and calibration: hardware/README.md.
//
// Libraries (Arduino IDE > Library Manager):
//   "LiquidCrystal I2C" by Frank de Brabander, "I2CKeyPad" by Rob Tillaart,
//   "MFRC522" by GithubCommunity, "HX711" by Bogdan Necula.

#include <Wire.h>
#include <SPI.h>
#include <SoftwareSerial.h>
#include <LiquidCrystal_I2C.h>
#include <I2CKeyPad.h>
#include <MFRC522.h>
#include <HX711.h>

// ======== SETTINGS (check these against your parts) ========
const float SCALE_FACTOR = 420.0;      // load cell calibration, see README "Calibrate the load cell"
const long PARCEL_MIN_GRAMS = 30;      // heavier than this = a parcel is inside
const bool IR_ACTIVE_LOW = true;       // most IR modules output LOW when they see something
const bool RELAY_ACTIVE_LOW = true;    // most relay modules switch on with LOW
const bool REED_CLOSED_LOW = true;     // reed switch to GND with INPUT_PULLUP: LOW = door closed
const uint8_t LCD_ADDRESS = 0x27;      // try 0x3F if the LCD stays blank
const uint8_t KEYPAD_ADDRESS = 0x20;   // PCF8574 module under the keypad (A0-A2 to GND)
const unsigned long UNLOCK_MS = 8000;  // how long the solenoid stays open for the door to be pulled
const unsigned long STATUS_EVERY_MS = 5000;
const unsigned long REPLY_TIMEOUT_MS = 9000;
const long ESP_BAUD = 9600;            // must match SERIAL_BAUD in the ESP-01S code
// ===========================================================

// ---- Pins ----
const uint8_t PIN_HX711_DT = 2;
const uint8_t PIN_HX711_SCK = 3;
const uint8_t PIN_IR = 4;
const uint8_t PIN_REED = 5;
const uint8_t PIN_RELAY = 6;
const uint8_t PIN_BUZZER = 7;
const uint8_t PIN_LED_GREEN = 8;
const uint8_t PIN_RFID_RST = 9;
const uint8_t PIN_RFID_SS = 10;     // SPI: MOSI 11, MISO 12, SCK 13
const uint8_t PIN_LED_RED = A0;
const uint8_t PIN_ESP_RX = A1;      // <- ESP-01S TX
const uint8_t PIN_ESP_TX = A2;      // -> ESP-01S RX (through a voltage divider!)
// LCD and keypad share I2C: SDA = A4, SCL = A5.

LiquidCrystal_I2C lcd(LCD_ADDRESS, 16, 2);
I2CKeyPad keypad(KEYPAD_ADDRESS);
MFRC522 rfid(PIN_RFID_SS, PIN_RFID_RST);
HX711 scale;
SoftwareSerial esp(PIN_ESP_RX, PIN_ESP_TX);

// Key layout as the PCF8574 sees it (rows on P0-P3, columns on P4-P7).
// 'N' = no key, 'F' = read error. If keys come out wrong, change this string.
char KEYMAP[19] = "123A456B789C*0#DNF";

enum Mode { IDLE, UNLOCKED, DOOR_OPEN };
enum Purpose { FOR_RIDER, FOR_OWNER };

Mode mode = IDLE;
Purpose purpose = FOR_RIDER;
unsigned long modeSince = 0;
unsigned long lastStatus = 0;
unsigned long doorClosedSince = 0;
bool relayOn = false;
bool forcedReported = false;
bool online = false;
bool learningCard = false;
char lastKey = 'N';
String code;
long lastWeight = 0;

// ------------------------------------------------------------------------------------
// Small helpers

void relay(bool on) {
  relayOn = on;
  digitalWrite(PIN_RELAY, (on != RELAY_ACTIVE_LOW) ? HIGH : LOW);
}

bool doorClosed() {
  bool low = digitalRead(PIN_REED) == LOW;
  return REED_CLOSED_LOW ? low : !low;
}

bool irSeesParcel() {
  bool low = digitalRead(PIN_IR) == LOW;
  return IR_ACTIVE_LOW ? low : !low;
}

long readGrams() {
  if (scale.wait_ready_timeout(300)) {
    lastWeight = (long)scale.get_units(3);
  }
  return lastWeight;
}

bool parcelInside() {
  return irSeesParcel() || readGrams() > PARCEL_MIN_GRAMS;
}

void beep(unsigned int ms) {
  digitalWrite(PIN_BUZZER, HIGH);
  delay(ms);
  digitalWrite(PIN_BUZZER, LOW);
}

void alarmSound() {
  for (int i = 0; i < 6; i++) {
    digitalWrite(PIN_LED_RED, HIGH);
    beep(250);
    digitalWrite(PIN_LED_RED, LOW);
    delay(150);
  }
}

void leds(bool green, bool red) {
  digitalWrite(PIN_LED_GREEN, green ? HIGH : LOW);
  digitalWrite(PIN_LED_RED, red ? HIGH : LOW);
}

void show(const String& top, const String& bottom) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(top.substring(0, 16));
  lcd.setCursor(0, 1);
  lcd.print(bottom.substring(0, 16));
}

void showIdle() {
  leds(false, false);
  if (learningCard) {
    show(F("Tap your card"), F("to register it"));
  } else if (code.length()) {
    show(F("Order no. then #"), code.length() > 16 ? code.substring(code.length() - 16) : code);
  } else {
    show(online ? F("BoxWatch ready") : F("BoxWatch offline"), F("Enter order no."));
  }
}

// Pulls "key":123 or "key":"text" out of the server's short JSON answer.
long jsonInt(const String& json, const char* key) {
  String k = String('"') + key + "\":";
  int i = json.indexOf(k);
  if (i < 0) return 0;
  return json.substring(i + k.length()).toInt();
}

String jsonText(const String& json, const char* key) {
  String k = String('"') + key + "\":\"";
  int i = json.indexOf(k);
  if (i < 0) return "";
  int start = i + k.length();
  int end = json.indexOf('"', start);
  return end < 0 ? "" : json.substring(start, end);
}

// Sends one request through the ESP-01S and waits for "R <code> <json>".
// Returns the HTTP status (0 = no Wi-Fi / no answer) and fills `answer`.
int post(const char* path, const String& body, String& answer) {
  while (esp.available()) esp.read();  // drop anything left over
  esp.print(F("P "));
  esp.print(path);
  esp.print(' ');
  esp.print(body);
  esp.print('\n');

  String l;
  unsigned long start = millis();
  while (millis() - start < REPLY_TIMEOUT_MS) {
    while (esp.available()) {
      char c = esp.read();
      if (c == '\n') {
        if (l.startsWith("R ")) {
          int space = l.indexOf(' ', 2);
          int status = l.substring(2, space).toInt();
          answer = space > 0 ? l.substring(space + 1) : "";
          online = status == 200;
          return status;
        }
        l = "";  // not ours (ESP boot messages), keep waiting
      } else if (c != '\r' && l.length() < 150) {
        l += c;
      }
    }
  }
  online = false;
  answer = "";
  return 0;
}

// ------------------------------------------------------------------------------------
// Box actions

void unlockDoor(Purpose why, const String& message) {
  purpose = why;
  relay(true);
  leds(true, false);
  beep(120);
  show(message, F("Pull door now"));
  mode = UNLOCKED;
  modeSince = millis();
}

void sendStatus() {
  long grams = readGrams();
  bool locked = mode == IDLE && !relayOn;  // open on purpose (rider/owner) is not "locked"
  String body = String(F("{\"doorClosed\":")) + (doorClosed() ? 1 : 0) +
                F(",\"locked\":") + (locked ? 1 : 0) +
                F(",\"parcel\":") + (irSeesParcel() || grams > PARCEL_MIN_GRAMS ? 1 : 0) +
                F(",\"weightG\":") + grams + '}';
  String answer;
  bool wasOnline = online;
  if (post("/status", body, answer) != 200) {
    if (wasOnline && mode == IDLE) showIdle();
    return;
  }
  bool learn = jsonInt(answer, "learn") == 1;
  bool changed = learn != learningCard || !wasOnline;
  learningCard = learn;
  if (jsonInt(answer, "unlock") == 1 && mode == IDLE) {
    unlockDoor(FOR_OWNER, F("Remote unlock"));
  } else if (changed && mode == IDLE) {
    showIdle();
  }
}

void submitCode() {
  if (code.length() < 4) {
    show(F("Code too short"), F("Try again"));
    beep(300);
    delay(1200);
    showIdle();
    return;
  }
  show(F("Checking..."), code);
  String answer;
  int status = post("/keypad", String(F("{\"code\":\"")) + code + F("\"}"), answer);
  code = "";
  if (status != 200) {
    leds(false, true);
    show(F("No connection"), F("Try again later"));
    beep(600);
    delay(1500);
  } else if (jsonInt(answer, "open") == 1) {
    unlockDoor(FOR_RIDER, jsonText(answer, "msg"));
    return;
  } else {
    leds(false, true);
    show(jsonText(answer, "msg"), F("Try again"));
    if (jsonInt(answer, "alarm") == 1) alarmSound(); else beep(600);
    delay(1500);
  }
  showIdle();
}

void checkCard() {
  if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) return;
  String uid;
  for (byte i = 0; i < rfid.uid.size; i++) {
    if (rfid.uid.uidByte[i] < 0x10) uid += '0';
    uid += String(rfid.uid.uidByte[i], HEX);
  }
  uid.toUpperCase();
  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();

  show(F("Reading card..."), uid);
  String answer;
  int status = post("/rfid", String(F("{\"uid\":\"")) + uid + F("\"}"), answer);
  if (status != 200) {
    leds(false, true);
    show(F("No connection"), F("Try again later"));
    beep(600);
  } else if (jsonInt(answer, "open") == 1) {
    unlockDoor(FOR_OWNER, jsonText(answer, "msg"));
    return;
  } else if (jsonInt(answer, "ok") == 1) {
    learningCard = false;
    leds(true, false);
    show(jsonText(answer, "msg"), F(""));
    beep(120);
  } else {
    leds(false, true);
    show(jsonText(answer, "msg"), F("Access denied"));
    if (jsonInt(answer, "alarm") == 1) alarmSound(); else beep(600);
  }
  delay(1500);
  showIdle();
}

void checkKeypad() {
  char key = keypad.getChar();
  if (key == lastKey) return;  // only react when a key goes down
  lastKey = key;
  if (key == 'N' || key == 'F') return;

  beep(30);
  if (key >= '0' && key <= '9') {
    if (code.length() < 20) code += key;
  } else if (key == '*') {
    code = "";  // * clears
  } else if (key == '#') {
    submitCode();
    return;
  }
  showIdle();
}

// After the door closes again: tell the server what's inside now.
void doorWasClosed() {
  relay(false);
  show(F("Door closed"), F("Checking..."));
  delay(1500);  // let the load cell settle
  bool inside = parcelInside();
  String body = String(F("{\"parcel\":")) + (inside ? 1 : 0) + F(",\"weightG\":") + lastWeight + '}';
  String answer;
  int status = post(purpose == FOR_RIDER ? "/deposit" : "/retrieved", body, answer);
  if (status == 200) {
    show(jsonText(answer, "msg"), inside ? F("Parcel inside") : F("Box is empty"));
  } else {
    show(F("Door locked"), F("Not sent: offline"));
  }
  leds(true, false);
  beep(120);
  delay(2000);
  mode = IDLE;
  forcedReported = false;
  showIdle();
}

// ------------------------------------------------------------------------------------

void setup() {
  pinMode(PIN_RELAY, OUTPUT);
  relay(false);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_IR, INPUT);
  pinMode(PIN_REED, INPUT_PULLUP);

  Serial.begin(9600);  // USB, for checking the load cell while calibrating
  esp.begin(ESP_BAUD);
  Wire.begin();
  lcd.init();
  lcd.backlight();
  show(F("BoxWatch"), F("Starting..."));

  keypad.begin();
  keypad.loadKeyMap(KEYMAP);
  SPI.begin();
  rfid.PCD_Init();

  scale.begin(PIN_HX711_DT, PIN_HX711_SCK);
  scale.set_scale(SCALE_FACTOR);
  delay(500);
  scale.tare();  // the box must be EMPTY when it's switched on

  code.reserve(21);
  delay(2500);  // give the ESP-01S time to join Wi-Fi
  sendStatus();
  lastStatus = millis();
  showIdle();
}

void loop() {
  unsigned long now = millis();

  if (mode == IDLE) {
    checkKeypad();
    checkCard();

    // Door open while locked = someone forced it.
    if (!doorClosed()) {
      if (!forcedReported) {
        forcedReported = true;
        show(F("ALERT: door"), F("forced open"));
        String answer;
        post("/alert", F("{\"reason\":\"forced\"}"), answer);
        alarmSound();
        lastStatus = 0;  // report the open door right away
      }
    } else if (forcedReported) {
      forcedReported = false;
      showIdle();
    }
  } else if (mode == UNLOCKED) {
    if (!doorClosed()) {
      mode = DOOR_OPEN;
      modeSince = now;
      doorClosedSince = 0;
      show(purpose == FOR_RIDER ? F("Put parcel in") : F("Take parcel"), F("then close door"));
    } else if (now - modeSince > UNLOCK_MS) {
      relay(false);
      mode = IDLE;
      show(F("Time is up"), F("Locked again"));
      beep(300);
      delay(1200);
      showIdle();
    }
  } else if (mode == DOOR_OPEN) {
    if (relayOn && now - modeSince > 2000) relay(false);  // don't keep the solenoid hot
    if (doorClosed()) {
      if (!doorClosedSince) doorClosedSince = now;
      if (now - doorClosedSince > 1000) doorWasClosed();  // closed for a full second
    } else {
      doorClosedSince = 0;
      static unsigned long lastReminder = 0;
      if (now - modeSince > 60000 && now - lastReminder > 10000) {  // "please close the door"
        lastReminder = now;
        beep(80);
      }
    }
  }

  if (now - lastStatus > STATUS_EVERY_MS && mode != UNLOCKED) {
    lastStatus = now;
    sendStatus();
  }

  // While calibrating: open Serial Monitor (9600) to see the weight.
  static unsigned long lastPrint = 0;
  if (now - lastPrint > 2000) {
    lastPrint = now;
    Serial.print(F("Weight g: "));
    Serial.println(lastWeight);
  }
}
