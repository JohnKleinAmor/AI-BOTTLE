// =======================================================================================
// BoxWatch - ARDUINO PRO MINI "A"  (access side: keypad, RFID, lock)        CpE 414
// ---------------------------------------------------------------------------------------
// Board: Arduino Pro Mini 3.3 V / 8 MHz (ATmega328P).  Sheet: "ARDUINO PRO MINI A".
//
//   D2-D5  keypad rows R1-R4          D10 RFID SS    D11 MOSI   D12 MISO   D13 SCK
//   D6-D9  keypad columns C1-C4       A0  RFID RST   A1  relay (solenoid lock)
//   A2     <- Arduino B TX (LINK_RX)  A3  -> Arduino B RX (LINK_TX)
//   Unused (disabled, input with pull-up): D0, D1, A4, A5.   A6/A7 are analog-only pins.
//
// This board only reads the keypad and the RFID card and drives the lock. It sends what it
// sees to Arduino B ("K,<key>" and "R,<uid>") and does what B asks ("U,<ms>" unlock,
// "L" lock, "M,<A|M|S>" mode). Arduino B talks to the website.
//
//   AUTO         keys and cards go to B
//   MAINTENANCE  keys and cards still go to B (so the keypad and reader can be tested)
//   SLEEP        power-down with the brown-out detector off. Woken by a pin-change
//                interrupt on the link RX pin (A2) when B sends us a message.
// Libraries: BoxSensors, BoxComm, and MFRC522 (Library Manager: "MFRC522" by GithubCommunity).
// =======================================================================================

#define BOXSENSORS_USE_RFID        // switches on RfidSensor inside BoxSensors.h
#include <SPI.h>
#include <MFRC522.h>
#include <SoftwareSerial.h>
#include <avr/sleep.h>
#include <avr/power.h>
#include <BoxSensors.h>
#include <BoxComm.h>


// ------------------------------------------------------------------ pins (from the schematic)
const uint8_t KEY_ROWS[4] ={6, 7, 8, 9};      // KEY_R1_D2 .. KEY_R4_D5
const uint8_t KEY_COLS[4] =  {2, 3, 4, 5};      // KEY_C1_D6 .. KEY_C4_D9
const uint8_t PIN_RFID_SS = 10;                // RFID_SDA_D10
const uint8_t PIN_RFID_RST = A0;               // RFID_RST_A0
const uint8_t PIN_RELAY = A1;                  // RELAY_IN_A1
const uint8_t PIN_LINK_RX = A2;                // LINK_RX  <- Arduino B
const uint8_t PIN_LINK_TX = A3;                // LINK_TX  -> Arduino B
const uint8_t UNUSED_PINS[] = {0, 1, A4, A5};  // low power: never leave a pin floating

const bool RELAY_ACTIVE_LOW = false;           // true if the relay module switches on with LOW
const uint32_t LINK_BAUD = 9600;               // must match Arduino B

enum Mode : uint8_t { MODE_AUTO, MODE_MAINTENANCE, MODE_SLEEP };

SoftwareSerial linkSerial(PIN_LINK_RX, PIN_LINK_TX);
BoxLink peer(linkSerial);
KeypadSensor keypad(KEY_ROWS, KEY_COLS);       // "123A456B789C*0#D"
RfidSensor rfid(PIN_RFID_SS, PIN_RFID_RST);
Solenoid lockCoil(PIN_RELAY, RELAY_ACTIVE_LOW);

Mode mode = MODE_AUTO;
unsigned long keepAwakeUntil = 0;              // stay awake a moment after a wake-up to hear B

// ----------------------------------------------------------------------- low power
// POWER-DOWN SLEEP with the brown-out detector off. Wake-up: pin-change interrupt on A2.
void sleepNow() {
  lockCoil.lock();                              // the door is locked while we sleep
  rfid.powerDown();                             // RC522 into soft power-down
  keypad.idle();                                // keypad rows high-z: no current through keys
  linkSerial.end();
  pinMode(PIN_LINK_RX, INPUT);

  power_adc_disable();
  power_spi_disable();
  power_timer1_disable();
  power_timer2_disable();

  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  noInterrupts();
  sleep_enable();
  PCIFR |= _BV(PCIF1);                          // forget old pin-change events
  PCMSK1 |= _BV(PCINT10);                       // A2 = PCINT10 (the link RX pin)
  PCICR |= _BV(PCIE1);
  sleep_bod_disable();                          // BOD OFF, called right before sleep_cpu()
  interrupts();                                 // (the instruction after sei always runs: BOD stays off)
  sleep_cpu();                                  // ---- asleep here until B sends us something ----
  sleep_disable();

  PCMSK1 &= ~_BV(PCINT10);
  power_timer2_enable();
  power_timer1_enable();
  power_spi_enable();

  linkSerial.begin(LINK_BAUD);
  linkSerial.listen();
  rfid.powerUp();
  keypad.begin();
  keepAwakeUntil = millis() + 1500;             // B repeats its message every 700 ms: listen for it
}

// ----------------------------------------------------------------------- messages from B
void handleLink() {
  if (!peer.available()) return;
  char t = peer.type();
  const char* a = peer.arg();
  if (t == 'U') {
    lockCoil.unlockFor(strtoul(a, nullptr, 10));          // 0 = hold (max 60 s)
  } else if (t == 'L') {
    lockCoil.lock();
  } else if (t == 'M') {
    Mode next = (a[0] == 'S') ? MODE_SLEEP : (a[0] == 'M') ? MODE_MAINTENANCE : MODE_AUTO;
    if (next != MODE_AUTO) lockCoil.lock();               // never leave the door open when leaving AUTO
    mode = next;
  }
  peer.consume();
}

// ----------------------------------------------------------------------- Arduino
void setup() {
  for (uint8_t i = 0; i < sizeof(UNUSED_PINS); i++) pinMode(UNUSED_PINS[i], INPUT_PULLUP);
  power_adc_disable();

  lockCoil.begin();                             // starts LOCKED
  keypad.begin();
  rfid.begin();
  linkSerial.begin(LINK_BAUD);
  linkSerial.listen();
}

void loop() {
  // sensors and communication run on every pass; nothing blocks
  keypad.update();
  rfid.update();
  lockCoil.update();                            // relocks by itself when the unlock time is over
  peer.service();
  handleLink();

  switch (mode) {
    case MODE_AUTO:
    case MODE_MAINTENANCE: {                    // both forward what they see (B decides what to do)
      char k = keypad.key();
      if (k) {
        char arg[2] = {k, 0};
        peer.send('K', arg);
      }
      if (rfid.hasCard()) {
        peer.send('R', rfid.uid());
        rfid.clear();
      }
      break;
    }
    case MODE_SLEEP:
      keypad.key();                             // ignore keys while asleep
      rfid.clear();
      if (peer.idle() && (long)(millis() - keepAwakeUntil) >= 0) sleepNow();
      break;
  }
}
