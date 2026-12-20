// BoxSensors.h
// ---------------------------------------------------------------------------------------
// ONE library for every sensor and output device in the BoxWatch box (CpE 414 rubric:
// "Sensors Library - all sensors implemented in a single, separate library following OOP").
//
//   Sensor (abstract: begin() + update())
//     |- LoadCellSensor  HX711 weight, tare, power-down through its SCK pin
//     |- IrSensor        parcel presence
//     |- ReedSensor      door open / closed, debounced
//     |- KeypadSensor    4x4 matrix keypad wired straight to 8 pins (no I2C expander)
//     '- RfidSensor      MFRC522 card reader (only compiled when the sketch defines
//                        BOXSENSORS_USE_RFID and includes <MFRC522.h> first)
//   Actuator (output device)
//     |- Led
//     |- Buzzer          non-blocking beep(ms)
//     '- Solenoid        relay + solenoid lock, relocks by itself
//
// Everything is NON-BLOCKING: call update() every pass of loop(). Nothing in here uses
// delay(); timing uses millis().
// ---------------------------------------------------------------------------------------
#ifndef BOXSENSORS_H
#define BOXSENSORS_H

#include <Arduino.h>

// ======================================================================== sensors
class Sensor {
 public:
  virtual void begin() = 0;
  virtual void update() = 0;  // call every loop()
};

// ---- HX711 load cell amplifier (bit-banged, no extra library needed) ----------------
class LoadCellSensor : public Sensor {
 public:
  LoadCellSensor(uint8_t dtPin, uint8_t sckPin, float scaleFactor);
  void begin() override;
  void update() override;
  // Zero the scale. The box must be EMPTY. Waits with millis(), never delay().
  bool tare(uint8_t samples = 8, uint16_t timeoutMs = 3000);
  long grams() const { return _grams; }       // smoothed weight in grams
  bool valid() const { return _valid; }       // false until a reading was taken after power-up
  void setScale(float scaleFactor) { _scale = scaleFactor; }
  // Sensor power control with a digital pin: SCK high for > 60 us puts the HX711 to sleep.
  void powerDown();
  void powerUp();
  bool isPoweredDown() const { return _down; }

 private:
  long readRaw();
  uint8_t _dt, _sck;
  float _scale;
  long _offset;
  long _grams;
  bool _valid, _down;
};

// ---- IR proximity sensor: is a parcel in the box? -----------------------------------
class IrSensor : public Sensor {
 public:
  IrSensor(uint8_t pin, bool activeLow = true) : _pin(pin), _activeLow(activeLow), _present(false) {}
  void begin() override { pinMode(_pin, INPUT); }
  void update() override;
  bool present() const { return _present; }

 private:
  uint8_t _pin;
  bool _activeLow, _present;
  uint8_t _votes = 0;
};

// ---- Reed switch on the door (magnet on the door) -----------------------------------
class ReedSensor : public Sensor {
 public:
  ReedSensor(uint8_t pin, bool closedIsLow = true) : _pin(pin), _closedIsLow(closedIsLow), _closed(true), _raw(true), _changed(false), _since(0) {}
  void begin() override;
  void update() override;
  bool closed() const { return _closed; }
  bool changed();  // true once after every open <-> closed change
  unsigned long stableFor() const { return millis() - _since; }

 private:
  uint8_t _pin;
  bool _closedIsLow, _closed, _raw, _changed;
  unsigned long _since;
};

// ---- 4x4 keypad wired directly: 4 row pins (outputs) + 4 column pins (inputs) -------
class KeypadSensor : public Sensor {
 public:
  KeypadSensor(const uint8_t rows[4], const uint8_t cols[4], const char* keymap = "123A456B789C*0#D");
  void begin() override;
  void update() override;
  char key();  // the key that was just pressed (0 = none); returns each press once
  void idle(); // rows high-z: no current flows while sleeping

 private:
  char scan();
  uint8_t _rows[4], _cols[4];
  const char* _map;
  char _candidate, _stable, _pending;
  unsigned long _candidateSince;
};

// ---- RFID RC522 (SPI) ---------------------------------------------------------------
#ifdef BOXSENSORS_USE_RFID
#include <SPI.h>
#include <MFRC522.h>
class RfidSensor : public Sensor {
 public:
  RfidSensor(uint8_t ssPin, uint8_t rstPin) : _mfrc(ssPin, rstPin), _has(false), _last(0) { _uid[0] = 0; }
  void begin() override { SPI.begin(); _mfrc.PCD_Init(); }
  void update() override {
    if (millis() - _last < 150) return;  // look for a card ~6 times a second
    _last = millis();
    if (_has) return;                    // previous card not collected yet
    if (!_mfrc.PICC_IsNewCardPresent() || !_mfrc.PICC_ReadCardSerial()) return;
    static const char hex[] = "0123456789ABCDEF";
    uint8_t n = _mfrc.uid.size > 10 ? 10 : _mfrc.uid.size;
    for (uint8_t i = 0; i < n; i++) {
      _uid[i * 2] = hex[_mfrc.uid.uidByte[i] >> 4];
      _uid[i * 2 + 1] = hex[_mfrc.uid.uidByte[i] & 0x0F];
    }
    _uid[n * 2] = 0;
    _mfrc.PICC_HaltA();
    _mfrc.PCD_StopCrypto1();
    _has = true;
  }
  bool hasCard() const { return _has; }
  const char* uid() const { return _uid; }
  void clear() { _has = false; }
  void powerDown() { _mfrc.PCD_SoftPowerDown(); }  // RC522 sensor power control
  void powerUp() { _mfrc.PCD_SoftPowerUp(); }

 private:
  MFRC522 _mfrc;
  bool _has;
  unsigned long _last;
  char _uid[21];
};
#endif  // BOXSENSORS_USE_RFID

// ===================================================================== output devices
class Actuator {
 public:
  Actuator(uint8_t pin, bool activeLow = false) : _pin(pin), _activeLow(activeLow), _on(false) {}
  virtual void begin() {
    pinMode(_pin, OUTPUT);
    write(false);
  }
  virtual void set(bool on) { write(on); }
  virtual void update() {}
  bool get() const { return _on; }

 protected:
  void write(bool on) {
    _on = on;
    digitalWrite(_pin, (on != _activeLow) ? HIGH : LOW);
  }
  uint8_t _pin;
  bool _activeLow, _on;
};

class Led : public Actuator {
 public:
  Led(uint8_t pin, bool activeLow = false) : Actuator(pin, activeLow) {}
};

class Buzzer : public Actuator {
 public:
  Buzzer(uint8_t pin, bool activeLow = false) : Actuator(pin, activeLow), _until(0) {}
  void beep(uint16_t ms) {  // non-blocking: update() switches it off again
    write(true);
    _until = millis() + ms;
    _timed = true;
  }
  void set(bool on) override {
    _timed = false;
    write(on);
  }
  void update() override {
    if (_timed && (long)(millis() - _until) >= 0) {
      write(false);
      _timed = false;
    }
  }

 private:
  unsigned long _until;
  bool _timed = false;
};

// Relay module + solenoid lock. "on" = relay energised = door UNLOCKED.
class Solenoid : public Actuator {
 public:
  Solenoid(uint8_t pin, bool activeLow = false, uint32_t holdMaxMs = 60000UL) : Actuator(pin, activeLow), _until(0), _holdMax(holdMaxMs), _timed(false) {}
  void unlockFor(uint32_t ms) {  // 0 = hold unlocked (up to holdMax, so the coil never overheats)
    write(true);
    _timed = true;
    _until = millis() + (ms ? ms : _holdMax);
  }
  void lock() {
    write(false);
    _timed = false;
  }
  void set(bool on) override {
    if (on) unlockFor(0); else lock();
  }
  bool unlocked() const { return _on; }
  void update() override {
    if (_on && _timed && (long)(millis() - _until) >= 0) lock();
  }

 private:
  unsigned long _until;
  uint32_t _holdMax;
  bool _timed;
};

#endif  // BOXSENSORS_H
