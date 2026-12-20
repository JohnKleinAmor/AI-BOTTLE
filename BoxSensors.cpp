// BoxSensors.cpp - see BoxSensors.h
#include "BoxSensors.h"

// ============================================================================ LoadCellSensor
LoadCellSensor::LoadCellSensor(uint8_t dtPin, uint8_t sckPin, float scaleFactor)
    : _dt(dtPin), _sck(sckPin), _scale(scaleFactor), _offset(0), _grams(0), _valid(false), _down(false) {}

void LoadCellSensor::begin() {
  pinMode(_dt, INPUT);
  pinMode(_sck, OUTPUT);
  digitalWrite(_sck, LOW);
}

// 24 data bits + 1 extra pulse (channel A, gain 128). Interrupts are off for the ~50 us the
// bits take, otherwise a long interrupt in the middle of SCK high would put the chip to sleep.
long LoadCellSensor::readRaw() {
  long value = 0;
  noInterrupts();
  for (uint8_t i = 0; i < 24; i++) {
    digitalWrite(_sck, HIGH);
    value = (value << 1) | (digitalRead(_dt) ? 1 : 0);
    digitalWrite(_sck, LOW);
  }
  digitalWrite(_sck, HIGH);  // 25th pulse selects the next conversion's gain
  digitalWrite(_sck, LOW);
  interrupts();
  if (value & 0x800000L) value |= 0xFF000000L;  // sign-extend 24 -> 32 bit
  return value;
}

void LoadCellSensor::update() {
  if (_down || digitalRead(_dt) != LOW) return;  // not ready yet (HX711 makes 10 readings/s)
  long raw = readRaw();
  long g = (long)((raw - _offset) / _scale);
  _grams = _valid ? (_grams * 3 + g) / 4 : g;  // light smoothing
  _valid = true;
}

bool LoadCellSensor::tare(uint8_t samples, uint16_t timeoutMs) {
  unsigned long start = millis();
  long sum = 0;
  uint8_t got = 0;
  while (got < samples && millis() - start < timeoutMs) {
    if (digitalRead(_dt) == LOW) {
      sum += readRaw();
      got++;
    }
  }
  if (!got) return false;
  _offset = sum / got;
  _grams = 0;
  _valid = true;
  return true;
}

void LoadCellSensor::powerDown() {
  digitalWrite(_sck, HIGH);  // held high > 60 us: the HX711 powers down
  _down = true;
  _valid = false;
}

void LoadCellSensor::powerUp() {
  digitalWrite(_sck, LOW);  // back low: the HX711 wakes up (first reading after ~400 ms)
  _down = false;
}

// ================================================================================= IrSensor
void IrSensor::update() {
  bool seen = (digitalRead(_pin) == LOW) == _activeLow;
  // The state only changes after 3 passes in a row agree (ignores flicker).
  if (seen == _present) {
    _votes = 0;
  } else if (++_votes >= 3) {
    _present = seen;
    _votes = 0;
  }
}

// ================================================================================ ReedSensor
void ReedSensor::begin() {
  pinMode(_pin, _closedIsLow ? INPUT_PULLUP : INPUT);
  _raw = _closed = ((digitalRead(_pin) == LOW) == _closedIsLow);
  _since = millis();
}

void ReedSensor::update() {
  bool nowClosed = (digitalRead(_pin) == LOW) == _closedIsLow;
  if (nowClosed != _raw) {  // changed: start the debounce timer
    _raw = nowClosed;
    _since = millis();
  } else if (_raw != _closed && millis() - _since >= 40) {  // stable for 40 ms
    _closed = _raw;
    _changed = true;
  }
}

bool ReedSensor::changed() {
  bool c = _changed;
  _changed = false;
  return c;
}

// ============================================================================== KeypadSensor
KeypadSensor::KeypadSensor(const uint8_t rows[4], const uint8_t cols[4], const char* keymap)
    : _map(keymap), _candidate(0), _stable(0), _pending(0), _candidateSince(0) {
  for (uint8_t i = 0; i < 4; i++) {
    _rows[i] = rows[i];
    _cols[i] = cols[i];
  }
}

void KeypadSensor::begin() {
  for (uint8_t i = 0; i < 4; i++) pinMode(_cols[i], INPUT_PULLUP);
  idle();
}

void KeypadSensor::idle() {
  for (uint8_t i = 0; i < 4; i++) pinMode(_rows[i], INPUT);  // high-z
}

// Drives one row low at a time and reads the columns (they have pull-ups).
char KeypadSensor::scan() {
  char found = 0;
  for (uint8_t r = 0; r < 4 && !found; r++) {
    pinMode(_rows[r], OUTPUT);
    digitalWrite(_rows[r], LOW);
    delayMicroseconds(10);  // let the line settle (microseconds, not a delay() of any size)
    for (uint8_t c = 0; c < 4; c++) {
      if (digitalRead(_cols[c]) == LOW) {
        found = _map[r * 4 + c];
        break;
      }
    }
    pinMode(_rows[r], INPUT);
  }
  return found;
}

void KeypadSensor::update() {
  char k = scan();
  if (k != _candidate) {  // saw something different: restart the 30 ms debounce
    _candidate = k;
    _candidateSince = millis();
  } else if (k != _stable && millis() - _candidateSince >= 30) {
    _stable = k;
    if (k) _pending = k;  // a new key went down
  }
}

char KeypadSensor::key() {
  char k = _pending;
  _pending = 0;
  return k;
}
