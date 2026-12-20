// BoxComm.cpp - see BoxComm.h
#include "BoxComm.h"
#include <string.h>
#include <stdlib.h>

// =================================================================================== LineReader
bool LineReader::poll(Stream& s) {
  while (s.available()) {
    char c = s.read();
    if (c == '\n') {
      bool ok = !_overflow && _len > 0;
      _b[_len] = 0;
      uint8_t n = _len;
      _len = 0;
      _overflow = false;
      if (ok && n) return true;  // line stays valid in the buffer until the next poll()
      continue;                  // empty or too long: ignore
    }
    if (c == '\r') continue;
    if (_len < _size - 1) _b[_len++] = c;
    else _overflow = true;
  }
  return false;
}

// ===================================================================================== BoxLink
bool BoxLink::send(char type, const char* arg) {
  if (_count >= QUEUE) return false;
  Msg& m = _q[(_head + _count) % QUEUE];
  m.type = type;
  strncpy(m.arg, arg ? arg : "", ARG - 1);
  m.arg[ARG - 1] = 0;
  if (++_seq == 0) _seq = 1;  // 1..255, never 0
  m.seq = _seq;
  _count++;
  if (_count == 1) {  // it is the head: send right away
    _tries = 0;
    transmit();
  }
  return true;
}

void BoxLink::transmit() {
  Msg& m = _q[_head];
  _s.print(m.type);
  _s.print(',');
  _s.print(m.arg);
  _s.print(',');
  _s.print(m.seq);
  _s.print('\n');
  _sentAt = millis();
  _tries++;
}

void BoxLink::handleLine(const char* line) {
  if (line[0] == '+' && line[1] == ',') {  // ACK for the oldest message
    if (_count && (uint8_t)atoi(line + 2) == _q[_head].seq) {
      _head = (_head + 1) % QUEUE;
      _count--;
      _tries = 0;
      if (_count) transmit();
    }
    return;
  }
  // type,arg,seq
  const char* firstComma = strchr(line, ',');
  const char* lastComma = strrchr(line, ',');
  if (!firstComma || firstComma == lastComma || firstComma != line + 1) return;  // not ours
  uint8_t seq = (uint8_t)atoi(lastComma + 1);
  if (!seq) return;

  // Always acknowledge (the sender may not have heard our last ACK) ...
  _s.print(F("+,"));
  _s.print(seq);
  _s.print('\n');
  if (seq == _lastRx) return;  // ... but a repeat is not delivered twice
  _lastRx = seq;

  uint8_t n = (uint8_t)(lastComma - firstComma - 1);
  if (n >= ARG) n = ARG - 1;
  memcpy(_rarg, firstComma + 1, n);
  _rarg[n] = 0;
  _rtype = line[0];
  _has = true;
}

void BoxLink::service() {
  // Don't read a new message until the sketch has taken the last one (it stays safely in
  // the serial buffer meanwhile).
  if (!_has && _reader.poll(_s)) handleLine(_reader.line());
  if (_count && millis() - _sentAt >= RESEND_MS) {
    if (_tries >= MAX_TRIES) {  // the other board is gone: drop it, move on
      _head = (_head + 1) % QUEUE;
      _count--;
      _tries = 0;
      if (_count) transmit();
    } else {
      transmit();
    }
  }
}

// =================================================================================== EspBridge
bool EspBridge::request(const char* path) {
  if (_state == WAITING) return false;
  if (_listen) _listen(true);
  while (_s.available()) _s.read();  // drop old boot messages / leftovers
  _s.print(F("P "));
  _s.print(path);
  _s.print(' ');
  _s.print(_b);  // the JSON body the caller built in buffer()
  _s.print('\n');
  _len = 0;
  _b[0] = 0;
  _state = WAITING;
  _startedAt = millis();
  return true;
}

void EspBridge::sendLine(const char* line) {
  if (_listen) _listen(true);
  _s.print(line);
  _s.print('\n');
}

void EspBridge::service() {
  if (_state != WAITING) return;
  while (_s.available()) {
    char c = _s.read();
    if (c == '\n') {
      _b[_len] = 0;
      if (_b[0] == 'R' && _b[1] == ' ') {  // "R <status> <json>"
        _status = atoi(_b + 2);
        const char* sp = strchr(_b + 2, ' ');
        _bodyAt = sp ? (uint8_t)(sp + 1 - _b) : _len;
        _state = _status == 200 ? DONE : FAILED;
        if (_listen) _listen(false);
        return;
      }
      _len = 0;  // not an answer (ESP boot text): keep waiting
    } else if (c != '\r' && _len < _size - 1) {
      _b[_len++] = c;
    }
  }
  if (millis() - _startedAt > _timeout) {
    _status = 0;
    _bodyAt = 0;
    _b[0] = 0;
    _state = FAILED;
    if (_listen) _listen(false);
  }
}

// ================================================================================ JSON helpers
static const char* findKey(const char* body, const char* key) {
  char pat[18];
  size_t n = strlen(key);
  if (n > 14) return nullptr;
  pat[0] = '"';
  memcpy(pat + 1, key, n);
  pat[n + 1] = '"';
  pat[n + 2] = ':';
  pat[n + 3] = 0;
  const char* p = strstr(body, pat);
  return p ? p + n + 3 : nullptr;
}

long jsonLong(const char* body, const char* key, long fallback) {
  const char* p = findKey(body, key);
  if (!p) return fallback;
  while (*p == ' ') p++;
  if (*p != '-' && (*p < '0' || *p > '9')) return fallback;
  return atol(p);
}

bool jsonText(const char* body, const char* key, char* out, uint8_t outSize) {
  const char* p = findKey(body, key);
  if (!p || *p != '"' || !outSize) {
    if (outSize) out[0] = 0;
    return false;
  }
  p++;
  uint8_t i = 0;
  while (*p && *p != '"' && i < outSize - 1) out[i++] = *p++;
  out[i] = 0;
  return true;
}

const char* jsonNextAct(const char* from, char* name, uint8_t nameSize, uint8_t* value) {
  if (!from) return nullptr;
  const char* start = strstr(from, "\"act\":[");
  const char* p = start ? start + 7 : from;  // later calls continue after the previous item
  const char* n = strstr(p, "\"n\":\"");
  if (!n) return nullptr;
  n += 5;
  uint8_t i = 0;
  while (*n && *n != '"' && i < nameSize - 1) name[i++] = *n++;
  name[i] = 0;
  const char* v = strstr(n, "\"v\":");
  if (!v) return nullptr;
  v += 4;
  *value = (*v == '1') ? 1 : 0;
  return v + 1;
}
