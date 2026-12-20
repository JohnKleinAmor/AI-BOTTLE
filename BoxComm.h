// BoxComm.h
// ---------------------------------------------------------------------------------------
// The communication protocol library (CpE 414 rubric: "Communication Protocol Library -
// implemented as a separate library following OOP lessons").
//
//   LineReader  collects characters from a Stream until '\n'          (non-blocking)
//   BoxLink     Arduino A <-> Arduino B: short messages with ACK, retry, duplicate removal
//   EspBridge   Arduino B  -> ESP-01S -> server: "P /path {json}"  ->  "R 200 {json}"
//   json*()     tiny helpers that read numbers / text / the "act" list out of a JSON reply
//
// Every class works on a Stream&, so it works with SoftwareSerial or hardware Serial and
// can be tested on a PC. Nothing here calls delay().
//
// ---- BoxLink wire format (one line per message, 9600 baud) --------------------------
//      <type>,<arg>,<seq>\n      a message          e.g.  K,5,17    R,04A1B2C3,18
//      +,<seq>\n                 acknowledgement
//   The sender repeats a message every 700 ms until it is acknowledged (receivers may be
//   busy or asleep); the receiver drops a repeat of the sequence number it just handled.
//
//   Message types used by BoxWatch:
//      A -> B   K,<key>    keypad key pressed         R,<uid>   RFID card tapped
//      B -> A   U,<ms>     unlock the solenoid (0 = hold)   L   lock again
//               M,<mode>   A = auto, M = maintenance, S = sleep
// ---------------------------------------------------------------------------------------
#ifndef BOXCOMM_H
#define BOXCOMM_H

#include <Arduino.h>

// ============================================================================ LineReader
class LineReader {
 public:
  LineReader(char* buffer, uint8_t size) : _b(buffer), _size(size), _len(0), _overflow(false) {}
  // Reads what is waiting on the stream. Returns true when a complete line is ready.
  bool poll(Stream& s);
  const char* line() const { return _b; }
  uint8_t length() const { return _len; }
  void clear() { _len = 0; _b[0] = 0; _overflow = false; }

 private:
  char* _b;
  uint8_t _size, _len;
  bool _overflow;
};

// ================================================================================ BoxLink
class BoxLink {
 public:
  static const uint8_t QUEUE = 6;      // messages that can wait for an ACK
  static const uint8_t ARG = 22;       // longest argument (an RFID uid is up to 20)
  static const uint16_t RESEND_MS = 700;
  static const uint8_t MAX_TRIES = 20; // about 14 s, longer than the ESP-01S ever keeps B busy

  explicit BoxLink(Stream& s) : _s(s), _reader(_line, sizeof(_line)), _head(0), _count(0), _seq(0),
                                _lastRx(0), _has(false), _sentAt(0), _tries(0) {
    _rarg[0] = 0;
    _rtype = 0;
  }

  // Queue a message for the other board. False if the queue is full.
  bool send(char type, const char* arg = "");
  // Call every loop(): reads the stream, sends/repeats the oldest message, handles ACKs.
  void service();

  bool available() const { return _has; }
  char type() const { return _rtype; }
  const char* arg() const { return _rarg; }
  void consume() { _has = false; }

  bool idle() const { return _count == 0; }  // everything sent has been acknowledged
  void clearQueue() { _count = 0; }

 private:
  struct Msg {
    char type;
    char arg[ARG];
    uint8_t seq;
  };
  void transmit();
  void handleLine(const char* line);

  Stream& _s;
  char _line[ARG + 12];
  LineReader _reader;
  Msg _q[QUEUE];
  uint8_t _head, _count, _seq, _lastRx;
  char _rtype;
  char _rarg[ARG];
  bool _has;
  unsigned long _sentAt;
  uint8_t _tries;
};

// =============================================================================== EspBridge
// Arduino B asks the ESP-01S to make one HTTP request and waits (without blocking) for
// the answer. Only one request at a time. The JSON body is built by the caller straight
// into buffer(), which then also receives the answer (saves RAM on the ATmega328P).
class EspBridge {
 public:
  enum State : uint8_t { IDLE, WAITING, DONE, FAILED };

  EspBridge(Stream& s, char* buffer, uint8_t size, uint16_t timeoutMs = 4000)
      : _s(s), _b(buffer), _size(size), _timeout(timeoutMs), _state(IDLE), _status(0), _len(0), _startedAt(0), _listen(nullptr) {}

  // SoftwareSerial can only listen on one pin at a time: the sketch gives a function that
  // switches listening to the ESP-01S (true) or back to the link to Arduino A (false).
  void onListen(void (*fn)(bool)) { _listen = fn; }

  char* buffer() { return _b; }
  uint8_t size() const { return _size; }

  // Sends buffer() as the JSON body of "P <path> <body>". False if a request is running.
  bool request(const char* path);
  // Sends one raw line to the ESP-01S that needs no answer (e.g. "Z" = "I am going to sleep").
  void sendLine(const char* line);
  void service();  // call every loop()

  State state() const { return _state; }
  bool busy() const { return _state == WAITING; }
  bool done() const { return _state == DONE || _state == FAILED; }
  int httpStatus() const { return _status; }     // 200 = OK, 0 = no Wi-Fi / no answer
  const char* body() const { return _b + _bodyAt; }
  void release() { _state = IDLE; }              // call after the answer was handled

 private:
  Stream& _s;
  char* _b;
  uint8_t _size;
  uint16_t _timeout;
  State _state;
  int _status;
  uint8_t _len, _bodyAt = 0;
  unsigned long _startedAt;
  void (*_listen)(bool);
};

// ============================================================================ JSON helpers
// Not a full parser: they look for  "key":  in the short JSON the server sends.
long jsonLong(const char* body, const char* key, long fallback = 0);
bool jsonText(const char* body, const char* key, char* out, uint8_t outSize);
// Walks the  "act":[{"n":"buzzer","v":1},...]  list. Start with from = body, then pass the
// returned pointer again. Returns nullptr when there are no more commands.
const char* jsonNextAct(const char* from, char* name, uint8_t nameSize, uint8_t* value);

#endif  // BOXCOMM_H
