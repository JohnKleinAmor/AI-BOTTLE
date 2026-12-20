// =======================================================================================
// BoxWatch - ESP-01S Wi-Fi bridge                                           CpE 414
// ---------------------------------------------------------------------------------------
// The ESP-01S only does Wi-Fi. Arduino B sends it one line per request over serial (9600),
// the ESP-01S sends it to the BoxWatch server and writes the answer back:
//
//   Arduino B -> ESP:  P /status {"doorClosed":1,...}
//   ESP -> Arduino B:  R 200 {"ok":1,"mode":"AUTO","every":180,"t":1763900000}
//   Arduino B -> ESP:  Z            "I am going to sleep"
//
// Wiring (schematic "ESP 01S"):  ESP TX -> Arduino B D2 (INT0)    ESP RX <- Arduino B D3
//                                3.3 V supply with a 100 uF capacitor, CH_PD/EN to 3.3 V
//
// SLEEP (rubric "SLEEP Guide"): only the Arduino sleeps. After "Z" this ESP stays awake,
// keeps asking the server for commands every 3 s (so the website still sees the box
// as online and its Sleep log is kept) and when the server says "wake":1 it pulls its TX
// pin LOW for 40 ms. TX is wired to Arduino B's INT0 pin, so that wakes the Arduino.
//
// EXTRA FEATURE (+5): the Wi-Fi name, password, server address and box key are stored in
// EEPROM. If the box can't join Wi-Fi within 25 s it opens its own network
// "BoxWatch-Setup" (password boxwatch1). Connect to it with a phone and open
// http://192.168.4.1 to change those values; no re-programming needed.
//
// Board: "Generic ESP8266 Module" (esp8266 by ESP8266 Community, Boards Manager URL
// https://arduino.esp8266.com/stable/package_esp8266com_index.json). Flash size 1 MB.
//
// Do NOT add Serial.print() debugging here: everything printed goes to Arduino B.
// =======================================================================================

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <ESP8266HTTPClient.h>
#include <WiFiClientSecureBearSSL.h>
#include <EEPROM.h>

// ======== DEFAULTS: used until you save something on the setup page ========
const char* DEFAULT_SSID = "iPhone";
const char* DEFAULT_PASS = "Nicole295";
// Same Wi-Fi as the computer running `node server.js`:  "http://192.168.1.10:8080"
// Through the internet / Cloudflare Tunnel:            "https://boxwatch.watch"
const char* DEFAULT_SERVER = "https://boxwatch.watch";
// From the website: Settings > My box > Create box key (shown once).
const char* DEFAULT_KEY = "3eace8004b4f46e0b3880bd7";
// ===========================================================================

const long SERIAL_BAUD = 9600;               // must match ESP_BAUD in Arduino B
const uint16_t HTTP_TIMEOUT_MS = 3500;       // shorter than Arduino B's 4 s wait
const uint16_t SLEEP_POLL_MS = 3000;         // how often we ask the server while Arduino B sleeps
const uint16_t WAKE_PULSE_MS = 40;           // LOW time on TX that wakes Arduino B
const uint32_t PORTAL_AFTER_MS = 25000;      // no Wi-Fi after this long: open the setup network
const uint32_t PORTAL_OPEN_MS = 300000;      // keep it open for 5 minutes, then try again
const char* AP_NAME = "BoxWatch-Setup";
const char* AP_PASS = "boxwatch1";

// ------------------------------------------------------------------ settings in EEPROM
struct Config {
  uint32_t magic;
  char ssid[33];
  char pass[65];
  char server[80];
  char key[33];
};
const uint32_t CONFIG_MAGIC = 0xB0A7C0DE;
Config cfg;

void loadConfig() {
  EEPROM.begin(sizeof(Config));
  EEPROM.get(0, cfg);
  if (cfg.magic != CONFIG_MAGIC) {            // nothing saved yet: use the defaults above
    memset(&cfg, 0, sizeof(cfg));
    strlcpy(cfg.ssid, DEFAULT_SSID, sizeof(cfg.ssid));
    strlcpy(cfg.pass, DEFAULT_PASS, sizeof(cfg.pass));
    strlcpy(cfg.server, DEFAULT_SERVER, sizeof(cfg.server));
    strlcpy(cfg.key, DEFAULT_KEY, sizeof(cfg.key));
  }
  cfg.ssid[sizeof(cfg.ssid) - 1] = cfg.pass[sizeof(cfg.pass) - 1] = 0;
  cfg.server[sizeof(cfg.server) - 1] = cfg.key[sizeof(cfg.key) - 1] = 0;
}

void saveConfig() {
  cfg.magic = CONFIG_MAGIC;
  EEPROM.put(0, cfg);
  EEPROM.commit();
}

// ------------------------------------------------------------------ state
ESP8266WebServer web(80);
String line;                                  // line being received from Arduino B
String lastStatusBody = "{}";                 // the last /status Arduino B sent
bool sleeping = false;                        // Arduino B is asleep: we poll for it
bool portalOpen = false;
unsigned long bootMs = 0, portalSince = 0, lastSleepPoll = 0, lastPulse = 0, lastWifiTry = 0;

void reply(int code, const String& body) {
  Serial.print("R ");
  Serial.print(code);
  Serial.print(' ');
  Serial.print(body);
  Serial.print('\n');
}

// ------------------------------------------------------------------ Wi-Fi + setup page
void connectWifi() {
  if (WiFi.status() == WL_CONNECTED) return;
  if (millis() - lastWifiTry < 8000 && lastWifiTry) return;   // don't hammer the router
  lastWifiTry = millis();
  WiFi.mode(portalOpen ? WIFI_AP_STA : WIFI_STA);
  WiFi.begin(cfg.ssid, cfg.pass);
}

String htmlEscape(const char* s) {
  String out;
  for (; *s; s++) {
    if (*s == '&') out += F("&amp;");
    else if (*s == '<') out += F("&lt;");
    else if (*s == '>') out += F("&gt;");
    else if (*s == '"') out += F("&quot;");
    else out += *s;
  }
  return out;
}

void handleRoot() {
  String page = F("<!doctype html><meta name=viewport content='width=device-width,initial-scale=1'>"
                  "<title>BoxWatch setup</title><body style='font-family:sans-serif;max-width:420px;margin:24px auto;padding:0 16px'>"
                  "<h2>BoxWatch box setup</h2><p>Saved in this box's memory (EEPROM). The box restarts after saving.</p>"
                  "<form method=POST action=/save>"
                  "<p>Wi-Fi name<br><input name=ssid style='width:100%;padding:8px' value=\"");
  page += htmlEscape(cfg.ssid);
  page += F("\"></p><p>Wi-Fi password<br><input name=pass type=password style='width:100%;padding:8px' placeholder='(leave empty to keep)'></p>"
            "<p>Server address<br><input name=server style='width:100%;padding:8px' value=\"");
  page += htmlEscape(cfg.server);
  page += F("\"></p><p>Box key<br><input name=key style='width:100%;padding:8px' placeholder='(leave empty to keep)'></p>"
            "<p><button style='padding:10px 18px;font-size:16px'>Save and restart</button></p></form>"
            "<p style='color:#666'>Wi-Fi status: ");
  page += (WiFi.status() == WL_CONNECTED) ? F("connected") : F("not connected");
  page += F("</p></body>");
  web.send(200, "text/html", page);
}

void handleSave() {
  String s = web.arg("ssid"), p = web.arg("pass"), sv = web.arg("server"), k = web.arg("key");
  s.trim(); sv.trim(); k.trim();
  if (s.length() == 0 || s.length() > 32 || sv.length() < 8 || sv.length() > 79 || k.length() > 32) {
    web.send(400, "text/plain", "Check the values: Wi-Fi name (1-32 characters) and server address are required.");
    return;
  }
  strlcpy(cfg.ssid, s.c_str(), sizeof(cfg.ssid));
  if (p.length()) strlcpy(cfg.pass, p.c_str(), sizeof(cfg.pass));        // empty = keep the old one
  strlcpy(cfg.server, sv.c_str(), sizeof(cfg.server));
  if (k.length()) strlcpy(cfg.key, k.c_str(), sizeof(cfg.key));
  saveConfig();
  web.send(200, "text/html", F("<meta name=viewport content='width=device-width,initial-scale=1'><body style='font-family:sans-serif;padding:24px'><h2>Saved</h2><p>The box is restarting.</p>"));
  delay(800);
  ESP.restart();
}

void openPortal() {
  if (portalOpen) return;
  portalOpen = true;
  portalSince = millis();
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_NAME, AP_PASS);
  web.on("/", HTTP_GET, handleRoot);
  web.on("/save", HTTP_POST, handleSave);
  web.begin();
}

void closePortal() {
  if (!portalOpen) return;
  portalOpen = false;
  web.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
}

// ------------------------------------------------------------------ talking to the server
// One POST to <server>/api/device<path>. Returns the HTTP status (0 = no Wi-Fi / no answer).
int httpPost(const String& path, const String& body, String& answer) {
  answer = "";
  if (WiFi.status() != WL_CONNECTED) return 0;

  String url = String(cfg.server) + "/api/device" + path;
  HTTPClient http;
  WiFiClient plain;
  std::unique_ptr<BearSSL::WiFiClientSecure> secure(new BearSSL::WiFiClientSecure);

  bool started;
  if (url.startsWith("https")) {
    // The certificate isn't checked (the ESP-01S has no room for a certificate store).
    // The connection is still encrypted and the server still checks the box key.
    secure->setInsecure();
    started = http.begin(*secure, url);
  } else {
    started = http.begin(plain, url);
  }
  if (!started) return 0;

  http.setTimeout(HTTP_TIMEOUT_MS);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("X-Box-Key", cfg.key);
  int code = http.POST(body);
  if (code > 0) {
    answer = http.getString();
    answer.replace("\r", "");
    answer.replace("\n", "");
    if (answer.length() > 220) answer = answer.substring(0, 220);   // Arduino B's buffer is 224
  }
  http.end();
  return code > 0 ? code : 0;
}

void forward(const String& path, const String& body) {
  String answer;
  int code = httpPost(path, body, answer);
  if (code == 0) reply(0, "{\"ok\":0,\"msg\":\"Server offline\"}");
  else reply(code, answer);
}

// Pull TX low long enough for the ATmega328P to wake from power-down on INT0 (LOW level).
void wakeArduino() {
  Serial.flush();
  Serial.end();
  pinMode(1, OUTPUT);                         // GPIO1 = TX
  digitalWrite(1, LOW);
  delay(WAKE_PULSE_MS);
  digitalWrite(1, HIGH);
  delay(5);
  Serial.begin(SERIAL_BAUD);
  lastPulse = millis();
}

// While Arduino B sleeps: keep the website informed and listen for the Wake command.
void pollWhileSleeping() {
  String body = lastStatusBody;
  body.replace("\"asleep\":0", "\"asleep\":1");
  String answer;
  int code = httpPost("/status", body, answer);
  if (code == 200 && answer.indexOf("\"wake\":1") >= 0 && millis() - lastPulse > 1500) wakeArduino();
}

void handleLine(const String& l) {
  if (l == "Z") {                             // Arduino B: "I'm going to sleep"
    sleeping = true;
    lastSleepPoll = millis();
    return;
  }
  sleeping = false;                           // any other line means the Arduino is awake
  if (!l.startsWith("P ")) return;
  int space = l.indexOf(' ', 2);
  String path = space > 0 ? l.substring(2, space) : l.substring(2);
  String body = space > 0 ? l.substring(space + 1) : "{}";
  if (!path.startsWith("/")) return;
  if (path == "/status") lastStatusBody = body;
  forward(path, body);
}

// ------------------------------------------------------------------ Arduino
void setup() {
  Serial.begin(SERIAL_BAUD);
  loadConfig();
  line.reserve(240);
  bootMs = millis();
  WiFi.persistent(false);
  connectWifi();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      line.trim();
      if (line.length()) handleLine(line);
      line = "";
    } else if (c != '\r' && line.length() < 240) {
      line += c;
    }
  }

  connectWifi();                              // reconnect in the background if the router restarted

  // Can't join Wi-Fi: open the setup network so the settings can be fixed from a phone.
  if (WiFi.status() != WL_CONNECTED && !portalOpen && millis() - bootMs > PORTAL_AFTER_MS) openPortal();
  if (portalOpen) {
    web.handleClient();
    if (WiFi.status() == WL_CONNECTED && millis() - portalSince > 60000UL) closePortal();   // joined: no need for the portal
    else if (millis() - portalSince > PORTAL_OPEN_MS) { closePortal(); bootMs = millis(); }
  }

  if (sleeping && millis() - lastSleepPoll >= SLEEP_POLL_MS) {
    lastSleepPoll = millis();
    pollWhileSleeping();
  }
}
