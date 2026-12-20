# BoxWatch box hardware (v2.0: two Arduino Pro Minis + ESP-01S)

```
Keypad, RFID, relay -> Pro Mini A --link (A2/A3)--> Pro Mini B --ESP serial (D2/D3)--> ESP-01S --Wi-Fi--> BoxWatch server
                                                    sensors, LCD, SD card, LEDs, buzzer
```

| Folder | Board | Job |
|---|---|---|
| `boxwatch_arduino_a/` | Pro Mini A (3.3 V, 8 MHz) | 4x4 keypad (D2-D9), MFRC522 RFID (D10-D13, RST A0), relay + solenoid (A1). Reports key presses and card taps to B, opens the lock when told. |
| `boxwatch_arduino_b/` | Pro Mini B (3.3 V, 8 MHz) | The brain. Load cell (D4/D5), IR (D6), reed switch (D7), SD card (D8, SPI), LEDs (D9/D10), buzzer (A1), LCD (I2C A4/A5). Runs the modes, logs, sleeps. |
| `boxwatch_esp01s/` | ESP-01S | Wi-Fi bridge to the server. Stays awake while B sleeps and wakes it. Wi-Fi/server settings are kept in EEPROM and set from its own setup page. |
| `libraries/BoxSensors/` | | Every sensor and output as classes (rubric: one sensors library, OOP). |
| `libraries/BoxComm/` | | Communication: the A-B link protocol with ACK and resend, the ESP-01S bridge, small JSON helpers. |
| `legacy/` | Arduino Uno | The old v1.4 single-board sketch, kept for reference only. |

**Install:** copy `libraries/BoxSensors` and `libraries/BoxComm` into your Arduino `libraries` folder. Also install
**MFRC522** (both A and B include it through BoxSensors) and **LiquidCrystal_I2C** (B). SD, Wire, SoftwareSerial, EEPROM
and the ESP8266 core come with the IDE. Upload with board *Arduino Pro or Pro Mini*, ATmega328P **3.3 V 8 MHz**.
I could not compile the sketches in the environment that wrote them, so check RAM on B after your first build
(SD + LCD + SoftwareSerial are the big users).

## The three modes (AUTO / MAINTENANCE / SLEEP)

Chosen on the website's Control Center; B holds the `enum Mode` and a `switch` in `loop()`.

| Mode | The box |
|---|---|
| AUTO | Handles keypad, RFID and the door, posts live readings every 5 s, saves a reading every 3-5 min. |
| MAINTENANCE | Automatic operation paused. The website can request a fresh sensor check and switch the solenoid, buzzer and LEDs. |
| SLEEP | B tells the ESP "Z", then sleeps (`SLEEP_MODE_PWR_DOWN`, `sleep_bod_disable()` right before `sleep_cpu()`, ADC and unused modules off, unused pins set). The ESP-01S keeps polling the server. On **Wake** it pulls D2/INT0 low for 40 ms, B wakes through that hardware interrupt, re-syncs its clock and returns to AUTO. |

## Offline database (SD card) and sync

Every 3-5 minutes (the website sets it) B saves a reading. If the server can't be reached it appends the row to
`PENDING.CSV` on the SD card. When the connection is back it sends the backlog in batches with its original
timestamps; the server ignores duplicates, so a resend after a dropped connection is harmless. The website marks
those rows "SD sync". Time comes from the server on every reply and is carried by `millis()` between replies.
(A DS3231 on the I2C bus would keep time across power loss. It is not in the schematic.)

## Low power checklist (rubric)

- Pro Mini + ESP-01S, no regulator LED or USB chip on the board.
- Power-down sleep with the brown-out detector disabled immediately before `sleep_cpu()`.
- ADC off, `power_all_disable()` while asleep, unused pins (`D0, D1, A0` on B; `D0, D1, A4, A5` on A) driven to a defined level.
- HX711 put into its power-down state before sleep; LCD backlight off; LEDs and buzzer off.

## Wiring notes from the schematic review

- Two SoftwareSerial ports on B (ESP and link) cannot listen at once, so B is always the master: it asks, then listens on that one port. A and the ESP never talk unprompted.
- B's D2/D3 are the only hardware-interrupt pins and are used by the ESP serial lines; wake uses D2 (INT0, LOW level).
- A cannot use INT0/INT1 (keypad rows), so it stays awake. Only B sleeps.
- The SD module's +5 V net needs a source, or use a 3.3 V-compatible module.
- Keep the 100 uF + 0.1 uF capacitors near the ESP-01S: it draws ~300 mA when it transmits.
- Relay modules are often active-LOW: see `RELAY_ACTIVE_LOW` in sketch A.

## ESP-01S setup page

If the ESP-01S can't join Wi-Fi within 25 s (or has never been set up) it opens the network **BoxWatch-Setup**
(password in the sketch). Browse to `192.168.4.1`, enter Wi-Fi name and password, the server address
(e.g. `https://your-name.trycloudflare.com`) and the box key from Settings > My box. They are saved in EEPROM,
so nothing is edited in code.

## Testing without hardware

`node scripts/fake-box.js` still simulates a box for the website (see the main README).
