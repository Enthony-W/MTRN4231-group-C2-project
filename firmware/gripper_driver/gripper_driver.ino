// gripper_driver.ino — Arduino Uno firmware for the electromagnet end-effector
// Talks to the ROS 2 gripper_bridge node over USB serial (115200 baud, '\n' terminated).
//
// Wiring: D9 -> MOS module SIG, GND -> MOS module GND
//         12V -> VIN/GND, magnet -> V+/V-, 1N4004 across V+/V- (stripe to V+)
//
// Protocol (host -> Arduino)      Reply (Arduino -> host)
//   M<0-100>   set strength %       OK M<n>        e.g. "M65" -> "OK M65"
//   ?          query                STATE M<n>
//   anything else                   ERR <text>
// Unsolicited:
//   READY          after boot / reset (magnet off)
//   TIMEOUT        watchdog fired: no command for WATCHDOG_MS while magnet on -> magnet off
//
// Any valid command (including "?") feeds the watchdog. The bridge sends "?" every second.

const uint8_t MAG_PIN = 9;
const unsigned long WATCHDOG_MS = 3000;   // 0 disables the watchdog
const uint8_t MAX_LINE = 16;

uint8_t pct = 0;
unsigned long lastCmd = 0;
char buf[MAX_LINE + 1];
uint8_t len = 0;
bool overflow = false;

void setPct(uint8_t p) {
  pct = p > 100 ? 100 : p;
  analogWrite(MAG_PIN, (uint16_t)pct * 255 / 100);
}

void reply(const __FlashStringHelper *prefix) {
  Serial.print(prefix);
  Serial.println(pct);
}

void handle(char *cmd) {
  // trim leading spaces
  while (*cmd == ' ') cmd++;
  if (cmd[0] == 'M' || cmd[0] == 'm') {
    char *p = cmd + 1;
    if (*p == '\0') { Serial.println(F("ERR missing value")); return; }
    long v = 0;
    for (; *p; p++) {
      if (*p < '0' || *p > '9') { Serial.println(F("ERR bad value")); return; }
      v = v * 10 + (*p - '0');
      if (v > 100) { Serial.println(F("ERR range 0-100")); return; }
    }
    setPct((uint8_t)v);
    lastCmd = millis();
    reply(F("OK M"));
  } else if (cmd[0] == '?') {
    lastCmd = millis();
    reply(F("STATE M"));
  } else if (cmd[0] != '\0') {
    Serial.print(F("ERR unknown ")); Serial.println(cmd);
  }
}

void setup() {
  pinMode(MAG_PIN, OUTPUT);
  setPct(0);
  Serial.begin(115200);
  Serial.println(F("READY"));
  lastCmd = millis();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[len] = '\0';
      if (overflow) Serial.println(F("ERR line too long"));
      else handle(buf);
      len = 0; overflow = false;
    } else if (len < MAX_LINE) {
      buf[len++] = c;
    } else {
      overflow = true;
    }
  }

  if (WATCHDOG_MS && pct && millis() - lastCmd > WATCHDOG_MS) {
    setPct(0);
    Serial.println(F("TIMEOUT"));
  }
}
