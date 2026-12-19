// ST25DV16K bring-up test for the Olimex ESP32-POE.
//
// Wiring (STEMMA QT pigtail):
//   red    -> 3.3V
//   black  -> GND
//   blue   -> GPIO13 (SDA)
//   yellow -> GPIO16 (SCL)
//   GPO pad on the breakout -> GPIO14 (optional, for the high/low signal)
//
// Serial monitor at 115200. Commands, each ending with Enter:
//   s                 scan the I2C bus
//   r                 read the URL stored on the tag
//   u example.com/x   write https://example.com/x to the tag
//   g                 print the GPO configuration register
//
// It also prints a line whenever a phone's field appears or disappears, when
// the tag reports an event, and when the GPO pin pulses.

#include <Arduino.h>
#include <Wire.h>
#include <ST25DVSensor.h>

const int PIN_SDA = 13;
const int PIN_SCL = 16;
const int PIN_GPO = 14;

const uint8_t ADDR_USER = 0x53;     // user memory and dynamic registers
const uint8_t ADDR_SYSTEM = 0x57;   // static configuration
const uint16_t REG_GPO = 0x0000;        // system area: what makes GPO fire
const uint16_t REG_IT_STS_DYN = 0x2005; // which events happened (cleared by reading)
const uint16_t REG_EH_CTRL_DYN = 0x2006; // bit 2 = RF field present

// -1 for the pins: the library must not drive GPO or LPD itself.
ST25DV tag(-1, -1, &Wire);
bool tagReady = false;

volatile uint32_t gpoEdges = 0;
void IRAM_ATTR onGpoEdge() { gpoEdges = gpoEdges + 1; }

static int readReg(uint8_t addr, uint16_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(static_cast<uint8_t>(reg >> 8));
  Wire.write(static_cast<uint8_t>(reg & 0xFF));
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(addr, static_cast<uint8_t>(1)) != 1) return -1;
  return Wire.read();
}

static bool tagAnswers() {
  Wire.beginTransmission(ADDR_USER);
  return Wire.endTransmission() == 0;
}

// Software I2C address probe, independent of the Wire library.
static void bbRelease(int p) { pinMode(p, INPUT_PULLUP); }
static void bbLow(int p) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
static bool bbProbe(int sda, int scl, uint8_t addr) {
  bbRelease(sda); bbRelease(scl); delayMicroseconds(50);
  if (!digitalRead(sda) || !digitalRead(scl)) return false;   // bus stuck low
  bbLow(sda); delayMicroseconds(20); bbLow(scl); delayMicroseconds(20);   // start
  uint8_t b = static_cast<uint8_t>(addr << 1);
  for (int i = 7; i >= 0; i--) {
    if (b & (1 << i)) bbRelease(sda); else bbLow(sda);
    delayMicroseconds(20); bbRelease(scl); delayMicroseconds(20); bbLow(scl); delayMicroseconds(10);
  }
  bbRelease(sda); delayMicroseconds(20); bbRelease(scl); delayMicroseconds(20);
  bool ack = digitalRead(sda) == LOW;
  bbLow(scl); delayMicroseconds(10); bbLow(sda); delayMicroseconds(20);
  bbRelease(scl); delayMicroseconds(20); bbRelease(sda); delayMicroseconds(50);   // stop
  return ack;
}

static void scanBus() {
  Serial.println("I2C scan:");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  0x%02X%s\n", a,
                    a == ADDR_USER ? "  user memory" : a == ADDR_SYSTEM ? "  system configuration" : "");
      found++;
    }
  }
  if (found == 0) Serial.println("  nothing answered: check wiring and that the board is on 3.3V");
}

static void printEvents(int sts) {
  static const char* const names[8] = {"RF_USER", "RF_ACTIVITY", "RF_INTERRUPT", "FIELD_FALLING",
                                       "FIELD_RISING", "RF_PUT_MSG", "RF_GET_MSG", "RF_WRITE"};
  Serial.printf("[%lu] tag events 0x%02X:", millis(), sts);
  for (int b = 0; b < 8; b++) {
    if (sts & (1 << b)) Serial.printf(" %s", names[b]);
  }
  Serial.println();
}

static void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;
  const char cmd = line[0];
  if (cmd == 's') {
    scanBus();
  } else if (cmd == 'g') {
    int v = readReg(ADDR_SYSTEM, REG_GPO);
    if (v < 0) Serial.println("GPO register: read failed");
    else Serial.printf("GPO register: 0x%02X (bit 7 = enabled, bit 3 = field change, bit 6 = RF write, bit 1 = RF activity)\n", v);
  } else if (cmd == 'r') {
    if (!tagReady) { Serial.println("tag not ready"); return; }
    String uri;
    int rc = tag.readURI(&uri);
    if (rc == 0) Serial.println("URL on tag: " + uri);
    else Serial.printf("read failed (code %d): the tag may be empty or hold something other than a URL\n", rc);
  } else if (cmd == 'u') {
    if (!tagReady) { Serial.println("tag not ready"); return; }
    String url = line.substring(1);
    url.trim();
    if (url.startsWith("https://")) url = url.substring(8);
    if (url.length() == 0) { Serial.println("usage: u example.com/page"); return; }
    uint32_t t0 = millis();
    int rc = tag.writeURI(URI_ID_0x04_STRING, url, "");
    if (rc == 0) Serial.printf("wrote https://%s in %lu ms\n", url.c_str(), millis() - t0);
    else Serial.printf("write failed (code %d)\n", rc);
  } else {
    Serial.println("commands: s (scan), r (read URL), u <address> (write URL), g (GPO register)");
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\nST25DV test");
  pinMode(PIN_GPO, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_GPO), onGpoEdge, CHANGE);
  Wire.begin(PIN_SDA, PIN_SCL);
  Serial.println("commands: s (scan), r (read URL), u <address> (write URL), g (GPO register)");
}

void loop() {
  static String line;
  while (Serial.available()) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      handleCommand(line);
      line = "";
    } else if (line.length() < 200) {
      line += c;
    }
  }

  // Until the tag answers, check for it every 2 s instead of polling it.
  static uint32_t lastLook = 0;
  if (!tagReady) {
    if (millis() - lastLook < 2000) return;
    lastLook = millis();
    if (!tagAnswers()) {
      // Diagnose: are the lines pulled up at all, and does it answer with the wires swapped?
      Wire.end();
      pinMode(PIN_SDA, INPUT_PULLDOWN);
      pinMode(PIN_SCL, INPUT_PULLDOWN);
      delay(5);
      int sda = digitalRead(PIN_SDA), scl = digitalRead(PIN_SCL);
      Wire.begin(PIN_SCL, PIN_SDA);
      bool swapped = tagAnswers();
      Wire.end();
      Wire.begin(PIN_SDA, PIN_SCL);
      // Look for the tag on every pair of side-header pins, in case a wire is one pin off.
      static const int cand[] = {4, 5, 13, 14, 15, 16, 32, 33};
      for (int x : cand) {
        for (int y : cand) {
          if (x == y || (x == PIN_SDA && y == PIN_SCL)) continue;
          Wire.end();
          Wire.begin(x, y);
          Wire.setTimeOut(20);
          if (tagAnswers()) Serial.printf("FOUND the tag with SDA on GPIO%d and SCL on GPIO%d\n", x, y);
        }
      }
      Wire.end();
      for (int x : cand) {
        for (int y : cand) {
          if (x == y) continue;
          for (uint8_t ad : {0x53, 0x57, 0x2D}) {
            if (bbProbe(x, y, ad)) Serial.printf("SOFTWARE PROBE: 0x%02X answers with SDA on GPIO%d, SCL on GPIO%d\n", ad, x, y);
          }
        }
      }
      Serial.print("idle levels with pull-down:");
      for (int x : cand) { pinMode(x, INPUT_PULLDOWN); delay(2); Serial.printf(" %d=%d", x, digitalRead(x)); }
      Serial.print("   with pull-up:");
      for (int x : cand) { pinMode(x, INPUT_PULLUP); delay(2); Serial.printf(" %d=%d", x, digitalRead(x)); }
      Serial.println();
      Wire.end();
      Wire.begin(PIN_SDA, PIN_SCL);
      Serial.printf("no tag: SDA idles %s, SCL idles %s, answers with wires swapped: %s\n",
                    sda ? "HIGH" : "LOW", scl ? "HIGH" : "LOW", swapped ? "YES" : "no");
      return;
    }
    scanBus();
    tagReady = (tag.begin() == 0);
    Serial.println(tagReady ? "tag ready" : "tag answered but did not start");
    handleCommand("g");
    handleCommand("r");
    return;
  }

  static uint32_t lastPoll = 0;
  if (millis() - lastPoll >= 50) {
    lastPoll = millis();

    static int lastField = -1;
    int eh = readReg(ADDR_USER, REG_EH_CTRL_DYN);
    if (eh >= 0) {
      int field = (eh & 0x04) ? 1 : 0;
      if (field != lastField) {
        Serial.printf("[%lu] field %s\n", millis(), field ? "PRESENT (phone on the tag)" : "gone");
        lastField = field;
      }
    }

    int sts = readReg(ADDR_USER, REG_IT_STS_DYN);
    if (sts > 0) printEvents(sts);

    static uint32_t lastEdges = 0;
    static int lastLevel = -1;
    uint32_t edges = gpoEdges;
    int level = digitalRead(PIN_GPO);
    if (edges != lastEdges || level != lastLevel) {
      Serial.printf("[%lu] GPO pin: %lu edge(s) since last report, level now %s\n", millis(),
                    static_cast<unsigned long>(edges - lastEdges), level ? "HIGH" : "LOW");
      lastEdges = edges;
      lastLevel = level;
    }
  }
}
