/*
 * SmartAwning_Controller.ino
 * Final Smart Awning Controller (Arduino UNO R3 + PCA9685 + 4x MG90S + BH1750)
 *
 * Hardware Connections:
 * - PCA9685 Servo Driver: Hardware I2C (SDA = A4, SCL = A5, Address = 0x40)
 *   - Motor 1 (Top blade)    -> CH12 | OPEN (90 deg horiz) = 37  | CLOSED (0 deg vert) = 132
 *   - Motor 2 (2nd blade)    -> CH13 | OPEN (90 deg horiz) = 20  | CLOSED (0 deg vert) = 113
 *   - Motor 3 (3rd blade)    -> CH14 | OPEN (90 deg horiz) = 3   | CLOSED (0 deg vert) = 97
 *   - Motor 4 (Bottom blade) -> CH15 | OPEN (90 deg horiz) = 53  | CLOSED (0 deg vert) = 150
 * - BH1750 Light Sensor: 3.3V-Safe Open-Drain Software I2C (SDA = A2, SCL = A3, Address = 0x23)
 *
 * Automatic Control Logic (checked every 2 seconds):
 * - Target Lux Band: 250 .. 350 lx (adjustable via Serial: "range <min> <max>")
 * - If Lux < 250 lx : Open awning by +5 deg every 2 seconds until either:
 *                     (a) blades reach 90 deg (completely horizontal / open), OR
 *                     (b) Lux returns inside 250 .. 350 lx band
 * - If Lux > 350 lx : Close awning by -5 deg every 2 seconds until either:
 *                     (a) blades reach 0 deg (completely vertical / closed), OR
 *                     (b) Lux returns inside 250 .. 350 lx band
 * - If 250 <= Lux <= 350 lx : Hold current blade angle
 *
 * Live Serial Commands (9600 baud):
 *   auto              -> Enable automatic light control (default on startup)
 *   open              -> Manual override: fully open (90 deg horizontal)
 *   close             -> Manual override: fully closed (0 deg vertical)
 *   deg <0..90>       -> Manual override: set physical blade angle (0=vertical, 90=horizontal)
 *   range <min> <max> -> Change target Lux band live (e.g. "range 250 350")
 *   off   (or s)      -> Relax all 4 servos (PWM OFF)
 *   info              -> Display calibration table & current settings
 */

#include <Wire.h>

// -------------------- Hardware Pins & Addresses --------------------
const uint8_t PCA9685_ADDR = 0x40;
const uint8_t SERVO_CHANNELS[4] = {12, 13, 14, 15};

// MG90S 50Hz PWM pulse mapping (out of 4096 ticks per 20ms)
// 102 ticks (~500us) = 0 servo deg, 512 ticks (~2500us) = 180 servo deg
const uint16_t SERVO_MIN_TICKS = 102;
const uint16_t SERVO_MAX_TICKS = 512;

// Calibrated Servo Angles for Each Blade (M1..M4, top to bottom)
const int OPEN_SERVO_ANGLES[4]  = {37,  20,  3,  53};  // 90 deg physical (Horizontal / Full Open)
const int CLOSE_SERVO_ANGLES[4] = {132, 113, 97, 150}; //  0 deg physical (Vertical   / Full Closed)

// BH1750 Software I2C pins (3.3V open-drain)
const uint8_t SOFT_SDA = A2;
const uint8_t SOFT_SCL = A3;
uint8_t bh1750Addr = 0x23;

// -------------------- Automatic Control Parameters --------------------
float luxMin = 250.0f;
float luxMax = 350.0f;
const int STEP_DEG = 5;                         // Step +5 deg (open) or -5 deg (close) per check
const unsigned long CONTROL_INTERVAL_MS = 2000; // Check every 2 seconds

// -------------------- Runtime State --------------------
enum ControlMode { MODE_AUTO, MODE_MANUAL, MODE_OFF };
ControlMode mode = MODE_AUTO;

int currentAwningDeg = 90; // Physical blade angle: 90 = Horizontal (Open), 0 = Vertical (Closed)
int targetAwningDeg  = 90;
int lastServoDeg[4]  = {37, 20, 3, 53};

bool pcaOk = false;
bool bhOk  = false;
float latestLux = 0.0f;
bool latestLuxValid = false;

unsigned long lastRampMs    = 0;
unsigned long lastLogMs     = 0;
unsigned long lastControlMs = 0;
String cmdBuf = "";

// -------------------- 3.3V-Safe Open-Drain Software I2C (BH1750) --------------------
void sdaRelease() { pinMode(SOFT_SDA, INPUT); }
void sdaLow()     { digitalWrite(SOFT_SDA, LOW); pinMode(SOFT_SDA, OUTPUT); }

void sclRelease() {
  pinMode(SOFT_SCL, INPUT);
  uint16_t t = 0;
  while (digitalRead(SOFT_SCL) == LOW && t < 200) {
    delayMicroseconds(5);
    t++;
  }
}
void sclLow()   { digitalWrite(SOFT_SCL, LOW); pinMode(SOFT_SCL, OUTPUT); }
void i2cDelay() { delayMicroseconds(10); }

void softI2CBegin() {
  digitalWrite(SOFT_SDA, LOW);
  digitalWrite(SOFT_SCL, LOW);
  sdaRelease();
  sclRelease();
  delay(5);
}

bool softI2CBusHealthy() {
  sdaRelease();
  sclRelease();
  delayMicroseconds(30);
  return (digitalRead(SOFT_SDA) == HIGH && digitalRead(SOFT_SCL) == HIGH);
}

void softI2CStart() {
  sdaRelease(); sclRelease(); i2cDelay();
  sdaLow();     i2cDelay();
  sclLow();     i2cDelay();
}

void softI2CStop() {
  sdaLow();     i2cDelay();
  sclRelease(); i2cDelay();
  sdaRelease(); i2cDelay();
}

bool softI2CWriteByte(uint8_t data) {
  for (uint8_t i = 0; i < 8; i++) {
    if (data & 0x80) sdaRelease(); else sdaLow();
    data <<= 1;
    i2cDelay(); sclRelease(); i2cDelay(); sclLow(); i2cDelay();
  }
  sdaRelease(); i2cDelay(); sclRelease(); i2cDelay();
  bool ack = (digitalRead(SOFT_SDA) == LOW);
  sclLow(); i2cDelay();
  return ack;
}

uint8_t softI2CReadByte(bool sendAck) {
  uint8_t data = 0;
  sdaRelease();
  for (uint8_t i = 0; i < 8; i++) {
    data <<= 1;
    i2cDelay(); sclRelease(); i2cDelay();
    if (digitalRead(SOFT_SDA)) data |= 1;
    sclLow();
  }
  if (sendAck) sdaLow(); else sdaRelease();
  i2cDelay(); sclRelease(); i2cDelay(); sclLow(); i2cDelay();
  sdaRelease();
  return data;
}

bool bh1750WriteCmd(uint8_t addr, uint8_t cmd) {
  if (!softI2CBusHealthy()) return false;
  softI2CStart();
  if (!softI2CWriteByte((addr << 1) | 0)) { softI2CStop(); return false; }
  bool ok = softI2CWriteByte(cmd);
  softI2CStop();
  return ok;
}

bool bh1750Init() {
  if (!softI2CBusHealthy()) return false;
  uint8_t addrs[2] = {0x23, 0x5C};
  for (uint8_t i = 0; i < 2; i++) {
    if (bh1750WriteCmd(addrs[i], 0x01)) {
      delay(10);
      if (bh1750WriteCmd(addrs[i], 0x10)) {
        bh1750Addr = addrs[i];
        delay(180);
        return true;
      }
    }
  }
  return false;
}

bool bh1750ReadLux(float &luxOut) {
  if (!softI2CBusHealthy()) return false;
  softI2CStart();
  if (!softI2CWriteByte((bh1750Addr << 1) | 1)) { softI2CStop(); return false; }
  uint8_t msb = softI2CReadByte(true);
  uint8_t lsb = softI2CReadByte(false);
  softI2CStop();
  luxOut = (((uint16_t)msb << 8) | lsb) / 1.2f;
  return true;
}

// -------------------- PCA9685 50Hz Servo Driver --------------------
bool pcaWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

void pcaChannelOff(uint8_t ch) {
  uint8_t reg = 0x06 + 4 * ch;
  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write(reg);
  Wire.write(0x00);
  Wire.write(0x00);
  Wire.write(0x00);
  Wire.write(0x10); // Full OFF
  Wire.endTransmission();
}

void pcaAllOff() {
  for (uint8_t i = 0; i < 4; i++) {
    pcaChannelOff(SERVO_CHANNELS[i]);
  }
}

void pcaWriteTicks(uint8_t ch, uint16_t ticks) {
  uint8_t reg = 0x06 + 4 * ch;
  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write(reg);
  Wire.write(0x00);
  Wire.write(0x00);
  Wire.write(ticks & 0xFF);
  Wire.write((ticks >> 8) & 0x0F);
  Wire.endTransmission();
}

// Apply physical awning angle (0 = Vertical Closed, 90 = Horizontal Open) with 12-bit PWM precision
void applyAwningPhysicalAngle(int awningDeg) {
  awningDeg = constrain(awningDeg, 0, 90);
  float ratio = awningDeg / 90.0f;

  for (uint8_t i = 0; i < 4; i++) {
    float exactServoDeg = CLOSE_SERVO_ANGLES[i] + (OPEN_SERVO_ANGLES[i] - CLOSE_SERVO_ANGLES[i]) * ratio;
    exactServoDeg = constrain(exactServoDeg, 0.0f, 180.0f);
    lastServoDeg[i] = (int)(exactServoDeg + 0.5f);

    float exactTicks = SERVO_MIN_TICKS + (exactServoDeg / 180.0f) * (SERVO_MAX_TICKS - SERVO_MIN_TICKS);
    uint16_t ticks = (uint16_t)(exactTicks + 0.5f);
    pcaWriteTicks(SERVO_CHANNELS[i], ticks);
  }
}

bool pca9685Init50Hz() {
  Wire.beginTransmission(PCA9685_ADDR);
  if (Wire.endTransmission() != 0) return false;

  pcaWriteReg(0x00, 0x10); // SLEEP = 1
  pcaWriteReg(0xFE, 121);  // ~50 Hz
  pcaWriteReg(0x00, 0x20); // AI = 1, SLEEP = 0
  delay(2);
  pcaWriteReg(0x00, 0xA0); // RESTART = 1, AI = 1
  return true;
}

bool pca9685EnsureAwake() {
  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom(PCA9685_ADDR, (uint8_t)1) != 1) return false;
  uint8_t mode1 = Wire.read();

  if (mode1 & 0x10) {
    Serial.println(F("[WARN] PCA9685 woke from reset -> restoring 50Hz & blade angles"));
    pca9685Init50Hz();
    if (mode == MODE_OFF) pcaAllOff();
    else                  applyAwningPhysicalAngle(currentAwningDeg);
  }
  return true;
}

void setAwningTarget(int newDeg) {
  newDeg = constrain(newDeg, 0, 90);
  targetAwningDeg = newDeg;
  // For small steps (<= 10 deg, such as the 5-deg closing step), apply directly to overcome static friction cleanly
  if (abs(targetAwningDeg - currentAwningDeg) <= 10) {
    currentAwningDeg = targetAwningDeg;
    applyAwningPhysicalAngle(currentAwningDeg);
  }
}

// -------------------- Info & Serial Commands --------------------
void printInfo() {
  Serial.println(F("================ SMART AWNING CALIBRATION & CONFIG ================"));
  Serial.println(F("Blade | Channel | OPEN (90 deg Horiz) | CLOSED (0 deg Vert)"));
  for (uint8_t i = 0; i < 4; i++) {
    Serial.print(F("  M")); Serial.print(i + 1);
    Serial.print(F("  |  CH")); Serial.print(SERVO_CHANNELS[i]);
    Serial.print(F("   |         "));
    if (OPEN_SERVO_ANGLES[i] < 10) Serial.print(' ');
    Serial.print(OPEN_SERVO_ANGLES[i]);
    Serial.print(F("          |         "));
    Serial.println(CLOSE_SERVO_ANGLES[i]);
  }
  Serial.print(F("Auto Lux Range: "));
  Serial.print(luxMin, 0);
  Serial.print(F(" .. "));
  Serial.print(luxMax, 0);
  Serial.println(F(" lx (Check every 2s: <min -> +5 deg Open, >max -> -5 deg Close)"));
  Serial.println(F("Commands: auto | open | close | deg <0..90> | range <min> <max> | off | info"));
  Serial.println(F("==================================================================="));
}

void handleCommand(String line) {
  line.trim();
  line.toLowerCase();
  if (line.length() == 0) return;

  if (line == "info" || line == "help") {
    printInfo();
    return;
  }

  if (line == "off" || line == "s" || line == "stop") {
    mode = MODE_OFF;
    pcaAllOff();
    Serial.println(F("[OK] Mode: OFF (All 4 servos relaxed)"));
    return;
  }

  if (line == "auto") {
    mode = MODE_AUTO;
    applyAwningPhysicalAngle(currentAwningDeg);
    lastControlMs = millis() - CONTROL_INTERVAL_MS; // Trigger immediate check
    Serial.println(F("[OK] Mode: AUTO (Smart light tracking active)"));
    return;
  }

  if (line == "open") {
    mode = MODE_MANUAL;
    setAwningTarget(90);
    Serial.println(F("[OK] Mode: MANUAL -> Opening completely to 90 deg (Horizontal)"));
    return;
  }

  if (line == "close") {
    mode = MODE_MANUAL;
    setAwningTarget(0);
    Serial.println(F("[OK] Mode: MANUAL -> Closing completely to 0 deg (Vertical)"));
    return;
  }

  if (line.startsWith("deg ")) {
    int d = line.substring(4).toInt();
    d = constrain(d, 0, 90);
    mode = MODE_MANUAL;
    setAwningTarget(d);
    Serial.print(F("[OK] Mode: MANUAL -> Target physical angle = "));
    Serial.print(d);
    Serial.println(F(" deg"));
    return;
  }

  if (line.startsWith("range ")) {
    String rest = line.substring(6);
    rest.trim();
    int sp = rest.indexOf(' ');
    if (sp > 0) {
      float mn = rest.substring(0, sp).toFloat();
      float mx = rest.substring(sp + 1).toFloat();
      if (mx > mn && mn >= 0.0f) {
        luxMin = mn;
        luxMax = mx;
        Serial.print(F("[OK] Updated Auto Lux Range: "));
        Serial.print(luxMin, 0);
        Serial.print(F(" .. "));
        Serial.print(luxMax, 0);
        Serial.println(F(" lx"));
        return;
      }
    }
    Serial.println(F("[WARN] Usage: range <min> <max>  (e.g. range 250 350)"));
    return;
  }

  Serial.print(F("[WARN] Unknown command: "));
  Serial.println(line);
}

// -------------------- Setup & Loop --------------------
void setup() {
  Serial.begin(9600);
  cmdBuf.reserve(36);

  Wire.begin();
  pcaOk = pca9685Init50Hz();

  softI2CBegin();
  bhOk = bh1750Init();

  // Start smoothly in Full Open (90 deg horizontal) state
  currentAwningDeg = 90;
  targetAwningDeg  = 90;
  if (pcaOk) {
    applyAwningPhysicalAngle(currentAwningDeg);
  }

  Serial.println(F("==================================================================="));
  Serial.println(F("          SMART AWNING CONTROLLER - AUTOMATIC LIGHT MODE           "));
  Serial.println(F("==================================================================="));
  Serial.println(pcaOk ? F("[OK] PCA9685 Servo Driver active at 50Hz")
                       : F("[ERROR] PCA9685 NOT found at 0x40!"));
  Serial.println(bhOk  ? F("[OK] BH1750 Light Sensor active on A2/A3")
                       : F("[ERROR] BH1750 NOT found on A2/A3!"));
  printInfo();

  unsigned long now = millis();
  lastRampMs    = now;
  lastLogMs     = now;
  lastControlMs = now;
}

void loop() {
  // 1) Parse incoming Serial commands
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdBuf.length() > 0) {
        handleCommand(cmdBuf);
        cmdBuf = "";
      }
    } else if (cmdBuf.length() < 34) {
      cmdBuf += c;
    }
  }

  unsigned long now = millis();

  // 2) Smooth gliding for large movements (e.g. opening back up to 90 deg)
  if (mode != MODE_OFF && currentAwningDeg != targetAwningDeg && (now - lastRampMs >= 25)) {
    lastRampMs = now;
    if (currentAwningDeg < targetAwningDeg) currentAwningDeg++;
    else                                    currentAwningDeg--;
    applyAwningPhysicalAngle(currentAwningDeg);
  }

  // 3) Read light sensor & print live status every 1 second
  if (now - lastLogMs >= 1000) {
    lastLogMs = now;
    pcaOk = pca9685EnsureAwake();

    if (!bhOk) bhOk = bh1750Init();
    latestLuxValid = bhOk && bh1750ReadLux(latestLux);
    if (!latestLuxValid) bhOk = false;

    Serial.print(mode == MODE_AUTO ? F("[AUTO] ") : (mode == MODE_MANUAL ? F("[MANUAL] ") : F("[OFF] ")));
    Serial.print(F("Light: "));
    if (latestLuxValid) {
      Serial.print(latestLux, 1);
      Serial.print(F(" lx"));
    } else {
      Serial.print(F("ERR"));
    }

    Serial.print(F(" | Blade: "));
    Serial.print(currentAwningDeg);
    if (currentAwningDeg != targetAwningDeg) {
      Serial.print(F("->"));
      Serial.print(targetAwningDeg);
    }
    Serial.print(F(" deg ("));
    if (currentAwningDeg == 90)      Serial.print(F("FULL OPEN"));
    else if (currentAwningDeg == 0)  Serial.print(F("FULL CLOSED"));
    else                             Serial.print(F("PARTIAL"));
    Serial.print(F(") | Servos: "));
    for (uint8_t i = 0; i < 4; i++) {
      Serial.print('M'); Serial.print(i + 1); Serial.print(':');
      Serial.print(lastServoDeg[i]);
      if (i < 3) Serial.print(' ');
    }
    Serial.println();
  }

  // 4) Automatic Light Decision Loop every 2 seconds (2000 ms)
  if (mode == MODE_AUTO && (now - lastControlMs >= CONTROL_INTERVAL_MS)) {
    lastControlMs = now;

    if (!bhOk) bhOk = bh1750Init();
    latestLuxValid = bhOk && bh1750ReadLux(latestLux);
    if (!latestLuxValid) {
      bhOk = false;
      return;
    }

    if (latestLux < luxMin) {
      // Below range (< 250 lx): Open by +5 deg every 2 seconds until 90 deg (horizontal) or back in range
      if (currentAwningDeg < 90 && currentAwningDeg == targetAwningDeg) {
        int nextDeg = min(90, currentAwningDeg + STEP_DEG);
        setAwningTarget(nextDeg);
        Serial.print(F(">> [AUTO] Low light (< "));
        Serial.print(luxMin, 0);
        Serial.print(F(" lx) -> Opening +5 deg to "));
        Serial.print(nextDeg);
        Serial.println(F(" deg"));
      }
    } else if (latestLux > luxMax) {
      // Above range (> 350 lx): Close by -5 deg every 2 seconds until 0 deg (vertical) or back in range
      if (currentAwningDeg > 0 && currentAwningDeg == targetAwningDeg) {
        int nextDeg = max(0, currentAwningDeg - STEP_DEG);
        setAwningTarget(nextDeg);
        Serial.print(F(">> [AUTO] Bright light (> "));
        Serial.print(luxMax, 0);
        Serial.print(F(" lx) -> Closing -5 deg to "));
        Serial.print(nextDeg);
        Serial.println(F(" deg"));
      }
    }
    // Inside [luxMin .. luxMax] (250..350 lx): Hold current angle!
  }
}
