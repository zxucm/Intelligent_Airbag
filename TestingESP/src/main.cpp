#include <Arduino.h>
#include <Wire.h>

// TC1508A pump driver (INA/INB)
#define PUMP_INA 1
#define PUMP_INB 2

// Solenoid valve driver (INC/IND) on TXD0/RXD0 pins
#define VALVE_INC 43
#define VALVE_IND 44

// Common-anode RGB (LOW=on)
#define RGB_R 39
#define RGB_G 41
#define RGB_B 40

// Pressure sensor analog pin (ADC). Ensure input is <= 3.3V.
#define QIYA_PIN 14
// Button control pin (GPIO17)
#define BUTTON_PIN 17
// Upper MPU6050 (SCL=5, SDA=4, INT=6)
#define MPU_UP_SCL 5
#define MPU_UP_SDA 4

// Lower MPU6050 (SCL=15, SDA=16, INT=7)
#define MPU_DN_SCL 12
#define MPU_DN_SDA 13

// ADC reference in mV
const float VCC_MV = 3270.0f;
const float Voltage_0 = 110.0f;   // mV, zero point
const float Voltage_40 = 3270.0f; // mV, full scale
const float PRESSURE_FS_PA = 78000.0f;

const uint32_t SAMPLE_INTERVAL_MS = 100; // 10 Hz
const float HYSTERESIS_PA = 300.0f;

TwoWire i2cUp(0);
TwoWire i2cDn(1);
const uint8_t MPU_ADDR = 0x68;

struct MpuReading {
  float ax_g;
  float ay_g;
  float az_g;
  float gx_dps;
  float gy_dps;
  float gz_dps;
  bool ok;
};

int levelIndex = 0; // 0..3
bool pumpOn = false;
bool valveOpen = false;
bool rgbR = false;
bool rgbG = false;
bool rgbB = false;
uint32_t lastSampleMs = 0;

// Button control state
uint32_t buttonPressStartMs = 0;
bool buttonPressed = false;
bool autoMode = false; // Auto mode state
uint32_t autoModeFlashMs = 0;
uint32_t valveOpenStartMs = 0;
bool valveOpenTimed = false;

void setPump(bool on) {
  pumpOn = on;
  digitalWrite(PUMP_INA, on ? HIGH : LOW);
  digitalWrite(PUMP_INB, LOW);
}

void setValve(bool open) {
  valveOpen = open;
  digitalWrite(VALVE_INC, open ? HIGH : LOW);
  digitalWrite(VALVE_IND, LOW);
}

void setRgb(bool rOn, bool gOn, bool bOn) {
  rgbR = rOn;
  rgbG = gOn;
  rgbB = bOn;
  digitalWrite(RGB_R, rOn ? LOW : HIGH);
  digitalWrite(RGB_G, gOn ? LOW : HIGH);
  digitalWrite(RGB_B, bOn ? LOW : HIGH);
}

// Set RGB color based on level
// Level 0: Green, 1: Yellow, 2: Red, 3: Blue
void setRgbByLevel(int level) {
  switch(level) {
    case 0: // No
      setRgb(false, false, false);
      break;
    case 1: // green
      setRgb(false, true, false);
      break;
    case 2: // yellow
      setRgb(true, true, false);
      break;
    case 3: // Red
      setRgb(true, false, false);
      break;
    default:
      setRgb(false, false, false);
      break;
  }
}

void i2cWriteByte(TwoWire& wire, uint8_t addr, uint8_t reg, uint8_t value) {
  wire.beginTransmission(addr);
  wire.write(reg);
  wire.write(value);
  wire.endTransmission(true);
}

bool i2cReadBytes(TwoWire& wire, uint8_t addr, uint8_t reg, uint8_t* buf, size_t len) {
  wire.beginTransmission(addr);
  wire.write(reg);
  if (wire.endTransmission(false) != 0) {
    return false;
  }
  size_t read = wire.requestFrom((int)addr, (int)len, (int)true);
  if (read != len) {
    return false;
  }
  for (size_t i = 0; i < len; ++i) {
    buf[i] = wire.read();
  }
  return true;
}

bool initMpu(TwoWire& wire) {
  i2cWriteByte(wire, MPU_ADDR, 0x6B, 0x00); // wake up
  delay(10);
  uint8_t who = 0;
  if (!i2cReadBytes(wire, MPU_ADDR, 0x75, &who, 1)) {
    return false;
  }
  return (who == 0x68 || who == 0x69);
}

MpuReading readMpu(TwoWire& wire) {
  uint8_t raw[14] = {0};
  MpuReading out{};
  if (!i2cReadBytes(wire, MPU_ADDR, 0x3B, raw, sizeof(raw))) {
    out.ok = false;
    return out;
  }

  int16_t ax = (raw[0] << 8) | raw[1];
  int16_t ay = (raw[2] << 8) | raw[3];
  int16_t az = (raw[4] << 8) | raw[5];
  int16_t gx = (raw[8] << 8) | raw[9];
  int16_t gy = (raw[10] << 8) | raw[11];
  int16_t gz = (raw[12] << 8) | raw[13];

  out.ax_g = ax / 16384.0f;
  out.ay_g = ay / 16384.0f;
  out.az_g = az / 16384.0f;
  out.gx_dps = gx / 131.0f;
  out.gy_dps = gy / 131.0f;
  out.gz_dps = gz / 131.0f;
  out.ok = true;
  return out;
}

float readPressurePa() {
  int adc = analogRead(QIYA_PIN);
  float mv = adc * (VCC_MV / 4095.0f);
  float pressure = 6 * (mv - Voltage_0) * (PRESSURE_FS_PA / (Voltage_40 - Voltage_0));
 

  return pressure;
}

float currentSetpointPa() {
  if (autoMode) {
    return PRESSURE_FS_PA * 0.50f; // Auto mode: 50%
  }
  if (levelIndex == 0) {
    return 0.0f;
  }
  if (levelIndex == 1) {
    return PRESSURE_FS_PA * 0.33f;
  }
  if (levelIndex == 2) {
    return PRESSURE_FS_PA * 0.66f;
  }
  return PRESSURE_FS_PA; // levelIndex == 3
}

void applyClosedLoop(float pressurePa) {
  if (levelIndex == 0 && !autoMode) {
    if (pumpOn) {
      setPump(false);
    }
    return;
  }
  float setpoint = currentSetpointPa();
  if (pressurePa < setpoint - HYSTERESIS_PA) {
    if (!pumpOn) {
      setPump(true);
    }
  } else if (pressurePa > setpoint + HYSTERESIS_PA) {
    if (pumpOn) {
      setPump(false);
    }
  }
}

void handleButtonPress() {
  bool currentButtonState = digitalRead(BUTTON_PIN) == LOW; // Button pressed = LOW
  
  if (currentButtonState && !buttonPressed) {
    // Button just pressed
    buttonPressed = true;
    buttonPressStartMs = millis();
  } else if (!currentButtonState && buttonPressed) {
    // Button just released - check duration
    uint32_t pressDuration = millis() - buttonPressStartMs;
    buttonPressed = false;
    
    if (pressDuration >= 1000) {
      // Long press 1s: toggle auto mode
      autoMode = !autoMode;
      autoModeFlashMs = millis();
      if (!autoMode) {
        setRgbByLevel(levelIndex);
      }
    } else {
      // Short press: switch to next level (0-3 cycle)
      levelIndex = (levelIndex + 1) % 4;
      autoMode = false; // exit auto mode on manual level change
      setRgbByLevel(levelIndex);
      // Open valve for 2.5 seconds when switching level
      setValve(false);
      valveOpenTimed = true;
      valveOpenStartMs = millis();
    }
  }
}

void handleValveTimer() {
  if (valveOpenTimed) {
    uint32_t elapsed = millis() - valveOpenStartMs;
    if (elapsed >= 2500) {
      setValve(true);
      valveOpenTimed = false;
    }
  }
}

void handleAutoModeFlash() {
  if (autoMode) {
    uint32_t elapsed = millis() - autoModeFlashMs;
    // Toggle every 0.5s (500ms on, 500ms off) for 50% duty cycle
    bool flashOn = ((elapsed / 500) % 2) == 0;
    if (flashOn) {
      setRgb(false, false, true); // Blue on
    } else {
      setRgb(false, false, false); // Blue off
    }
  }
}

void printHelp() {
  Serial.println("Commands:");
  Serial.println("  LEVEL <0|1|2|3>  (0=off, 1=33%, 2=66%, 3=100%)");
  Serial.println("  VALVE <0|1>    (0=close, 1=open)");
  Serial.println("  RGB <r g b>    (0|1 each, common anode)");
  Serial.println("  AUTOMODE <0|1> (0=off, 1=on)");
  Serial.println("  STATUS");
  Serial.println("  HELP");
}

void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) {
    return;
  }

  if (line.equalsIgnoreCase("HELP")) {
    printHelp();
    return;
  }

  if (line.equalsIgnoreCase("STATUS")) {
    Serial.printf(
        "OK STATUS LEVEL=%d PUMP=%d VALVE=%d RGB=%d%d%d AUTOMODE=%d\n",
        levelIndex,
        pumpOn ? 1 : 0,
        valveOpen ? 1 : 0,
        rgbR ? 1 : 0,
        rgbG ? 1 : 0,
        rgbB ? 1 : 0,
        autoMode ? 1 : 0);
    return;
  }

  if (line.startsWith("LEVEL ") || line.startsWith("level ")) {
    int level = 0;
    int count = sscanf(line.c_str(), "%*s %d", &level);
    if (count != 1 || level < 0 || level > 3) {
      Serial.println("ERR LEVEL must be 0..3");
      return;
    }
    levelIndex = level;
    autoMode = false; // Exit auto mode when setting level manually
    setRgbByLevel(levelIndex);
    if (levelIndex == 0) {
      setPump(false);
    }
    Serial.printf("OK LEVEL=%d\n", levelIndex);
    return;
  }

  if (line.startsWith("AUTOMODE ") || line.startsWith("automode ")) {
    int mode = 0;
    int count = sscanf(line.c_str(), "%*s %d", &mode);
    if (count != 1 || (mode != 0 && mode != 1)) {
      Serial.println("ERR AUTOMODE must be 0 or 1");
      return;
    }
    autoMode = (mode == 1);
    autoModeFlashMs = millis();
    if (!autoMode) {
      setRgbByLevel(levelIndex);
    }
    Serial.printf("OK AUTOMODE=%d\n", autoMode ? 1 : 0);
    return;
  }

  if (line.startsWith("VALVE ") || line.startsWith("valve ")) {
    int open = 0;
    int count = sscanf(line.c_str(), "%*s %d", &open);
    if (count != 1 || (open != 0 && open != 1)) {
      Serial.println("ERR VALVE must be 0 or 1");
      return;
    }
    setValve(open == 1);
    Serial.printf("OK VALVE=%d\n", valveOpen ? 1 : 0);
    return;
  }

  if (line.startsWith("RGB ") || line.startsWith("rgb ")) {
    int r = 0;
    int g = 0;
    int b = 0;
    int count = sscanf(line.c_str(), "%*s %d %d %d", &r, &g, &b);
    if (count != 3 || (r < 0 || r > 1) || (g < 0 || g > 1) || (b < 0 || b > 1)) {
      Serial.println("ERR RGB must be: RGB <0|1> <0|1> <0|1>");
      return;
    }
    setRgb(r == 1, g == 1, b == 1);
    Serial.printf("OK RGB=%d%d%d\n", rgbR ? 1 : 0, rgbG ? 1 : 0, rgbB ? 1 : 0);
    return;
  }

  Serial.println("ERR Unknown command. Type HELP");
}

void setup() {
  Serial.begin(115200);

  pinMode(PUMP_INA, OUTPUT);
  pinMode(PUMP_INB, OUTPUT);
  pinMode(VALVE_INC, OUTPUT);
  pinMode(VALVE_IND, OUTPUT);
  pinMode(RGB_R, OUTPUT);
  pinMode(RGB_G, OUTPUT);
  pinMode(RGB_B, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  setPump(false);
  setValve(false);
  setRgbByLevel(levelIndex); // Set initial color based on level 0 (white)

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  i2cUp.begin(MPU_UP_SDA, MPU_UP_SCL, 100000);
  i2cDn.begin(MPU_DN_SDA, MPU_DN_SCL, 100000);

  bool upOk = initMpu(i2cUp);
  bool dnOk = initMpu(i2cDn);

  Serial.println();
  Serial.println("ESP32S3 pump + valve + RGB + pressure + dual MPU6050 ready");
  Serial.printf("MPU up: %s, MPU down: %s\n", upOk ? "OK" : "FAIL", dnOk ? "OK" : "FAIL");
  printHelp();
}

void loop() {
  // Handle button press and control logic every loop
  handleButtonPress();
  handleAutoModeFlash();
  handleValveTimer();
  
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    handleCommand(line);
  }

  uint32_t now = millis();
  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    lastSampleMs = now;

    float pressurePa = readPressurePa();
    applyClosedLoop(pressurePa);

    MpuReading up = readMpu(i2cUp);
    MpuReading dn = readMpu(i2cDn);

    Serial.printf(
      "DATA,pressure_kpa=%.3f,set_kpa=%.3f,level=%d,pump=%d,valve=%d,automode=%d,rgb_r=%d,rgb_g=%d,rgb_b=%d,"
        "up_ax=%.3f,up_ay=%.3f,up_az=%.3f,up_gx=%.3f,up_gy=%.3f,up_gz=%.3f,"
        "dn_ax=%.3f,dn_ay=%.3f,dn_az=%.3f,dn_gx=%.3f,dn_gy=%.3f,dn_gz=%.3f\n",
        pressurePa / 1000.0f,
        currentSetpointPa() / 1000.0f,
        levelIndex,
        pumpOn ? 1 : 0,
      valveOpen ? 1 : 0,
      autoMode ? 1 : 0,
      rgbR ? 1 : 0,
      rgbG ? 1 : 0,
      rgbB ? 1 : 0,
        up.ok ? up.ax_g : 0.0f,
        up.ok ? up.ay_g : 0.0f,
        up.ok ? up.az_g : 0.0f,
        up.ok ? up.gx_dps : 0.0f,
        up.ok ? up.gy_dps : 0.0f,
        up.ok ? up.gz_dps : 0.0f,
        dn.ok ? dn.ax_g : 0.0f,
        dn.ok ? dn.ay_g : 0.0f,
        dn.ok ? dn.az_g : 0.0f,
        dn.ok ? dn.gx_dps : 0.0f,
        dn.ok ? dn.gy_dps : 0.0f,
        dn.ok ? dn.gz_dps : 0.0f);
  }
}