//  ESP32 WiFi Quadcopter – LiteWing Compatible
//  ✅ Compatible with ESP32 Arduino Core v3.x (2024+)
//  Motors : 8520 Coreless via MOSFET (IRLZ44N / AO3400)
//  Control: LiteWing App over WiFi (UDP port 2390)

#include <WiFi.h>
#include <WiFiUdp.h>

// -----------------------------------------------------------
// Optional MPU-6050 — set to 1 to enable
// -----------------------------------------------------------
#define USE_MPU6050  0

#if USE_MPU6050
  #include <Wire.h>
  #include <MPU6050_light.h>
  MPU6050 mpu(Wire);
#endif

// ============================================================
//  WiFi Access Point credentials
// ============================================================
const char* AP_SSID     = "ESP32_Drone";
const char* AP_PASSWORD = "12345678";

// ============================================================
//  Motor GPIO pins
// ============================================================
#define MOTOR_FL  13   // M1 – Front Left  (CCW)
#define MOTOR_FR  12   // M2 – Front Right (CW)
#define MOTOR_BL  27   // M3 – Back Left   (CW)
#define MOTOR_BR  26   // M4 – Back Right  (CCW)

// ============================================================
//  PWM configuration  (v3.x API — no channels needed)
// ============================================================
#define PWM_FREQ        5000
#define PWM_RESOLUTION  8      // 8-bit → 0–255

// ============================================================
//  Safety thresholds
// ============================================================
#define THROTTLE_MAX   200
#define SIGNAL_TIMEOUT 500     // ms

// ============================================================
//  UDP
// ============================================================
WiFiUDP udp;
const uint16_t UDP_PORT = 2390;
char packetBuf[64];

// ============================================================
//  Flight variables
// ============================================================
volatile int throttle = 0;
volatile int yaw      = 127;
volatile int pitch    = 127;
volatile int roll     = 127;

unsigned long lastPacketTime = 0;
bool armed = false;

// ============================================================
//  Motor write helper  (v3.x: ledcWrite takes PIN, not channel)
// ============================================================
void setMotor(uint8_t pin, int value) {
  value = constrain(value, 0, THROTTLE_MAX);
  ledcWrite(pin, value);
}

void killMotors() {
  ledcWrite(MOTOR_FL, 0);
  ledcWrite(MOTOR_FR, 0);
  ledcWrite(MOTOR_BL, 0);
  ledcWrite(MOTOR_BR, 0);
}

// ============================================================
//  Quadcopter mixer
//
//        FRONT
//     M1(CCW)  M2(CW)
//     M3(CW)   M4(CCW)
//        BACK
// ============================================================
void mixAndApply() {
  int p = pitch - 127;
  int r = roll  - 127;
  int y = yaw   - 127;

  const float MIX = 0.4f;

  int fl = throttle + (int)(MIX * (-p - r - y));
  int fr = throttle + (int)(MIX * (-p + r + y));
  int bl = throttle + (int)(MIX * ( p - r + y));
  int br = throttle + (int)(MIX * ( p + r - y));

  setMotor(MOTOR_FL, fl);
  setMotor(MOTOR_FR, fr);
  setMotor(MOTOR_BL, bl);
  setMotor(MOTOR_BR, br);
}

// ============================================================
//  Parse LiteWing packet: "throttle,yaw,pitch,roll"
// ============================================================
bool parsePacket(const char* buf) {
  int t, y, p, r;
  if (sscanf(buf, "%d,%d,%d,%d", &t, &y, &p, &r) == 4) {
    throttle = constrain(t, 0, 255);
    yaw      = constrain(y, 0, 255);
    pitch    = constrain(p, 0, 255);
    roll     = constrain(r, 0, 255);
    return true;
  }
  if (sscanf(buf, "%d %d %d %d", &t, &y, &p, &r) == 4) {
    throttle = constrain(t, 0, 255);
    yaw      = constrain(y, 0, 255);
    pitch    = constrain(p, 0, 255);
    roll     = constrain(r, 0, 255);
    return true;
  }
  return false;
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== ESP32 Drone Boot (Core v3.x) ===");

  // ── PWM setup (v3.x API) ──────────────────────────────────
  // ledcAttach(pin, frequency, resolution) — replaces ledcSetup + ledcAttachPin
  ledcAttach(MOTOR_FL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(MOTOR_FR, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(MOTOR_BL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(MOTOR_BR, PWM_FREQ, PWM_RESOLUTION);

  killMotors();
  Serial.println("[PWM] Motor channels ready");

  // ── WiFi Access Point ─────────────────────────────────────
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.print("[WiFi] AP IP: ");
  Serial.println(WiFi.softAPIP());

  // ── UDP Server ────────────────────────────────────────────
  udp.begin(UDP_PORT);
  Serial.print("[UDP] Listening on port ");
  Serial.println(UDP_PORT);

  // ── Optional MPU-6050 ─────────────────────────────────────
#if USE_MPU6050
  Wire.begin();
  byte status = mpu.begin();
  if (status != 0) {
    Serial.println("[MPU] ERROR – check wiring!");
  } else {
    Serial.println("[MPU] Calibrating... keep drone flat");
    delay(1000);
    mpu.calcOffsets();
    Serial.println("[MPU] Done");
  }
#endif

  lastPacketTime = millis();
  Serial.println("[BOOT] Ready – waiting for LiteWing...");
}

// ============================================================
//  LOOP
// ============================================================
void loop() {

  // ── Receive UDP packet ────────────────────────────────────
  int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    int len = udp.read(packetBuf, sizeof(packetBuf) - 1);
    if (len > 0) {
      packetBuf[len] = '\0';
      if (parsePacket(packetBuf)) {
        lastPacketTime = millis();
        if (!armed) {
          armed = true;
          Serial.println("[ARMED]");
        }
        Serial.printf("[RX] T=%3d  Y=%3d  P=%3d  R=%3d\n",
                      throttle, yaw, pitch, roll);
      }
    }
  }

  // ── Failsafe ──────────────────────────────────────────────
  if (armed && (millis() - lastPacketTime > SIGNAL_TIMEOUT)) {
    killMotors();
    throttle = 0;
    armed    = false;
    Serial.println("[FAILSAFE] Signal lost – motors killed!");
    return;
  }

  // ── Apply mix ─────────────────────────────────────────────
  if (armed && throttle > 5) {
#if USE_MPU6050
    mpu.update();
    // Add PID corrections here using mpu.getAngleX() / getAngleY()
#endif
    mixAndApply();
  } else {
    killMotors();
  }

  delay(10);
}

//  END OF FILE
