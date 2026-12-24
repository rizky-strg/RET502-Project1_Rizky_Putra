/*
 * ============================================================================
 *  DT-14 Coast Guard ASV — Firmware Utama ESP32 (Motor + IMU GY-25 + 3 LED + UDP)
 * ============================================================================
 *  Mendukung penuh mode Otonom ROS 2 (simulasi <-> robot fisik / Digital Twin)
 *  sekaligus mode pengujian manual lewat Serial Monitor (115200 baud).
 *
 *  WIRING (Sama persis dengan program referensi pengujian):
 *   1) IMU GY-25 (UART2):
 *      VCC -> 3V3 / 5V
 *      GND -> GND
 *      TX  -> GPIO16 (RX2 ESP32)
 *      RX  -> GPIO17 (TX2 ESP32)
 *
 *   2) 3 Lampu LED Indikator:
 *      LED Merah : GPIO18 -> 220 ohm -> (+) LED -> GND   (Nyala saat FINISH / DONE)
 *      LED Hijau : GPIO19 -> 100 ohm -> (+) LED -> GND   (Nyala saat foto balok HIJAU / OBJ_12)
 *      LED Biru  : GPIO23 -> 100 ohm -> (+) LED -> GND   (Nyala saat foto balok BIRU / OBJ_11)
 *
 *   3) Driver Motor L298N + 2 Motor DC (2WD):
 *      GPIO25 -> ENA (PWM motor kiri)   * lepas jumper ENA!
 *      GPIO26 -> IN1
 *      GPIO27 -> IN2
 *      GPIO14 -> ENB (PWM motor kanan)  * lepas jumper ENB!
 *      GPIO32 -> IN3
 *      GPIO33 -> IN4
 *      GND    -> GND L298N (WAJIB common ground)
 *
 *  PROTOKOL UDP (Port default 8888):
 *   - Terima dari ROS 2:
 *       "L0.250 A-0.450\n"    -> Kecepatan linear (m/s) & angular (rad/s)
 *       "LED R0 G1 B0\n"      -> Kontrol 3 LED (Merah, Hijau, Biru: 0=mati, 1=nyala)
 *       "IMU_ZERO\n"          -> Nol-kan yaw GY-25
 *       "IMU_CAL\n"           -> Kalibrasi pitch/roll GY-25 (diam & datar)
 *       "STOP\n"              -> Berhenti darurat & matikan target kecepatan
 *       "PING\n"              -> Balas "PONG\n" (untuk cek koneksi & auto-discover IP)
 *   - Kirim Telemetry ke ROS 2 (25 Hz ke pengirim terakhir / ROS_HOST_IP:8889):
 *       "TEL Y<yaw> P<pitch> R<roll> OK<0|1> L<pwmL> R<pwmR> LED<r><g><b>\n"
 *
 *  Kompatibel dengan ESP32 Arduino Core 2.x maupun 3.x.
 * ============================================================================
 */

#include <WiFi.h>
#include <WiFiUdp.h>

// ============================================================================
//  1. KONFIGURASI WIFI (SESUAIKAN DENGAN ROUTER / HOTSPOT LAPTOP ANDA)
// ============================================================================
const char* WIFI_SSID = "NAMA_WIFI_ANDA";      // ganti dengan nama WiFi Anda
const char* WIFI_PASS = "PASSWORD_WIFI_ANDA";  // ganti dengan password WiFi Anda

// Set true jika ingin IP statis (harus satu subnet dengan router/hotspot).
// Set false untuk DHCP otomatis (IP ESP32 akan tampil di Serial Monitor,
// dan ROS esp32_bridge bisa menemukannya otomatis saat Anda isi ip atau pakai broadcast).
const bool USE_STATIC_IP = false;
IPAddress STATIC_IP(192, 168, 0, 50);
IPAddress GATEWAY_IP(192, 168, 0, 1);
IPAddress SUBNET_MASK(255, 255, 255, 0);

const uint16_t UDP_LISTEN_PORT    = 8888;
const uint16_t UDP_TELEMETRY_PORT = 8889;

// ============================================================================
//  2. KONFIGURASI PIN HARDWARE (JANGAN DIUBAH JIKA WIRING SESUAI REFERENSI)
// ============================================================================
// IMU GY-25 (UART2)
const int IMU_RX = 16;
const int IMU_TX = 17;
HardwareSerial IMU(2);

// 3 LED
const int LED_MERAH = 18;
const int LED_HIJAU = 19;
const int LED_BIRU  = 23;
const int ledPins[3] = { LED_MERAH, LED_HIJAU, LED_BIRU };

// Motor L298N
const int ENA = 25;
const int IN1 = 26;
const int IN2 = 27;
const int ENB = 14;
const int IN3 = 32;
const int IN4 = 33;

// ============================================================================
//  3. PARAMETER KINEMATIKA & MOTOR DT-14 (SESUAI robot_ros.urdf)
// ============================================================================
const int PWM_FREQ = 1000;
const int PWM_RES  = 8;

#if ESP_ARDUINO_VERSION_MAJOR < 3
const int CH_A = 0;
const int CH_B = 1;
#endif

// Dimensi roda DT-14 dari URDF: jarak antar roda = 0.166 m
const float WHEEL_SEPARATION_M = 0.166f;

// Kecepatan roda maksimum fisik robot saat PWM = MAX_PWM (kalibrasi di lantai nyata!)
// Motor TT kuning (3-6V) dengan roda ~6.9 cm pada duty 170 biasanya ~0.40 - 0.50 m/s.
float maxWheelSpeedMps = 0.42f;
float wheelDeadbandMps = 0.008f;

// Batas PWM untuk melindungi motor 3-6V dari LiPo 3S (~11.1V -> ~9V via L298N)
int maxPwm = 135;
int minPwm = 55;         // PWM lembut agar maju & belok pelan terkendali di arena 1.5x1.5m
float trimLeft  = 1.00f; // Koreksi roda kiri (misal 0.95 jika belok kanan)
float trimRight = 1.00f; // Koreksi roda kanan

// Ramp akselerasi halus agar robot tidak menyentak dan arus puncak aman
const int RAMP_STEP = 10;
const unsigned long RAMP_INTERVAL_MS = 10;

// Watchdog keamanan: robot berhenti otomatis jika sinyal ROS berhenti > 500 ms
const unsigned long UDP_TIMEOUT_MS    = 500;
const unsigned long SERIAL_HOLD_MS    = 1500;
const unsigned long TELEMETRY_MS      = 20;   // 50 Hz kirim status + IMU ke ROS (realtime)
const unsigned long PID_INTERVAL_MS   = 20;   // 50 Hz loop PID berbasis GY-25

// ============================================================================
//  3B. PARAMETER PID IMU GY-25 (HEADING HOLD + YAW RATE)
// ============================================================================
bool imuPidEnabled = false;   // Default OFF agar glitch GY-25 tidak mengganggu motor (aktifkan via 'p' / IMU_PID 1 setelah cek 'm')
// Arah tanda Yaw GY-25 (+1 atau -1) agar putar KIRI (CCW / ROS +w) bernilai POSITIF.
// Cek lewat Serial Monitor ('m'): putar robot ke KIRI dengan tangan -> Rate harus POSITIF!
// Jika negatif, ketik 'y' di Serial atau ubah nilai ini menjadi -1.
int imuYawSign = 1;

// Heading-Hold PID (saat w == 0 / jalan lurus agar robot tidak melenceng sendiri)
float kpHeading = 1.60f;
float kiHeading = 0.25f;
float kdHeading = 0.12f;

// Yaw-Rate PID (saat berbelok agar kecepatan sudut w akurat sesuai perintah ROS)
float kpRate = 0.45f;
float kiRate = 0.30f;
float kdRate = 0.02f;

// ============================================================================
//  4. VARIABEL GLOBAL STATE
// ============================================================================
WiFiUDP udp;
IPAddress rosHostIp(255, 255, 255, 255); // otomatis terkunci ke IP laptop saat paket pertama masuk
bool hasRosHost = false;

// IMU & PID state
float imuYaw = 0.0f, imuPitch = 0.0f, imuRoll = 0.0f;
unsigned long lastImuFrameMs = 0;
unsigned long imuFrameCount  = 0;
bool imuHealthy = false;
uint8_t imuBuf[8];
int imuBufIdx = 0;

float prevImuYawForRate = 0.0f;
unsigned long prevRateTimeMs = 0;
bool rateInitialized = false;
float yawRateRps = 0.0f;

float cmdLinearMps = 0.0f, cmdAngularRps = 0.0f;
bool headingHoldActive = false;
float holdYawDeg = 0.0f;
float headingInt = 0.0f;
float rateInt = 0.0f;
float prevRateErr = 0.0f;
unsigned long lastPidMs = 0;

// LED state: [0]=Merah, [1]=Hijau, [2]=Biru
bool ledState[3] = { false, false, false };

// Motor state
int targetL = 0, targetR = 0;
int currentL = 0, currentR = 0;
int serialTestSpeed = 150;
unsigned long lastRampMs = 0;

// Control mode & watchdog
enum ControlSource { SRC_NONE, SRC_UDP, SRC_SERIAL };
ControlSource controlSource = SRC_NONE;
unsigned long lastCmdMs = 0;
unsigned long lastTelemetryMs = 0;
unsigned long lastWifiCheckMs = 0;
bool printImuLive = false;
unsigned long lastImuPrintMs = 0;

// ============================================================================
//  FUNGSI LED
// ============================================================================
void setLed(int idx, bool on) {
  if (idx < 0 || idx > 2) return;
  ledState[idx] = on;
  digitalWrite(ledPins[idx], on ? HIGH : LOW);
}

void setAllLeds(bool r, bool g, bool b) {
  setLed(0, r);
  setLed(1, g);
  setLed(2, b);
}

// ============================================================================
//  FUNGSI HARDWARE MOTOR L298N
// ============================================================================
void pwmSetup() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(ENA, PWM_FREQ, PWM_RES);
  ledcAttach(ENB, PWM_FREQ, PWM_RES);
#else
  ledcSetup(CH_A, PWM_FREQ, PWM_RES);
  ledcSetup(CH_B, PWM_FREQ, PWM_RES);
  ledcAttachPin(ENA, CH_A);
  ledcAttachPin(ENB, CH_B);
#endif
}

void pwmWriteA(int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(ENA, duty);
#else
  ledcWrite(CH_A, duty);
#endif
}

void pwmWriteB(int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(ENB, duty);
#else
  ledcWrite(CH_B, duty);
#endif
}

int mapSpeed(int s, float trim) {
  int mag = abs(s);
  if (mag == 0) return 0;
  mag = constrain(mag, 0, 255);
  int duty = map(mag, 1, 255, minPwm, maxPwm);
  duty = (int)(duty * trim);
  return constrain(duty, 0, maxPwm);
}

void driveMotor(int inA, int inB, bool isLeft, int speed) {
  int duty = mapSpeed(speed, isLeft ? trimLeft : trimRight);
  if (speed > 0) {
    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);
  } else if (speed < 0) {
    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);
  } else {
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
  }
  if (isLeft) pwmWriteA(duty);
  else pwmWriteB(duty);
}

void setMotors(int left, int right) {
  targetL = constrain(left, -255, 255);
  targetR = constrain(right, -255, 255);
}

void stopMotors() {
  cmdLinearMps = 0.0f;
  cmdAngularRps = 0.0f;
  setMotors(0, 0);
}

float wrapDeg(float deg) {
  while (deg > 180.0f)  deg -= 360.0f;
  while (deg < -180.0f) deg += 360.0f;
  return deg;
}

void resetPid() {
  headingHoldActive = false;
  headingInt = 0.0f;
  rateInt = 0.0f;
  prevRateErr = 0.0f;
}

void brakeMotors() {
  targetL = targetR = currentL = currentR = 0;
  digitalWrite(IN1, HIGH); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, HIGH);
  pwmWriteA(maxPwm);
  pwmWriteB(maxPwm);
}

// Konversi perintah ROS Twist (linear v m/s, angular w rad/s) -> motor kiri & kanan
void applyTwistCommand(float linearMps, float angularRps) {
  float vL = linearMps - angularRps * (WHEEL_SEPARATION_M * 0.5f);
  float vR = linearMps + angularRps * (WHEEL_SEPARATION_M * 0.5f);

  // Jaga rasio belokan (curvature) jika salah satu roda melebihi kecepatan maks
  float maxReq = max(fabsf(vL), fabsf(vR));
  if (maxReq > maxWheelSpeedMps && maxReq > 1e-4f) {
    float scale = maxWheelSpeedMps / maxReq;
    vL *= scale;
    vR *= scale;
  }

  auto wheelVelToCmd = [](float vWheel) -> int {
    if (fabsf(vWheel) < wheelDeadbandMps) return 0;
    int cmd = (int)roundf((vWheel / maxWheelSpeedMps) * 255.0f);
    if (cmd == 0) cmd = (vWheel > 0) ? 1 : -1;
    return constrain(cmd, -255, 255);
  };

  setMotors(wheelVelToCmd(vL), wheelVelToCmd(vR));
}

void updateRamp() {
  if (millis() - lastRampMs < RAMP_INTERVAL_MS) return;
  lastRampMs = millis();

  auto stepToward = [](int cur, int tgt) -> int {
    if (cur < tgt) return min(cur + RAMP_STEP, tgt);
    if (cur > tgt) return max(cur - RAMP_STEP, tgt);
    return cur;
  };
  currentL = stepToward(currentL, targetL);
  currentR = stepToward(currentR, targetR);

  driveMotor(IN1, IN2, true,  currentL);
  driveMotor(IN3, IN4, false, currentR);
}

// ============================================================================
//  FUNGSI IMU GY-25 (UART2)
// ============================================================================
void imuCmd(uint8_t cmd) {
  IMU.write(0xA5);
  IMU.write(cmd);
}

bool readIMU() {
  bool gotFrame = false;
  while (IMU.available()) {
    uint8_t b = IMU.read();
    if (imuBufIdx == 0 && b != 0xAA) continue;
    imuBuf[imuBufIdx++] = b;

    if (imuBufIdx == 8) {
      imuBufIdx = 0;
      if (imuBuf[7] != 0x55) continue;

      int16_t y = (int16_t)((imuBuf[1] << 8) | imuBuf[2]);
      int16_t p = (int16_t)((imuBuf[3] << 8) | imuBuf[4]);
      int16_t r = (int16_t)((imuBuf[5] << 8) | imuBuf[6]);
      // GY-25 valid output selalu berada pada [-180.00, +180.00] deg; tolak frame sinkronisasi/baud salah
      if (abs(y) > 18000 || abs(p) > 18000 || abs(r) > 18000) continue;
      imuYaw   = y / 100.0f;
      imuPitch = p / 100.0f;
      imuRoll  = r / 100.0f;

      lastImuFrameMs = millis();
      imuFrameCount++;
      imuHealthy = true;
      gotFrame = true;

      // Hitung kecepatan sudut aktual (rad/s) dari GY-25 dengan low-pass filter
      if (!rateInitialized) {
        prevImuYawForRate = imuYaw;
        prevRateTimeMs = lastImuFrameMs;
        rateInitialized = true;
      } else {
        unsigned long dtMs = lastImuFrameMs - prevRateTimeMs;
        if (dtMs >= 15) {
          float dtSec = dtMs * 0.001f;
          float dDeg = wrapDeg(imuYaw - prevImuYawForRate) * (float)imuYawSign;
          float rawRate = (dDeg * (PI / 180.0f)) / dtSec;
          yawRateRps = 0.45f * yawRateRps + 0.55f * constrain(rawRate, -8.0f, 8.0f);
          prevImuYawForRate = imuYaw;
          prevRateTimeMs = lastImuFrameMs;
        }
      }
    }
  }
  if (imuHealthy && (millis() - lastImuFrameMs > 1000)) {
    imuHealthy = false;
    rateInitialized = false;
    yawRateRps = 0.0f;
    imuCmd(0x52); // coba re-trigger mode otomatis
  }
  return gotFrame;
}

bool tryImuBaud(long baud) {
  IMU.end();
  IMU.begin(baud, SERIAL_8N1, IMU_RX, IMU_TX);
  delay(80);
  while (IMU.available()) IMU.read();
  imuBufIdx = 0;
  imuFrameCount = 0;

  imuCmd(0x52);
  unsigned long t0 = millis();
  while (millis() - t0 < 800) {
    readIMU();
    if (imuFrameCount >= 3) return true;
  }
  return false;
}

void initIMU() {
  Serial.println(F("Mencari IMU GY-25 (RX=16, TX=17)..."));
  delay(600);
  long baudList[] = { 9600, 115200 };
  bool found = false;
  for (long b : baudList) {
    Serial.printf("  Coba baud %ld ... ", b);
    if (tryImuBaud(b)) {
      Serial.println(F("OK!"));
      found = true;
      break;
    }
    Serial.println(F("tidak merespon"));
  }
  if (!found) {
    Serial.println(F("!! GY-25 belum merespon; default ke 9600 & tetap jalan."));
    IMU.end();
    IMU.begin(9600, SERIAL_8N1, IMU_RX, IMU_TX);
    imuCmd(0x52);
  }
}

// ============================================================================
//  FUNGSI WIFI & UDP
// ============================================================================
void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false); // Matikan WiFi sleep agar latensi UDP minimum (<5ms)

  if (USE_STATIC_IP) {
    if (!WiFi.config(STATIC_IP, GATEWAY_IP, SUBNET_MASK)) {
      Serial.println(F("!! Gagal set IP statis, lanjut DHCP"));
    }
  }

  Serial.printf("Menghubungkan ke WiFi '%s' ", WIFI_SSID);
  if (WIFI_PASS && WIFI_PASS[0] != '\0') {
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  } else {
    WiFi.begin(WIFI_SSID);
  }

  unsigned long t0 = millis();
  bool blink = false;
  // Tunggu maks 10 detik saat boot (jika gagal tetap jalan agar Serial test tetap bisa dipakai)
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
    blink = !blink;
    setLed(2, blink); // LED Biru kedip saat connecting WiFi
    delay(250);
    Serial.print('.');
  }
  setLed(2, false);
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print(F("WiFi TERHUBUNG! IP ESP32 = "));
    Serial.println(WiFi.localIP());
    udp.begin(UDP_LISTEN_PORT);
    Serial.printf("UDP Server aktif di port %u\n", UDP_LISTEN_PORT);
    // Kedip hijau 2x tanda WiFi siap
    for (int i = 0; i < 2; i++) {
      setLed(1, true); delay(120); setLed(1, false); delay(120);
    }
  } else {
    Serial.println(F("!! WiFi belum terhubung (bisa tetap tes via Serial Monitor)."));
    udp.begin(UDP_LISTEN_PORT);
  }
}

void processUdpLine(const char* line, IPAddress remoteIp, uint16_t remotePort) {
  if (!line || line[0] == '\0') return;

  rosHostIp = remoteIp;
  hasRosHost = true;

  // 1) Perintah Kecepatan: "L0.250 A-0.450"
  if (line[0] == 'L' && strchr(line, 'A') != nullptr) {
    float lin = 0.0f, ang = 0.0f;
    if (sscanf(line, "L%f A%f", &lin, &ang) == 2) {
      cmdLinearMps = lin;
      cmdAngularRps = ang;
      if (controlSource != SRC_UDP) resetPid();
      controlSource = SRC_UDP;
      lastCmdMs = millis();
    }
    return;
  }

  // 2) Perintah LED: "LED R1 G0 B0"
  if (strncmp(line, "LED", 3) == 0) {
    int r = 0, g = 0, b = 0;
    if (sscanf(line, "LED R%d G%d B%d", &r, &g, &b) == 3 ||
        sscanf(line, "LED %d %d %d", &r, &g, &b) == 3) {
      setAllLeds(r != 0, g != 0, b != 0);
    }
    return;
  }

  // 3) Perintah lain
  if (strncmp(line, "IMU_ZERO", 8) == 0) {
    imuCmd(0x55);
    Serial.println(F("[UDP] IMU Yaw di-nol-kan"));
  } else if (strncmp(line, "IMU_CAL", 7) == 0) {
    imuCmd(0x54);
    Serial.println(F("[UDP] Kalibrasi Pitch/Roll IMU"));
  } else if (strncmp(line, "STOP", 4) == 0) {
    stopMotors();
    controlSource = SRC_NONE;
  } else if (strncmp(line, "IMU_PID", 7) == 0) {
    int en = 0;
    if (sscanf(line, "IMU_PID %d", &en) == 1) {
      imuPidEnabled = (en != 0);
      resetPid();
      Serial.printf(">> [UDP] IMU PID = %s\n", imuPidEnabled ? "ON" : "OFF");
    }
  } else if (strncmp(line, "PWM_LIMIT", 9) == 0) {
    int mn = 0, mx = 0;
    if (sscanf(line, "PWM_LIMIT %d %d", &mn, &mx) == 2) {
      minPwm = constrain(mn, 0, 200);
      maxPwm = constrain(mx, 40, 255);
      Serial.printf(">> [UDP] PWM Limit: min=%d max=%d\n", minPwm, maxPwm);
    }
  } else if (strncmp(line, "PING", 4) == 0) {
    udp.beginPacket(remoteIp, remotePort);
    udp.print("PONG DT14\n");
    udp.endPacket();
  }
}

void handleUDP() {
  if (WiFi.status() != WL_CONNECTED) return;

  int pktSize;
  while ((pktSize = udp.parsePacket()) > 0) {
    char rxBuf[160];
    int len = udp.read(rxBuf, sizeof(rxBuf) - 1);
    if (len <= 0) continue;
    rxBuf[len] = '\0';

    IPAddress remoteIp = udp.remoteIP();
    uint16_t remotePort = udp.remotePort();

    // Pecah per baris jika ada beberapa perintah dalam satu paket UDP
    char* ctx = nullptr;
    char* line = strtok_r(rxBuf, "\r\n", &ctx);
    while (line != nullptr) {
      processUdpLine(line, remoteIp, remotePort);
      line = strtok_r(nullptr, "\r\n", &ctx);
    }
  }
}

void sendTelemetry() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (millis() - lastTelemetryMs < TELEMETRY_MS) return;
  lastTelemetryMs = millis();

  char txBuf[128];
  snprintf(txBuf, sizeof(txBuf),
           "TEL Y%.2f P%.2f R%.2f OK%d L%d R%d LED%d%d%d\n",
           imuYaw, imuPitch, imuRoll, imuHealthy ? 1 : 0,
           currentL, currentR,
           ledState[0] ? 1 : 0, ledState[1] ? 1 : 0, ledState[2] ? 1 : 0);

  IPAddress dst = hasRosHost ? rosHostIp : IPAddress(255, 255, 255, 255);
  udp.beginPacket(dst, UDP_TELEMETRY_PORT);
  udp.print(txBuf);
  udp.endPacket();
}

// ============================================================================
//  LOOP PID KECEPATAN & HEADING BERBASIS GY-25 (50 Hz)
// ============================================================================
void updateMotionPID() {
  unsigned long now = millis();
  if (now - lastPidMs < PID_INTERVAL_MS) return;
  float dt = (now - lastPidMs) * 0.001f;
  if (dt <= 0.001f || dt > 0.25f) dt = 0.02f;
  lastPidMs = now;

  if (controlSource != SRC_UDP) return;

  float wCmd = cmdAngularRps;

  if (imuPidEnabled && imuHealthy) {
    bool moving = (fabsf(cmdLinearMps) > 0.02f || fabsf(cmdAngularRps) > 0.03f);
    if (!moving) {
      resetPid();
    } else if (fabsf(cmdAngularRps) < 0.05f && fabsf(cmdLinearMps) > 0.02f) {
      // Mode 1: HEADING-HOLD PID saat jalan lurus (agar tidak belok sendiri)
      if (!headingHoldActive) {
        holdYawDeg = imuYaw;
        headingInt = 0.0f;
        headingHoldActive = true;
      }
      float yawErrRad = wrapDeg(holdYawDeg - imuYaw) * (PI / 180.0f) * (float)imuYawSign;
      headingInt = constrain(headingInt + yawErrRad * dt, -0.40f, 0.40f);
      float wCorr = kpHeading * yawErrRad + kiHeading * headingInt - kdHeading * yawRateRps;
      wCmd += constrain(wCorr, -1.20f, 1.20f);
    } else {
      // Mode 2: YAW-RATE PID saat berbelok agar putaran sesuai target angular.z ROS
      headingHoldActive = false;
      headingInt = 0.0f;
      float rateErr = cmdAngularRps - yawRateRps;
      rateInt = constrain(rateInt + rateErr * dt, -0.50f, 0.50f);
      float dRate = constrain((rateErr - prevRateErr) / dt, -10.0f, 10.0f);
      prevRateErr = rateErr;
      float wCorr = kpRate * rateErr + kiRate * rateInt + kdRate * dRate;
      wCmd += constrain(wCorr, -1.20f, 1.20f);
    }
  }

  applyTwistCommand(cmdLinearMps, wCmd);
}

// ============================================================================
//  FUNGSI SERIAL MONITOR (TES HARDWARE & KALIBRASI CEPAT)
// ============================================================================
void printHelp() {
  Serial.println(F("\n=== DT-14 COAST GUARD ESP32 - MENU SERIAL ==="));
  Serial.println(F("Motor   : w=maju s=mundur a=belok kiri d=belok kanan q/e=putar x=stop b=rem +/-=speed"));
  Serial.println(F("LED     : r/g/u=toggle Merah/Hijau/Biru  1=semua nyala  0=semua mati"));
  Serial.println(F("IMU/PID : z=nol-kan yaw  c=kalibrasi pitch/roll  m=live IMU  p=toggle PID  y=balik arah yaw"));
  Serial.println(F("Info    : i=cek status WiFi & parameter  h=bantuan"));
  Serial.println(F("Tuning  : min=70 | max=170 | tl=1.00 | tr=1.00 | spd=0.42 | hkp=1.60 | rkp=0.45"));
}

void printStatus() {
  Serial.println(F("\n--- STATUS DT-14 ---"));
  Serial.printf("WiFi   : %s | IP: %s\n",
                WiFi.status() == WL_CONNECTED ? "CONNECTED" : "DISCONNECTED",
                WiFi.localIP().toString().c_str());
  Serial.printf("IMU    : %s | Yaw=%.2f  Pitch=%.2f  Roll=%.2f | Rate=%.2f rad/s (sign=%+d)\n",
                imuHealthy ? "OK" : "NO DATA", imuYaw, imuPitch, imuRoll, yawRateRps, imuYawSign);
  Serial.printf("PID    : %s | Heading(kp=%.2f ki=%.2f kd=%.2f) | Rate(kp=%.2f ki=%.2f kd=%.2f)\n",
                imuPidEnabled ? "ON" : "OFF",
                kpHeading, kiHeading, kdHeading, kpRate, kiRate, kdRate);
  Serial.printf("Motor  : curL=%d curR=%d | minPwm=%d maxPwm=%d maxSpd=%.2f m/s | trimL=%.2f trimR=%.2f\n",
                currentL, currentR, minPwm, maxPwm, maxWheelSpeedMps, trimLeft, trimRight);
  Serial.printf("LED    : R=%d G=%d B=%d\n", ledState[0], ledState[1], ledState[2]);
}

void handleSerial() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  // Cek perintah tuning key=value
  if (line.startsWith("min=")) {
    minPwm = constrain(line.substring(4).toInt(), 0, 200);
    Serial.printf(">> minPwm = %d\n", minPwm);
    return;
  }
  if (line.startsWith("max=")) {
    maxPwm = constrain(line.substring(4).toInt(), 50, 255);
    Serial.printf(">> maxPwm = %d\n", maxPwm);
    return;
  }
  if (line.startsWith("tl=")) {
    trimLeft = constrain(line.substring(3).toFloat(), 0.5f, 1.5f);
    Serial.printf(">> trimLeft = %.2f\n", trimLeft);
    return;
  }
  if (line.startsWith("tr=")) {
    trimRight = constrain(line.substring(3).toFloat(), 0.5f, 1.5f);
    Serial.printf(">> trimRight = %.2f\n", trimRight);
    return;
  }
  if (line.startsWith("spd=")) {
    maxWheelSpeedMps = constrain(line.substring(4).toFloat(), 0.1f, 1.5f);
    Serial.printf(">> maxWheelSpeedMps = %.2f m/s\n", maxWheelSpeedMps);
    return;
  }
  if (line.startsWith("hkp=")) {
    kpHeading = constrain(line.substring(4).toFloat(), 0.0f, 6.0f);
    Serial.printf(">> kpHeading = %.2f\n", kpHeading);
    return;
  }
  if (line.startsWith("rkp=")) {
    kpRate = constrain(line.substring(4).toFloat(), 0.0f, 4.0f);
    Serial.printf(">> kpRate = %.2f\n", kpRate);
    return;
  }

  // Perintah 1 karakter
  char c = line.charAt(0);
  switch (c) {
    case 'w': setMotors(serialTestSpeed, serialTestSpeed);       controlSource = SRC_SERIAL; lastCmdMs = millis(); break;
    case 's': setMotors(-serialTestSpeed, -serialTestSpeed);     controlSource = SRC_SERIAL; lastCmdMs = millis(); break;
    case 'a': setMotors(serialTestSpeed / 3, serialTestSpeed);   controlSource = SRC_SERIAL; lastCmdMs = millis(); break;
    case 'd': setMotors(serialTestSpeed, serialTestSpeed / 3);   controlSource = SRC_SERIAL; lastCmdMs = millis(); break;
    case 'q': setMotors(-serialTestSpeed, serialTestSpeed);      controlSource = SRC_SERIAL; lastCmdMs = millis(); break;
    case 'e': setMotors(serialTestSpeed, -serialTestSpeed);      controlSource = SRC_SERIAL; lastCmdMs = millis(); break;
    case 'x': stopMotors();                                      controlSource = SRC_NONE;   break;
    case 'b': brakeMotors();                                     controlSource = SRC_NONE;   break;
    case '+': serialTestSpeed = min(serialTestSpeed + 20, 255);  Serial.printf("Speed=%d\n", serialTestSpeed); break;
    case '-': serialTestSpeed = max(serialTestSpeed - 20, 0);    Serial.printf("Speed=%d\n", serialTestSpeed); break;
    case 'r': setLed(0, !ledState[0]); break;
    case 'g': setLed(1, !ledState[1]); break;
    case 'v': // alias aman jika 'b' dipakai brake
    case 'u': setLed(2, !ledState[2]); break;
    case '1': setAllLeds(true, true, true); break;
    case '0': setAllLeds(false, false, false); break;
    case 'z': imuCmd(0x55); Serial.println(F(">> Yaw di-nol-kan")); break;
    case 'c':
      Serial.println(F(">> Kalibrasi pitch/roll GY-25... diam & datar!"));
      imuCmd(0x54);
      delay(2000);
      imuCmd(0x52);
      Serial.println(F(">> Kalibrasi selesai."));
      break;
    case 'm': printImuLive = !printImuLive; break;
    case 'p':
      imuPidEnabled = !imuPidEnabled;
      resetPid();
      Serial.printf(">> IMU PID = %s\n", imuPidEnabled ? "ON" : "OFF");
      break;
    case 'y':
      imuYawSign = -imuYawSign;
      resetPid();
      Serial.printf(">> imuYawSign = %+d (putar robot ke KIRI -> Rate harus POSITIF)\n", imuYawSign);
      break;
    case 'i': printStatus(); break;
    case 'h': printHelp(); break;
    default:
      Serial.println(F("Perintah tidak dikenal. Ketik 'h' untuk bantuan."));
      break;
  }
}

// ============================================================================
//  SETUP & LOOP UTAMA
// ============================================================================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  delay(300);
  Serial.println(F("\n=== BOOT DT-14 COAST GUARD ESP32 ==="));

  // 1. Setup LED & Tes nyala berurutan
  for (int i = 0; i < 3; i++) {
    pinMode(ledPins[i], OUTPUT);
    digitalWrite(ledPins[i], LOW);
  }
  for (int i = 0; i < 3; i++) {
    setLed(i, true); delay(200); setLed(i, false);
  }

  // 2. Setup Motor L298N
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pwmSetup();
  stopMotors();
  driveMotor(IN1, IN2, true,  0);
  driveMotor(IN3, IN4, false, 0);

  // 3. Setup IMU GY-25
  initIMU();

  // 4. Setup WiFi + UDP
  connectWiFi();

  printStatus();
  printHelp();
}

void loop() {
  readIMU();
  handleUDP();
  handleSerial();

  // Watchdog keamanan: hentikan motor jika perintah tidak diperbarui
  if (controlSource == SRC_UDP && (millis() - lastCmdMs > UDP_TIMEOUT_MS)) {
    stopMotors();
    resetPid();
    controlSource = SRC_NONE;
  } else if (controlSource == SRC_SERIAL && (millis() - lastCmdMs > SERIAL_HOLD_MS)) {
    stopMotors();
    controlSource = SRC_NONE;
  }

  updateMotionPID();
  updateRamp();
  sendTelemetry();

  // Reconnect WiFi otomatis jika putus (non-blocking)
  if (millis() - lastWifiCheckMs > 5000) {
    lastWifiCheckMs = millis();
    if (WiFi.status() != WL_CONNECTED) {
      WiFi.reconnect();
    }
  }

  if (printImuLive && (millis() - lastImuPrintMs >= 150)) {
    lastImuPrintMs = millis();
    Serial.printf("IMU -> Yaw:%7.2f  Pitch:%7.2f  Roll:%7.2f  Rate:%+5.2f rad/s (sign=%+d) | OK=%d\n",
                  imuYaw, imuPitch, imuRoll, yawRateRps, imuYawSign, imuHealthy ? 1 : 0);
  }
}
