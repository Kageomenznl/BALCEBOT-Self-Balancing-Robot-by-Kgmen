/*
 * BALCEBOT_V3 - Self-Balancing PID + WiFi PID API + Auto-Save NVS
 * ESP32 38-pin + MPU6050 (Complementary Filter) + TB6612FNG (STBY -> 3.3V/HIGH)
 * Pin: SDA=21, SCL=22, Motor A (26,27,25), Motor B (32,33,14)
 *
 * PID can be tuned over WiFi at http://balcebot.local using the local dashboard.
 * Serial Monitor (115200, set Line ending ke "Newline" atau "Both NL & CR"):
 *   Input langsung (auto-save):
 *     P = 18.5     -> set kp = 18.5
 *     I = 2.0      -> set ki = 2.0 (reset integral_err)
 *     D = 1.35     -> set kd = 1.35
 *     TGT = -1.0   -> set TARGET_DEG = -1.0 (boleh juga T = -1.0)
 *
 *   Tombol cepat:
 *     + / - : geser TARGET_DEG +-0.5 deg (auto-save)
 *     0     : reset TARGET_DEG ke 0.0 deg (auto-save)
 *     r     : reset filter sudut & integral
 *     s     : simpan paksa + cetak offset + target + PID + info WiFi
 *     w     : cek ulang / reconnect WiFi
 *     x     : hapus simpanan NVS & balik ke nilai default
 */

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Wire.h>
#include <math.h>
#include <MOTOR_TB6612FNG.h>
#include <MPU6050.h>
#include "wifi_secrets.h"

// --- Konfigurasi WiFi ---
// Buat wifi_secrets.h dari wifi_secrets.example.h dan isi kredensial hotspot.
const char*    WIFI_SSID           = BALCEBOT_WIFI_SSID;
const char*    WIFI_PASSWORD       = BALCEBOT_WIFI_PASSWORD;
const uint32_t WIFI_TIMEOUT_MS     = 15000;
const bool     WAJIB_WIFI_JALAN    = true;

// --- Pin ---
const int PIN_SDA = 21;
const int PIN_SCL = 22;

const int PIN_MOTOR_A1 = 26, PIN_MOTOR_A2 = 27, PIN_PWM_A = 25; // Kiri
const int PIN_MOTOR_B1 = 32, PIN_MOTOR_B2 = 33, PIN_PWM_B = 14; // Kanan
const int PIN_LED = 2;

// --- Arah & Batas Aman ---
const bool  PAKAI_PITCH       = true;
const bool  BALIK_SUDUT       = false;
const bool  BALIK_GYRO        = false;
const bool  BALIK_MOTOR_KIRI  = true;
const bool  BALIK_MOTOR_KANAN = false;

const float DEADBAND_DEG      = 1.2f;
const float BATAS_JATUH_DEG   = 40.0f;
const float PULIH_DEG         = 15.0f;
const float DEADZONE_PWM      = 45.0f;
const float MAX_PWM_AMAN      = 190.0f;

// --- Default PID & Target (dipakai jika NVS kosong) ---
const float DEFAULT_TARGET_DEG = 0.0f;
const float DEFAULT_KP         = 14.0f;
const float DEFAULT_KI         = 2.5f;
const float DEFAULT_KD         = 1.05f;

float       TARGET_DEG        = DEFAULT_TARGET_DEG;
float       kp              = DEFAULT_KP;
float       ki              = DEFAULT_KI;
float       kd              = DEFAULT_KD;
float       integral_err    = 0.0f;
const float BATAS_INTEGRAL  = 1.0f;

// --- NVS Auto-Save ---
Preferences prefs;
bool     pending_save_pid    = false;
uint32_t last_pid_edit_ms    = 0;
const uint32_t SAVE_DELAY_MS = 1500; // Simpan 1.5 detik setelah edit terakhir

// --- Buffer Input Serial Baris ---
String serial_line = "";

// --- WiFi PID API ---
WebServer webServer(80);
portMUX_TYPE pid_config_mux = portMUX_INITIALIZER_UNLOCKED;
QueueHandle_t pid_update_queue = nullptr;

struct PidConfig {
  float kp;
  float ki;
  float kd;
  float target;
};

// --- Objek & State IMU ---
TB6612FNGmotors motor(-1,
                      PIN_MOTOR_A1, PIN_MOTOR_A2, PIN_PWM_A,
                      PIN_MOTOR_B1, PIN_MOTOR_B2, PIN_PWM_B,
                      20000, 8);

MPU6050 mpu;

bool     imu_siap       = false;
float    acc_offset_deg = 0.0f;
float    gyro_bias_dps  = 0.0f;
float    sudut_comp     = 0.0f;
float    gyro_filter    = 0.0f;
bool     jatuh          = true;
uint32_t last_imu_us    = 0;

void muatKonfigurasiNVS() {
  prefs.begin("balcebot", true); // read-only
  TARGET_DEG = prefs.getFloat("target", DEFAULT_TARGET_DEG);
  kp         = prefs.getFloat("kp",     DEFAULT_KP);
  ki         = prefs.getFloat("ki",     DEFAULT_KI);
  kd         = prefs.getFloat("kd",     DEFAULT_KD);
  prefs.end();

  Serial.printf("[NVS] Dimuat -> TGT:%.2f | Kp:%.2f | Ki:%.2f | Kd:%.2f\n",
                TARGET_DEG, kp, ki, kd);
}

void simpanKonfigurasiNVS() {
  prefs.begin("balcebot", false); // read-write
  prefs.putFloat("target", TARGET_DEG);
  prefs.putFloat("kp",     kp);
  prefs.putFloat("ki",     ki);
  prefs.putFloat("kd",     kd);
  prefs.end();

  pending_save_pid = false;
  Serial.printf("[NVS] Tersimpan -> TGT:%.2f | Kp:%.2f | Ki:%.2f | Kd:%.2f\n",
                TARGET_DEG, kp, ki, kd);
}

void hapusKonfigurasiNVS() {
  prefs.begin("balcebot", false);
  prefs.clear();
  prefs.end();

  TARGET_DEG       = DEFAULT_TARGET_DEG;
  kp               = DEFAULT_KP;
  ki               = DEFAULT_KI;
  kd               = DEFAULT_KD;
  integral_err     = 0.0f;
  pending_save_pid = false;

  Serial.printf("[NVS] Dihapus, balik ke default -> TGT:%.2f | Kp:%.2f | Ki:%.2f | Kd:%.2f\n",
                TARGET_DEG, kp, ki, kd);
}

void tandaiEditPID() {
  pending_save_pid = true;
  last_pid_edit_ms = millis();
}

void prosesAutoSaveNVS() {
  if (pending_save_pid && (millis() - last_pid_edit_ms >= SAVE_DELAY_MS)) {
    simpanKonfigurasiNVS();
  }
}

bool hubungkanWiFiAwal(bool is_retry = false) {
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);

  while (true) {
    Serial.printf("\n[WIFI] Menghubungkan ke \"%s\"...\n", WIFI_SSID);

    if (is_retry) {
      WiFi.disconnect(true, false);
      delay(300);
      WiFi.mode(WIFI_OFF);
      delay(300);
    }

    WiFi.mode(WIFI_STA);
    delay(200);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    uint32_t mulai    = millis();
    uint32_t last_dot = 0;
    bool led_state    = false;

    while (WiFi.status() != WL_CONNECTED) {
      if (millis() - last_dot >= 500) {
        last_dot = millis();
        led_state = !led_state;
        digitalWrite(PIN_LED, led_state ? HIGH : LOW);
        Serial.print(".");
      }

      if (millis() - mulai >= WIFI_TIMEOUT_MS) {
        Serial.printf("\n[WIFI] Timeout koneksi (status=%d).\n", (int)WiFi.status());
        digitalWrite(PIN_LED, LOW);

        if (!WAJIB_WIFI_JALAN) {
          Serial.println("[WIFI] Melanjutkan dalam mode OFFLINE.");
          return false;
        }

        Serial.println("[WIFI] Jeda 2 detik sebelum coba ulang...");
        delay(2000);
        is_retry = true;
        break;
      }
      delay(50);
    }

    if (WiFi.status() == WL_CONNECTED) {
      digitalWrite(PIN_LED, HIGH);
      Serial.println("\n[WIFI] TERHUBUNG!");
      Serial.printf("[WIFI] SSID : %s\n", WiFi.SSID().c_str());
      Serial.printf("[WIFI] IP   : %s\n", WiFi.localIP().toString().c_str());
      Serial.printf("[WIFI] RSSI : %d dBm\n", WiFi.RSSI());
      delay(400);
      digitalWrite(PIN_LED, LOW);
      return true;
    }
  }
}

void kirimStatusPID() {
  PidConfig config;
  portENTER_CRITICAL(&pid_config_mux);
  config = {kp, ki, kd, TARGET_DEG};
  portEXIT_CRITICAL(&pid_config_mux);

  String body = "{\"connected\":true,\"ip\":\"";
  body += WiFi.localIP().toString();
  body += "\",\"pid\":{\"kp\":";
  body += String(config.kp, 4);
  body += ",\"ki\":";
  body += String(config.ki, 4);
  body += ",\"kd\":";
  body += String(config.kd, 4);
  body += ",\"target\":";
  body += String(config.target, 4);
  body += "}}";
  webServer.send(200, "application/json", body);
}

bool bacaArgumenFloat(const char* nama, float minimum, float maksimum, float& hasil) {
  if (!webServer.hasArg(nama)) return false;
  String raw = webServer.arg(nama);
  raw.trim();
  if (raw.length() == 0) return false;

  char* endptr = nullptr;
  float value = strtof(raw.c_str(), &endptr);
  if (endptr == raw.c_str() || *endptr != '\0' || !isfinite(value)) return false;
  if (value < minimum || value > maksimum) return false;
  hasil = value;
  return true;
}

void tanganiPIDWeb() {
  PidConfig config;
  bool valid =
      bacaArgumenFloat("kp", 0.0f, 100.0f, config.kp) &&
      bacaArgumenFloat("ki", 0.0f, 50.0f, config.ki) &&
      bacaArgumenFloat("kd", 0.0f, 50.0f, config.kd) &&
      bacaArgumenFloat("target", -10.0f, 10.0f, config.target);
  if (!valid) {
    webServer.send(400, "application/json", "{\"error\":\"Parameter PID di luar rentang atau tidak valid.\"}");
    return;
  }

  if (pid_update_queue == nullptr || xQueueOverwrite(pid_update_queue, &config) != pdTRUE) {
    webServer.send(503, "application/json", "{\"error\":\"Antrean PID tidak tersedia.\"}");
    return;
  }
  webServer.send(200, "application/json", "{\"accepted\":true}");
}

void jalankanWebServer(void*) {
  for (;;) {
    webServer.handleClient();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void mulaiWebServer() {
  pid_update_queue = xQueueCreate(1, sizeof(PidConfig));
  if (pid_update_queue == nullptr) {
    Serial.println("[WIFI] Gagal membuat antrean PID.");
    return;
  }

  webServer.on("/api/status", HTTP_GET, kirimStatusPID);
  webServer.on("/api/pid", HTTP_POST, tanganiPIDWeb);
  webServer.onNotFound([]() {
    webServer.send(404, "application/json", "{\"error\":\"Endpoint tidak ditemukan.\"}");
  });
  webServer.begin();

  if (MDNS.begin("balcebot")) {
    Serial.println("[WIFI] Hostname: http://balcebot.local");
  } else {
    Serial.println("[WIFI] mDNS gagal; gunakan alamat IP yang tercetak.");
  }

  BaseType_t task_result = xTaskCreatePinnedToCore(
      jalankanWebServer, "pid-web-server", 8192, nullptr, 1, nullptr, 0);
  if (task_result != pdPASS) {
    webServer.stop();
    Serial.println("[WIFI] Gagal menjalankan task server PID.");
    return;
  }

  Serial.printf("[WIFI] PID API siap di http://%s\n", WiFi.localIP().toString().c_str());
}

float bacaSudutAccelMentah(int16_t ax, int16_t ay, int16_t az) {
  float x = (float)ax, y = (float)ay, z = (float)az;
  float mag = sqrtf(x * x + y * y + z * z);
  if (mag < 100.0f) return sudut_comp;

  float rad = PAKAI_PITCH
    ? atan2f(x, sqrtf(y * y + z * z))
    : atan2f(y, sqrtf(x * x + z * z));
  return rad * (180.0f / PI);
}

float kompensasiDeadzone(float cmd) {
  if (fabsf(cmd) < 1.0f) return 0.0f;
  float arah = (cmd >= 0.0f) ? 1.0f : -1.0f;
  float pwm = DEADZONE_PWM + (fabsf(cmd) / 255.0f) * (255.0f - DEADZONE_PWM);
  return arah * constrain(pwm, 0.0f, MAX_PWM_AMAN);
}

void setMajuMundur(float cmd) {
  float v = kompensasiDeadzone(cmd);
  float kiri  = BALIK_MOTOR_KIRI  ? -v : v;
  float kanan = BALIK_MOTOR_KANAN ? -v : v;

  uint32_t pwm_a = (uint32_t)constrain(fabsf(kiri),  0.0f, MAX_PWM_AMAN);
  uint32_t pwm_b = (uint32_t)constrain(fabsf(kanan), 0.0f, MAX_PWM_AMAN);

  if (pwm_a == 0)     motor.stopMotorA();
  else if (kiri > 0)  motor.forwardMotorA(pwm_a);
  else                motor.backwardMotorA(pwm_a);

  if (pwm_b == 0)     motor.stopMotorB();
  else if (kanan > 0) motor.forwardMotorB(pwm_b);
  else                motor.backwardMotorB(pwm_b);
}

bool initIMU() {
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);

  mpu.initialize();
  if (!mpu.testConnection()) return false;

  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
  mpu.setDLPFMode(MPU6050_DLPF_BW_42);

  Serial.println("[IMU] Pegang robot TEGAK & DIAM untuk kalibrasi...");
  delay(1000);

  long sum_g = 0;
  for (int i = 0; i < 500; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    sum_g += (PAKAI_PITCH ? gy : gx);
    delay(2);
  }
  gyro_bias_dps = (sum_g / 500.0f) / 131.0f;

  float sum_a = 0.0f;
  for (int i = 0; i < 200; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    sum_a += bacaSudutAccelMentah(ax, ay, az);
    delay(2);
  }
  acc_offset_deg = sum_a / 200.0f;

  sudut_comp   = 0.0f;
  gyro_filter  = 0.0f;
  integral_err = 0.0f;
  last_imu_us  = micros();
  imu_siap     = true;

  Serial.printf("[IMU] OK | Offset Acc: %.2f | Bias Gyro: %.2f\n",
                acc_offset_deg, gyro_bias_dps);
  return true;
}

bool bacaIMU(float& sudut_deg, float& gyro_deg_s, float& dt) {
  if (!imu_siap) return false;

  uint32_t now_us = micros();
  dt = (now_us - last_imu_us) * 1e-6f;
  if (dt < 0.004f) return false;
  if (dt > 0.05f)  dt = 0.05f;
  last_imu_us = now_us;

  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  float acc_deg  = bacaSudutAccelMentah(ax, ay, az) - acc_offset_deg;
  float gyro_dps = ((PAKAI_PITCH ? (float)gy : (float)gx) / 131.0f) - gyro_bias_dps;

  if (BALIK_SUDUT) acc_deg  = -acc_deg;
  if (BALIK_GYRO)  gyro_dps = -gyro_dps;

  gyro_filter = 0.8f * gyro_dps + 0.2f * gyro_filter;
  sudut_comp  = 0.98f * (sudut_comp + gyro_dps * dt) + 0.02f * acc_deg;

  sudut_deg  = sudut_comp;
  gyro_deg_s = gyro_filter;
  return true;
}

bool parseAssignment(const String& raw, char& key, float& val) {
  String s = raw;
  s.trim();
  s.replace(" ", "");
  s.replace(":", "=");
  s.toUpperCase();

  int eq = s.indexOf('=');
  if (eq <= 0 || eq >= (int)s.length() - 1) return false;

  String lhs = s.substring(0, eq);
  String rhs = s.substring(eq + 1);

  if (lhs == "P" || lhs == "KP") key = 'P';
  else if (lhs == "I" || lhs == "KI") key = 'I';
  else if (lhs == "D" || lhs == "KD") key = 'D';
  else if (lhs == "T" || lhs == "TGT" || lhs == "TARGET") key = 'T';
  else return false;

  char* endptr = nullptr;
  float parsed = strtof(rhs.c_str(), &endptr);
  if (endptr == rhs.c_str() || !isfinite(parsed)) return false;

  val = parsed;
  return true;
}

void jalankanPerintahBaris(const String& raw) {
  String line = raw;
  line.trim();
  if (line.length() == 0) return;

  char key = 0;
  float val = 0.0f;
  if (parseAssignment(line, key, val)) {
    if (key == 'P') {
      kp = fmaxf(0.0f, val);
      tandaiEditPID();
    } else if (key == 'I') {
      ki = fmaxf(0.0f, val);
      integral_err = 0.0f;
      tandaiEditPID();
    } else if (key == 'D') {
      kd = fmaxf(0.0f, val);
      tandaiEditPID();
    } else if (key == 'T') {
      TARGET_DEG = val;
      integral_err = 0.0f;
      tandaiEditPID();
    }
    Serial.printf("[CFG] TGT:%.2f | Kp:%.2f | Ki:%.2f | Kd:%.2f (auto-save)\n",
                  TARGET_DEG, kp, ki, kd);
    return;
  }

  if (line.length() == 1) {
    char c = line.charAt(0);
    if      (c == '+') { TARGET_DEG += 0.5f; integral_err = 0.0f; tandaiEditPID(); }
    else if (c == '-') { TARGET_DEG -= 0.5f; integral_err = 0.0f; tandaiEditPID(); }
    else if (c == '0') { TARGET_DEG = 0.0f; integral_err = 0.0f; tandaiEditPID(); }
    else if (c == 'w' || c == 'W') {
      motor.stopMotors();
      integral_err = 0.0f;
      hubungkanWiFiAwal(true);
      return;
    } else if (c == 'x' || c == 'X') {
      motor.stopMotors();
      hapusKonfigurasiNVS();
      return;
    } else if (c == 'r' || c == 'R') {
      sudut_comp = 0.0f;
      gyro_filter = 0.0f;
      integral_err = 0.0f;
      Serial.println("[RESET] Filter & integral direset.");
      return;
    } else if (c == 's' || c == 'S') {
      if (pending_save_pid) simpanKonfigurasiNVS();
      Serial.printf("[SAVE] acc_offset=%.2f | TARGET=%.2f | Kp=%.2f | Ki=%.2f | Kd=%.2f | IP=%s\n",
                    acc_offset_deg, TARGET_DEG, kp, ki, kd,
                    WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "OFFLINE");
      return;
    } else {
      Serial.printf("[ERR] Perintah tidak dikenal: \"%s\"\n", line.c_str());
      return;
    }
    Serial.printf("[CFG] TGT:%.2f | Kp:%.2f | Ki:%.2f | Kd:%.2f (auto-save)\n",
                  TARGET_DEG, kp, ki, kd);
    return;
  }

  Serial.printf("[ERR] Format salah. Contoh: P = 18.5 | I = 2.0 | D = 1.3 | TGT = -0.5\n");
}

void prosesSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      jalankanPerintahBaris(serial_line);
      serial_line = "";
    } else {
      serial_line += c;
      if (serial_line.length() > 64) serial_line = "";
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  motor.stopMotors();

  muatKonfigurasiNVS();

  Serial.println("=== BOOT: CEK KONEKSI WIFI TERLEBIH DAHULU ===");
  hubungkanWiFiAwal(false);

  Serial.println("[BOOT] WiFi selesai, mulai inisialisasi IMU & kontrol PID...");
  if (!initIMU()) {
    Serial.println("[ERR] MPU6050 tidak terdeteksi.");
    while (true) {
      digitalWrite(PIN_LED, !digitalRead(PIN_LED));
      delay(250);
    }
  }

  mulaiWebServer();
  Serial.println("[OK] PID + Auto-Save + WiFi API siap.");
}

void loop() {
  prosesSerial();
  PidConfig requested_config;
  if (pid_update_queue != nullptr && xQueueReceive(pid_update_queue, &requested_config, 0) == pdTRUE) {
    portENTER_CRITICAL(&pid_config_mux);
    kp = requested_config.kp;
    ki = requested_config.ki;
    kd = requested_config.kd;
    TARGET_DEG = requested_config.target;
    integral_err = 0.0f;
    portEXIT_CRITICAL(&pid_config_mux);
    tandaiEditPID();
    Serial.printf("[WIFI] PID diperbarui -> TGT:%.2f | Kp:%.2f | Ki:%.2f | Kd:%.2f\n",
                  TARGET_DEG, kp, ki, kd);
  }
  prosesAutoSaveNVS();

  float sudut = 0.0f, gyro = 0.0f, dt = 0.01f;
  if (!bacaIMU(sudut, gyro, dt)) return;

  float err     = sudut - TARGET_DEG;
  float abs_err = fabsf(err);

  if (!jatuh && abs_err > BATAS_JATUH_DEG) {
    jatuh = true;
    integral_err = 0.0f;
  } else if (jatuh && abs_err < PULIH_DEG) {
    jatuh = false;
    integral_err = 0.0f;
  }

  float out_pwm = 0.0f;
  if (!jatuh) {
    if (abs_err > DEADBAND_DEG) {
      if (ki > 0.0f) {
        integral_err = constrain(integral_err + err * dt, -BATAS_INTEGRAL, BATAS_INTEGRAL);
      } else {
        integral_err = 0.0f;
      }
      out_pwm = kp * err + ki * integral_err + kd * gyro;
      out_pwm = constrain(out_pwm, -MAX_PWM_AMAN, MAX_PWM_AMAN);
      setMajuMundur(out_pwm);
      digitalWrite(PIN_LED, HIGH);
    } else {
      integral_err = 0.0f;
      motor.stopMotors();
      digitalWrite(PIN_LED, LOW);
    }
  } else {
    motor.stopMotors();
    digitalWrite(PIN_LED, LOW);
  }

}