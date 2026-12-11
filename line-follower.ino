/*
 * ============================================================
 *  LINE FOLLOWER PID - ESP32
 * ============================================================
 *  Berdasarkan gaya kontrol teman (PID diskrit + LEDC 10-bit),
 *  disesuaikan dengan hardware milik project ini:
 *  - 4 sensor garis TCRT5000 (bukan 3)
 *  - Pin motor dan sensor sesuai wiring project ini
 *  - Web interface untuk atur PID/kecepatan + simpan EEPROM
 *  - 3 sensor ultrasonik disiapkan (belum dipakai)
 *
 *  WiFi:
 *  - Mode Access Point
 *  - SSID     : LineFollower-ESP32
 *  - Password : 12345678
 *  - Buka     : http://192.168.4.1
 * ============================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include <EEPROM.h>
#include <math.h>

#include "web_page.h"

// ==================== PIN DRIVER MOTOR L298N ====================
const int ENA = 13; // PWM kecepatan motor kiri
const int IN1 = 14; // Arah motor kiri
const int IN2 = 27; // Arah motor kiri

const int IN3 = 26; // Arah motor kanan
const int IN4 = 25; // Arah motor kanan
const int ENB = 33; // PWM kecepatan motor kanan

// ==================== PIN SENSOR GARIS TCRT5000 ====================
// Urutan: dari KIRI ke KANAN (menghadap arah maju robot)
const int PIN_GARIS[4] = {34, 35, 32, 23};
const char *NAMA_GARIS[4] = {"S1", "S2", "S3", "S4"};

// Level output sensor saat mendeteksi garis hitam.
// Ubah ke LOW jika modulmu menghasilkan LOW saat di atas garis hitam.
const int GARIS = HIGH;

// ==================== PIN SENSOR ULTRASONIK HC-SR04 ====================
// Disiapkan untuk tahap obstacle evasion berikutnya.
// ECHO 5V harus diturunkan ke 3.3V (pembagi tegangan 1k & 2k).
const int TRIG_DEPAN = 18;
const int ECHO_DEPAN = 19;

const int TRIG_KIRI = 4;
const int ECHO_KIRI = 2;

const int TRIG_KANAN = 21;
const int ECHO_KANAN = 22;

// ==================== PENGATURAN PWM ESP32 ====================
const int PWM_FREQ = 1000;
const int PWM_RES = 10;   // 0 - 1023
const int PWM_MAX = 1023;

// ==================== NILAI DEFAULT ====================
const int DEFAULT_BASE_SPEED = 560;  // 0-1023
const int DEFAULT_MAX_SPEED = 1023;  // 0-1023
const int DEFAULT_TURN_SPEED = 800;  // kecepatan putar balik semua-hitam
const int DEFAULT_TURN90_SPEED = 800; // kecepatan belok kanan 90 derajat
const int DEFAULT_MAJU_MS = 400;     // durasi maju saat semua sensor hitam
const int DEFAULT_MUNDUR_MS = 200;   // durasi mundur sebelum putar balik
const int DEFAULT_PUTAR_BALIK_MS = 600; // durasi putar balik semua-hitam
const int DEFAULT_BELOK90_MS = 300;  // durasi belok kanan 90 derajat
const int MAJU_MS_MAX = 3000;        // batas aman durasi maju
const int MUNDUR_MS_MAX = 3000;      // batas aman durasi mundur
const int TURN_MS_MAX = 3000;        // batas aman durasi putar
const int BATAS_MANUVER_SEMUA_HITAM = 2; // maksimal manuver semua-hitam per sesi
const int BATAS_BELOK_KANAN = 1;         // maksimal belok kanan 90° per sesi
const float DEFAULT_KP = 140.0;
const float DEFAULT_KI = 0.0;
const float DEFAULT_KD = 600.0;

// ==================== NILAI AKTIF (BISA DIUBAH DARI WEB) ====================
int baseSpeed = DEFAULT_BASE_SPEED;
int maxSpeed = DEFAULT_MAX_SPEED;
int turnSpeed = DEFAULT_TURN_SPEED;
int turn90Speed = DEFAULT_TURN90_SPEED;
int majuMs = DEFAULT_MAJU_MS;
int mundurMs = DEFAULT_MUNDUR_MS;
int putarBalikMs = DEFAULT_PUTAR_BALIK_MS;
int belok90Ms = DEFAULT_BELOK90_MS;
float Kp = DEFAULT_KP;
float Ki = DEFAULT_KI;
float Kd = DEFAULT_KD;

// ==================== KONFIGURASI EEPROM ====================
const uint32_t CONFIG_MAGIC = 0x4C465049; // "LFPI"
const uint16_t CONFIG_VERSION = 2;        // bump versi karena struktur berubah
const int EEPROM_SIZE = 64;
const float BATAS_PID_WEB = 2000.0;

struct Konfigurasi {
  uint32_t magic;
  uint16_t versi;
  uint16_t baseSpeed;
  uint16_t maxSpeed;
  uint16_t reserved; // dipertahankan agar layout EEPROM tidak berubah
  float kp;
  float ki;
  float kd;
};

// Pengaturan manuver disimpan terpisah supaya nilai PID yang sudah ada
// tidak hilang saat fitur maju/putar balik ditambahkan.
const int EEPROM_ADDR_MANEUVER = 32;
const uint32_t MANEUVER_MAGIC = 0x4D4E5652; // "MNVR"
const uint16_t MANEUVER_VERSION = 4;

struct PengaturanManuver {
  uint32_t magic;
  uint16_t versi;
  uint16_t turnSpeed;
  uint16_t majuMs;
  uint16_t turn90Speed;
  uint16_t mundurMs;
  uint16_t belok90Ms;
  uint16_t putarBalikMs;
};

// Jaga agar layout EEPROM tidak berubah tanpa sengaja.
static_assert(sizeof(Konfigurasi) == 24, "Layout EEPROM konfigurasi harus 24 byte");
static_assert(sizeof(PengaturanManuver) == 20, "Layout EEPROM manuver harus 20 byte");

// ==================== WEB SERVER ====================
const char *AP_SSID = "LineFollower-ESP32";
const char *AP_PASSWORD = "12345678"; // minimal 8 karakter
WebServer server(80);

// ==================== VARIABEL PID ====================
int error = 0;
int lastError = 0;
float integral = 0;
int lastKnownDirection = 0; // -1 = kiri, 1 = kanan

const float BATAS_INTEGRAL = 100.0;

// ==================== VARIABEL DEBUG / STATUS ====================
int sensor[4] = {0, 0, 0, 0};
int pwmKiri = 0;
int pwmKanan = 0;

// Mode debug: motor berhenti, sensor tetap dibaca dan ditampilkan di web.
// Mode ini hanya berlaku selama alat menyala (tidak disimpan ke EEPROM).
bool modeDebug = false;

// Mencegah manuver semua-hitam terpicu berulang selama robot masih berada
// di area hitam yang sama. Akan aktif lagi setelah ada sensor yang putih.
bool manuverSudahDitangani = false;

// Jumlah manuver semua-hitam yang sudah dijalankan pada sesi ini.
// Dibatasi BATAS_MANUVER_SEMUA_HITAM dan di-reset lewat tombol Mode Debug.
int semuaHitamCount = 0;

// Mencegah belokan 90 derajat terpicu berulang saat pola 3 sensor kanan
// masih terbaca. Akan aktif lagi setelah pola tersebut hilang.
bool belokKananSudahDitangani = false;

// Jumlah belokan kanan 90° yang sudah dijalankan pada sesi ini.
// Dibatasi BATAS_BELOK_KANAN dan di-reset lewat tombol Mode Debug.
int belokKananCount = 0;

const bool DEBUG_SERIAL = true;
unsigned long waktuDebugTerakhir = 0;

// ==================== PROTOTIPE FUNGSI ====================
void muatKonfigurasi();
bool simpanKonfigurasi(const Konfigurasi &c);
bool bacaKonfigurasi(Konfigurasi &c);
bool tulisKonfigurasi(const Konfigurasi &c);
void isiDefault(Konfigurasi &c);
void terapkanKonfigurasi(const Konfigurasi &c);
bool konfigurasiValid(const Konfigurasi &c);
void muatManuver();
bool simpanManuver(const PengaturanManuver &m);
bool bacaManuver(PengaturanManuver &m);
bool tulisManuver(const PengaturanManuver &m);
void isiDefaultManuver(PengaturanManuver &m);
void terapkanManuver(const PengaturanManuver &m);
bool manuverValid(const PengaturanManuver &m);
bool pidValid(float nilai);
void mulaiWebServer();
void handleRoot();
void handleSave();
void handleStatus();
void handleModeNormal();
void handleModeDebug();
void kirimRedirect(const char *status);
void resetPIDState();
void bacaSensorGaris();
int hitungError();
void setMotor(int speedKiri, int speedKanan);
void berhenti();
void manuverSemuaHitam();
void belokKanan90();
void cetakDebug();
int bacaJarakCM(int trigPin, int echoPin);

// ============================================================
//                             SETUP
// ============================================================
void setup() {
  Serial.begin(115200);

  // Baca konfigurasi dari EEPROM sebelum motor bergerak
  muatKonfigurasi();

  // Sensor garis
  for (int i = 0; i < 4; i++) {
    pinMode(PIN_GARIS[i], INPUT);
  }

  // Motor
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  ledcAttach(ENA, PWM_FREQ, PWM_RES);
  ledcAttach(ENB, PWM_FREQ, PWM_RES);

  // Sensor ultrasonik (disiapkan untuk tahap berikutnya)
  pinMode(TRIG_DEPAN, OUTPUT);
  pinMode(ECHO_DEPAN, INPUT);
  pinMode(TRIG_KIRI, OUTPUT);
  pinMode(ECHO_KIRI, INPUT);
  pinMode(TRIG_KANAN, OUTPUT);
  pinMode(ECHO_KANAN, INPUT);

  berhenti();

  // Aktifkan WiFi Access Point dan web server
  mulaiWebServer();

  Serial.println("Line follower PID siap. Letakkan robot di atas garis.");
  delay(2000); // Jeda sebelum robot mulai bergerak
}

// ============================================================
//                             LOOP
// ============================================================
void loop() {
  // Layani permintaan web
  server.handleClient();

  // 1. Baca sensor
  bacaSensorGaris();

  // 2. Mode debug: motor tetap berhenti, sensor masih dibaca untuk web/serial
  if (modeDebug) {
    error = hitungError();
    berhenti();
    cetakDebug();
    delay(10);
    return;
  }

  // 3. Semua sensor hitam -> maju lurus sebentar lalu putar balik
  bool semuaHitam = sensor[0] && sensor[1] && sensor[2] && sensor[3];
  bool tigaKanan = !sensor[0] && sensor[1] && sensor[2] && sensor[3];

  // Penanda belok kanan hanya berlaku selama pola 3 kanan masih terbaca.
  // Reset di awal loop agar tetap ter-reset walaupun cabang lain (misalnya
  // 3 sensor kiri) sempat mengambil alih.
  if (!tigaKanan) {
    belokKananSudahDitangani = false;
  }

  if (semuaHitam) {
    if (!manuverSudahDitangani) {
      manuverSudahDitangani = true;

      // Batasi manuver semua-hitam. Hanya dua kali pertama yang memicu
      // maju + mundur + putar balik; deteksi ketiga dan seterusnya
      // tidak melakukan manuver.
      if (semuaHitamCount < BATAS_MANUVER_SEMUA_HITAM) {
        semuaHitamCount++;
        manuverSemuaHitam();
        return;
      }
    }

    // Manuver sudah dijalankan, batas sudah tercapai, atau robot masih di
    // area hitam. Berhenti saja, jangan maju, supaya robot tidak bergerak
    // forward setelah mundur. Robot akan lanjut lagi begitu ada sensor
    // yang membaca putih.
    berhenti();
    error = 0;
    cetakDebug();
    delay(10);
    return;
  }
  manuverSudahDitangani = false;

  // 4. Tiga sensor kiri hitam (S1, S2, S3) -> tetap lurus
  if (sensor[0] && sensor[1] && sensor[2] && !sensor[3]) {
    error = 0;
    integral = 0;
    lastError = 0;
    lastKnownDirection = 0;
    setMotor(baseSpeed, baseSpeed);
    cetakDebug();
    delay(10);
    return;
  }

  // 5. Tiga sensor kanan hitam (S2, S3, S4) -> putar kanan 90 derajat
  if (tigaKanan && !belokKananSudahDitangani) {
    belokKananSudahDitangani = true;

    // Batasi belok kanan 90° hanya satu kali per sesi. Setelah itu,
    // pola 3 kanan ditangani oleh PID biasa.
    if (belokKananCount < BATAS_BELOK_KANAN) {
      belokKananCount++;
      belokKanan90();
      return;
    }
  }

  // 6. Hitung error posisi garis
  error = hitungError();

  // 7. Kalkulasi PID
  integral += error;
  integral = constrain(integral, -BATAS_INTEGRAL, BATAS_INTEGRAL);

  int derivative = error - lastError;
  float pidValue = (Kp * error) + (Ki * integral) + (Kd * derivative);
  lastError = error;

  // 8. Hitung kecepatan motor
  int leftMotorSpeed = baseSpeed + (int)pidValue;
  int rightMotorSpeed = baseSpeed - (int)pidValue;

  leftMotorSpeed = constrain(leftMotorSpeed, -maxSpeed, maxSpeed);
  rightMotorSpeed = constrain(rightMotorSpeed, -maxSpeed, maxSpeed);

  // 9. Gerakkan motor
  setMotor(leftMotorSpeed, rightMotorSpeed);

  cetakDebug();
  delay(10);
}

// ============================================================
//                     BACA SENSOR & ERROR
// ============================================================
void bacaSensorGaris() {
  for (int i = 0; i < 4; i++) {
    sensor[i] = (digitalRead(PIN_GARIS[i]) == GARIS) ? 1 : 0;
  }
}

// Mapping 4 sensor ke error diskrit (lebih stabil dari error analog).
// Urutan sensor: S1(kiri jauh) S2(kiri) S3(kanan) S4(kanan jauh)
int hitungError() {
  int s1 = sensor[0];
  int s2 = sensor[1];
  int s3 = sensor[2];
  int s4 = sensor[3];

  // Garis di tengah
  if (!s1 && s2 && s3 && !s4) {
    return 0;
  }

  // Satu sensor
  if (!s1 && s2 && !s3 && !s4) {
    lastKnownDirection = -1;
    return -1;
  }
  if (!s1 && !s2 && s3 && !s4) {
    lastKnownDirection = 1;
    return 1;
  }
  if (s1 && !s2 && !s3 && !s4) {
    lastKnownDirection = -1;
    return -3;
  }
  if (!s1 && !s2 && !s3 && s4) {
    lastKnownDirection = 1;
    return 3;
  }

  // Dua sensor (tikungan / garis lebih tebal)
  if (s1 && s2 && !s3 && !s4) {
    lastKnownDirection = -1;
    return -2;
  }
  if (!s1 && !s2 && s3 && s4) {
    lastKnownDirection = 1;
    return 2;
  }

  // Tiga sensor kiri (S1, S2, S3) hitam: tetap lurus.
  // Penanganan utamanya ada di loop() agar derivative/integral ikut direset.
  if (s1 && s2 && s3 && !s4) {
    return 0;
  }

  // Tiga sensor kanan (S2, S3, S4) hitam: belok kanan.
  if (!s1 && s2 && s3 && s4) {
    lastKnownDirection = 1;
    return 2;
  }

  // Semua sensor hitam: fallback jika manuver sedang tidak aktif.
  // Pertahankan koreksi terakhir agar robot tidak berputar.
  if (s1 && s2 && s3 && s4) {
    return lastError;
  }

  // Garis hilang total: belok ke arah terakhir
  if (!s1 && !s2 && !s3 && !s4) {
    if (lastKnownDirection == -1) return -4;
    if (lastKnownDirection == 1) return 4;
    return lastError;
  }

  // Pola lain yang tidak umum: pakai error sebelumnya
  return lastError;
}

// ============================================================
//                     KONTROL MOTOR
// ============================================================
void setMotor(int speedKiri, int speedKanan) {
  speedKiri = constrain(speedKiri, -maxSpeed, maxSpeed);
  speedKanan = constrain(speedKanan, -maxSpeed, maxSpeed);

  pwmKiri = speedKiri;
  pwmKanan = speedKanan;

  // Motor kiri
  if (speedKiri >= 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }
  ledcWrite(ENA, constrain(abs(speedKiri), 0, PWM_MAX));

  // Motor kanan
  if (speedKanan >= 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }
  ledcWrite(ENB, constrain(abs(speedKanan), 0, PWM_MAX));
}

void berhenti() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  ledcWrite(ENA, 0);
  ledcWrite(ENB, 0);
  pwmKiri = 0;
  pwmKanan = 0;
}

// Reset seluruh state PID agar perpindahan mode tidak menimbulkan lonjakan.
void resetPIDState() {
  error = 0;
  lastError = 0;
  integral = 0;
  lastKnownDirection = 0;
  pwmKiri = 0;
  pwmKanan = 0;
}

// ============================================================
//          MANUVER SEMUA SENSOR HITAM
// ============================================================
void manuverSemuaHitam() {
  Serial.print("Semua sensor hitam -> maju ");
  Serial.print(majuMs);
  Serial.print(" ms, mundur ");
  Serial.print(mundurMs);
  Serial.print(" ms, lalu putar balik ");
  Serial.print(putarBalikMs);
  Serial.println(" ms");

  // 1. Maju lurus sebentar. Karena tidak ada encoder, "jarak" diatur
  //    sebagai durasi waktu pada kecepatan dasar.
  if (majuMs > 0) {
    setMotor(baseSpeed, baseSpeed);
    unsigned long mulaiMaju = millis();
    while (millis() - mulaiMaju < (unsigned long)majuMs) {
      server.handleClient();
      if (modeDebug) {
        berhenti();
        resetPIDState();
        return;
      }
      delay(5);
    }
  }

  // 2. Berhenti sejenak sebelum bermanuver
  berhenti();
  delay(200);

  // 3. Mundur sesuai durasi yang diatur dari web agar punya ruang
  //    sebelum berputar balik.
  if (mundurMs > 0) {
    setMotor(-baseSpeed, -baseSpeed);
    unsigned long mulaiMundur = millis();
    while (millis() - mulaiMundur < (unsigned long)mundurMs) {
      server.handleClient();
      if (modeDebug) {
        berhenti();
        resetPIDState();
        return;
      }
      delay(5);
    }
  }
  berhenti();
  delay(100);

  // 4. Putar balik dengan durasi tetap. Tidak mencari garis; sudut putar
  //    dikalibrasi lewat field "putarBalikMs" di web.
  if (putarBalikMs > 0) {
    setMotor(turnSpeed, -turnSpeed);
    unsigned long mulaiPutar = millis();
    while (millis() - mulaiPutar < (unsigned long)putarBalikMs) {
      server.handleClient();
      if (modeDebug) {
        berhenti();
        resetPIDState();
        return;
      }
      delay(5);
    }

    // 5. Rem sebentar agar tidak kebablasan
    setMotor(-turnSpeed / 2, turnSpeed / 2);
    delay(50);
  }

  berhenti();
  delay(100);

  resetPIDState();
}

// ============================================================
//          BELOK KANAN 90 DERAJAT
// ============================================================
void belokKanan90() {
  Serial.printf("3 sensor kanan hitam -> putar kanan 90 derajat (speed %d, durasi %d ms)\n",
                turn90Speed, belok90Ms);

  berhenti();
  delay(100);

  // Putar kanan di tempat dengan durasi tetap. Tidak berhenti saat sensor
  // melihat garis; sudut putar dikalibrasi lewat field "belok90Ms" di web.
  if (belok90Ms > 0) {
    setMotor(turn90Speed, -turn90Speed);
    unsigned long mulai = millis();
    while (millis() - mulai < (unsigned long)belok90Ms) {
      server.handleClient();
      if (modeDebug) {
        berhenti();
        resetPIDState();
        return;
      }
      delay(5);
    }

    // Rem sebentar agar berhenti tepat
    setMotor(-turn90Speed / 2, turn90Speed / 2);
    delay(50);
  }

  berhenti();
  delay(100);

  resetPIDState();
}

// ============================================================
//                     DEBUG SERIAL
// ============================================================
void cetakDebug() {
  if (!DEBUG_SERIAL) return;

  unsigned long sekarang = millis();
  if (sekarang - waktuDebugTerakhir < 200) return;
  waktuDebugTerakhir = sekarang;

  Serial.print("Sensor: ");
  for (int i = 0; i < 4; i++) {
    Serial.print(sensor[i]);
  }

  Serial.print(" | err: ");
  Serial.print(error);
  Serial.print(" | I: ");
  Serial.print(integral, 1);

  Serial.print(" | PWM L: ");
  Serial.print(pwmKiri);
  Serial.print(" R: ");
  Serial.print(pwmKanan);

  Serial.print(" | mode: ");
  Serial.print(modeDebug ? "DEBUG" : "NORMAL");

  Serial.print(" | allBlack: ");
  Serial.print(semuaHitamCount);
  Serial.print("/");
  Serial.print(BATAS_MANUVER_SEMUA_HITAM);

  Serial.print(" | belokKanan: ");
  Serial.print(belokKananCount);
  Serial.print("/");
  Serial.print(BATAS_BELOK_KANAN);

  Serial.print(" | base: ");
  Serial.print(baseSpeed);
  Serial.print(" turn:");
  Serial.print(turnSpeed);
  Serial.print(" turn90:");
  Serial.print(turn90Speed);
  Serial.print(" maju:");
  Serial.print(majuMs);
  Serial.print(" mundur:");
  Serial.print(mundurMs);
  Serial.print(" putar:");
  Serial.print(putarBalikMs);
  Serial.print(" belok90:");
  Serial.print(belok90Ms);
  Serial.print("ms Kp:");
  Serial.print(Kp, 1);
  Serial.print(" Ki:");
  Serial.print(Ki, 2);
  Serial.print(" Kd:");
  Serial.println(Kd, 1);
}

// ============================================================
//                 KONFIGURASI EEPROM
// ============================================================
void muatKonfigurasi() {
  EEPROM.begin(EEPROM_SIZE);

  Konfigurasi c;

  if (!bacaKonfigurasi(c)) {
    Serial.println("EEPROM kosong/rusak/versi lama -> menulis nilai default.");
    isiDefault(c);

    if (tulisKonfigurasi(c)) {
      Serial.println("Nilai default berhasil disimpan ke EEPROM.");
    } else {
      Serial.println("Gagal menyimpan nilai default ke EEPROM.");
    }
  }

  terapkanKonfigurasi(c);
  muatManuver();

  Serial.printf("Config aktif: base=%d max=%d turn=%d turn90=%d maju=%dms mundur=%dms putar=%dms belok90=%dms Kp=%.2f Ki=%.2f Kd=%.2f\n",
                baseSpeed, maxSpeed, turnSpeed, turn90Speed, majuMs, mundurMs,
                putarBalikMs, belok90Ms, Kp, Ki, Kd);
}

bool simpanKonfigurasi(const Konfigurasi &c) {
  if (!tulisKonfigurasi(c)) {
    Serial.println("Gagal menyimpan konfigurasi ke EEPROM.");
    return false;
  }

  Konfigurasi hasilBaca;
  if (!bacaKonfigurasi(hasilBaca)) {
    Serial.println("Gagal membaca ulang konfigurasi dari EEPROM.");
    return false;
  }

  terapkanKonfigurasi(hasilBaca);
  Serial.println("Konfigurasi disimpan dan diterapkan dari EEPROM.");
  return true;
}

bool bacaKonfigurasi(Konfigurasi &c) {
  EEPROM.get(0, c);
  return konfigurasiValid(c);
}

bool tulisKonfigurasi(const Konfigurasi &c) {
  EEPROM.put(0, c);
  return EEPROM.commit();
}

void muatManuver() {
  PengaturanManuver m;

  if (!bacaManuver(m)) {
    Serial.println("EEPROM pengaturan manuver kosong/rusak -> menulis default.");
    isiDefaultManuver(m);

    if (!tulisManuver(m)) {
      Serial.println("Gagal menyimpan pengaturan manuver default.");
    }
  }

  terapkanManuver(m);
}

bool simpanManuver(const PengaturanManuver &m) {
  if (!tulisManuver(m)) {
    Serial.println("Gagal menyimpan pengaturan manuver ke EEPROM.");
    return false;
  }

  PengaturanManuver hasilBaca;
  if (!bacaManuver(hasilBaca)) {
    Serial.println("Gagal membaca ulang pengaturan manuver dari EEPROM.");
    return false;
  }

  terapkanManuver(hasilBaca);
  Serial.println("Pengaturan manuver disimpan dan diterapkan dari EEPROM.");
  return true;
}

bool bacaManuver(PengaturanManuver &m) {
  EEPROM.get(EEPROM_ADDR_MANEUVER, m);

  if (m.magic != MANEUVER_MAGIC) {
    return false;
  }

  // Migrasi dari versi 1: field turn90Speed dan mundurMs belum ada.
  if (m.versi == 1) {
    m.turn90Speed = (m.turnSpeed <= PWM_MAX) ? m.turnSpeed : DEFAULT_TURN90_SPEED;
    m.mundurMs = DEFAULT_MUNDUR_MS;
    m.belok90Ms = DEFAULT_BELOK90_MS;
    m.putarBalikMs = DEFAULT_PUTAR_BALIK_MS;
    m.versi = MANEUVER_VERSION;
    if (!tulisManuver(m)) {
      Serial.println("Gagal menyimpan migrasi pengaturan manuver.");
    }
    return true;
  }

  // Migrasi dari versi 2: field mundurMs belum ada.
  if (m.versi == 2) {
    m.mundurMs = DEFAULT_MUNDUR_MS;
    m.belok90Ms = DEFAULT_BELOK90_MS;
    m.putarBalikMs = DEFAULT_PUTAR_BALIK_MS;
    m.versi = MANEUVER_VERSION;
    if (!tulisManuver(m)) {
      Serial.println("Gagal menyimpan migrasi pengaturan manuver.");
    }
    return true;
  }

  // Migrasi dari versi 3: durasi putar balik dan belok 90 belum ada.
  if (m.versi == 3) {
    m.belok90Ms = DEFAULT_BELOK90_MS;
    m.putarBalikMs = DEFAULT_PUTAR_BALIK_MS;
    m.versi = MANEUVER_VERSION;
    if (!tulisManuver(m)) {
      Serial.println("Gagal menyimpan migrasi pengaturan manuver.");
    }
    return true;
  }

  return manuverValid(m);
}

bool tulisManuver(const PengaturanManuver &m) {
  EEPROM.put(EEPROM_ADDR_MANEUVER, m);
  return EEPROM.commit();
}

void isiDefaultManuver(PengaturanManuver &m) {
  m.magic = MANEUVER_MAGIC;
  m.versi = MANEUVER_VERSION;
  m.turnSpeed = DEFAULT_TURN_SPEED;
  m.majuMs = DEFAULT_MAJU_MS;
  m.turn90Speed = DEFAULT_TURN90_SPEED;
  m.mundurMs = DEFAULT_MUNDUR_MS;
  m.belok90Ms = DEFAULT_BELOK90_MS;
  m.putarBalikMs = DEFAULT_PUTAR_BALIK_MS;
}

void terapkanManuver(const PengaturanManuver &m) {
  turnSpeed = constrain((int)m.turnSpeed, 0, PWM_MAX);
  majuMs = constrain((int)m.majuMs, 0, MAJU_MS_MAX);
  turn90Speed = constrain((int)m.turn90Speed, 0, PWM_MAX);
  mundurMs = constrain((int)m.mundurMs, 0, MUNDUR_MS_MAX);
  belok90Ms = constrain((int)m.belok90Ms, 0, TURN_MS_MAX);
  putarBalikMs = constrain((int)m.putarBalikMs, 0, TURN_MS_MAX);
}

bool manuverValid(const PengaturanManuver &m) {
  if (m.magic != MANEUVER_MAGIC) return false;
  if (m.versi != MANEUVER_VERSION) return false;
  if (m.turnSpeed > PWM_MAX) return false;
  if (m.majuMs > MAJU_MS_MAX) return false;
  if (m.turn90Speed > PWM_MAX) return false;
  if (m.mundurMs > MUNDUR_MS_MAX) return false;
  if (m.belok90Ms > TURN_MS_MAX) return false;
  if (m.putarBalikMs > TURN_MS_MAX) return false;
  return true;
}

void isiDefault(Konfigurasi &c) {
  c.magic = CONFIG_MAGIC;
  c.versi = CONFIG_VERSION;
  c.baseSpeed = DEFAULT_BASE_SPEED;
  c.maxSpeed = DEFAULT_MAX_SPEED;
  c.reserved = 0;
  c.kp = DEFAULT_KP;
  c.ki = DEFAULT_KI;
  c.kd = DEFAULT_KD;
}

void terapkanKonfigurasi(const Konfigurasi &c) {
  baseSpeed = constrain((int)c.baseSpeed, 0, PWM_MAX);
  maxSpeed = constrain((int)c.maxSpeed, 0, PWM_MAX);
  Kp = c.kp;
  Ki = c.ki;
  Kd = c.kd;

  // Reset state PID agar perubahan nilai tidak menimbulkan lonjakan
  integral = 0;
  lastError = error;
}

bool konfigurasiValid(const Konfigurasi &c) {
  if (c.magic != CONFIG_MAGIC) return false;
  if (c.versi != CONFIG_VERSION) return false;
  if (c.baseSpeed > PWM_MAX) return false;
  if (c.maxSpeed > PWM_MAX) return false;
  if (!pidValid(c.kp)) return false;
  if (!pidValid(c.ki)) return false;
  if (!pidValid(c.kd)) return false;
  return true;
}

bool pidValid(float nilai) {
  return !isnan(nilai) && nilai >= 0.0f && nilai <= BATAS_PID_WEB;
}

// ============================================================
//                     WEB SERVER
// ============================================================
void mulaiWebServer() {
  WiFi.mode(WIFI_AP);

  if (!WiFi.softAP(AP_SSID, AP_PASSWORD)) {
    Serial.println("Gagal membuat WiFi Access Point.");
  } else {
    Serial.print("WiFi AP aktif. SSID: ");
    Serial.print(AP_SSID);
    Serial.print(" | Password: ");
    Serial.println(AP_PASSWORD);
    Serial.print("Buka http://");
    Serial.println(WiFi.softAPIP());
  }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/mode/normal", HTTP_POST, handleModeNormal);
  server.on("/mode/debug", HTTP_POST, handleModeDebug);
  server.onNotFound([]() {
    server.send(404, "text/plain; charset=utf-8", "Halaman tidak ditemukan");
  });

  server.begin();
  Serial.println("Web server aktif.");
}

void handleRoot() {
  String notice = "";

  if (server.hasArg("status")) {
    String status = server.arg("status");
    if (status == "saved") {
      notice = "<div class=\"notice ok\">Pengaturan berhasil disimpan ke EEPROM dan langsung diterapkan.</div>";
    } else if (status == "error") {
      notice = "<div class=\"notice err\">Gagal menyimpan. Periksa rentang nilai lalu coba lagi.</div>";
    }
  }

  String html = INDEX_HTML;
  html.replace("{{NOTICE}}", notice);
  html.replace("{{MODE}}", modeDebug ? "DEBUG" : "NORMAL");
  html.replace("{{MODE_CLASS}}", modeDebug ? "debug" : "normal");
  html.replace("{{MODE_HINT}}", modeDebug
    ? "Mode debug: motor berhenti, sensor tetap dibaca."
    : "Mode normal: robot mengikuti garis.");
  html.replace("{{ERROR}}", String(error));
  html.replace("{{PWML}}", String(pwmKiri));
  html.replace("{{PWMR}}", String(pwmKanan));
  html.replace("{{SPEED}}", String(baseSpeed));
  html.replace("{{MAXSPEED}}", String(maxSpeed));
  html.replace("{{TURNSPEED}}", String(turnSpeed));
  html.replace("{{TURN90}}", String(turn90Speed));
  html.replace("{{MAJU}}", String(majuMs));
  html.replace("{{MUNDUR}}", String(mundurMs));
  html.replace("{{BELOK90MS}}", String(belok90Ms));
  html.replace("{{PUTARBALIKMS}}", String(putarBalikMs));
  html.replace("{{KP}}", String(Kp, 2));
  html.replace("{{KI}}", String(Ki, 2));
  html.replace("{{KD}}", String(Kd, 2));
  html.replace("{{SSID}}", AP_SSID);
  html.replace("{{IP}}", WiFi.softAPIP().toString());

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html; charset=utf-8", html);
}

void handleModeNormal() {
  berhenti();
  modeDebug = false;
  manuverSudahDitangani = false;
  belokKananSudahDitangani = false;
  resetPIDState();
  Serial.println("Mode NORMAL aktif.");
  server.sendHeader("Location", "/");
  server.send(303, "text/plain; charset=utf-8", "");
}

void handleModeDebug() {
  modeDebug = true;
  semuaHitamCount = 0;
  belokKananCount = 0;
  berhenti();
  resetPIDState();
  Serial.println("Mode DEBUG aktif: motor berhenti, sensor tetap dibaca.");
  Serial.println("Counter semua-hitam dan belok-kanan di-reset ke 0.");
  server.sendHeader("Location", "/");
  server.send(303, "text/plain; charset=utf-8", "");
}

void handleStatus() {
  String json;
  json.reserve(224);
  json += "{\"mode\":\"";
  json += modeDebug ? "debug" : "normal";
  json += "\",\"sensor\":[";
  for (int i = 0; i < 4; i++) {
    if (i > 0) json += ",";
    json += sensor[i];
  }
  json += "],\"error\":";
  json += error;
  json += ",\"pwmL\":";
  json += pwmKiri;
  json += ",\"pwmR\":";
  json += pwmKanan;
  json += ",\"allBlack\":";
  json += semuaHitamCount;
  json += ",\"allBlackMax\":";
  json += BATAS_MANUVER_SEMUA_HITAM;
  json += ",\"belokKanan\":";
  json += belokKananCount;
  json += ",\"belokKananMax\":";
  json += BATAS_BELOK_KANAN;
  json += "}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json; charset=utf-8", json);
}

void handleSave() {
  bool lengkap = server.hasArg("speed") && server.hasArg("maxspeed") &&
                 server.hasArg("turnspeed") && server.hasArg("maju") &&
                 server.hasArg("kp") && server.hasArg("ki") && server.hasArg("kd");

  if (!lengkap) {
    kirimRedirect("error");
    return;
  }

  long speed = server.arg("speed").toInt();
  long maxSpd = server.arg("maxspeed").toInt();
  long turnSpd = server.arg("turnspeed").toInt();
  // Tetap kompatibel dengan halaman lama yang belum punya field turn90.
  long turn90Spd = server.hasArg("turn90") ? server.arg("turn90").toInt() : turn90Speed;
  long maju = server.arg("maju").toInt();
  long mundur = server.hasArg("mundur") ? server.arg("mundur").toInt() : mundurMs;
  long belok90 = server.hasArg("belok90") ? server.arg("belok90").toInt() : belok90Ms;
  long putar = server.hasArg("putarbalik") ? server.arg("putarbalik").toInt() : putarBalikMs;
  float kp = server.arg("kp").toFloat();
  float ki = server.arg("ki").toFloat();
  float kd = server.arg("kd").toFloat();

  bool valid = (speed >= 0 && speed <= PWM_MAX) &&
               (maxSpd >= 0 && maxSpd <= PWM_MAX) &&
               (turnSpd >= 0 && turnSpd <= PWM_MAX) &&
               (turn90Spd >= 0 && turn90Spd <= PWM_MAX) &&
               (maju >= 0 && maju <= MAJU_MS_MAX) &&
               (mundur >= 0 && mundur <= MUNDUR_MS_MAX) &&
               (belok90 >= 0 && belok90 <= TURN_MS_MAX) &&
               (putar >= 0 && putar <= TURN_MS_MAX) &&
               pidValid(kp) && pidValid(ki) && pidValid(kd);

  if (!valid) {
    kirimRedirect("error");
    return;
  }

  Konfigurasi baru;
  baru.magic = CONFIG_MAGIC;
  baru.versi = CONFIG_VERSION;
  baru.baseSpeed = (uint16_t)speed;
  baru.maxSpeed = (uint16_t)maxSpd;
  baru.reserved = 0;
  baru.kp = kp;
  baru.ki = ki;
  baru.kd = kd;

  PengaturanManuver baruManuver;
  baruManuver.magic = MANEUVER_MAGIC;
  baruManuver.versi = MANEUVER_VERSION;
  baruManuver.turnSpeed = (uint16_t)turnSpd;
  baruManuver.majuMs = (uint16_t)maju;
  baruManuver.turn90Speed = (uint16_t)turn90Spd;
  baruManuver.mundurMs = (uint16_t)mundur;
  baruManuver.belok90Ms = (uint16_t)belok90;
  baruManuver.putarBalikMs = (uint16_t)putar;

  bool berhasil = simpanKonfigurasi(baru);
  if (berhasil) {
    berhasil = simpanManuver(baruManuver);
  }

  kirimRedirect(berhasil ? "saved" : "error");
}

void kirimRedirect(const char *status) {
  String url = "/?status=";
  url += status;
  server.sendHeader("Location", url);
  server.send(303, "text/plain; charset=utf-8", "");
}

// ============================================================
//          FUNGSI ULTRASONIK (UNTUK TAHAP BERIKUTNYA)
// ============================================================
// Belum dipanggil di loop(). Akan dipakai saat obstacle evasion dibuat.
int bacaJarakCM(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // Timeout 30 ms (sekitar 5 meter)
  long durasi = pulseIn(echoPin, HIGH, 30000);

  if (durasi == 0) {
    return 400; // Tidak ada pantulan, anggap jauh
  }

  return (int)(durasi * 0.034 / 2);
}
