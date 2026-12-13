/*
 * ============================================================
 *  LINE FOLLOWER PID - ESP32
 * ============================================================
 *  Berdasarkan gaya kontrol teman (PID diskrit + LEDC 10-bit),
 *  disesuaikan dengan hardware milik project ini:
 *  - 4 sensor garis TCRT5000 (bukan 3)
 *  - Pin motor dan sensor sesuai wiring project ini
 *  - Web interface untuk atur PID/kecepatan + simpan EEPROM
 *  - Sensor ultrasonik: depan untuk obstacle, kiri/kanan untuk wall follower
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
// Depan: deteksi obstacle. Kiri & kanan: wall follower (bergantian).
// ECHO 5V harus diturunkan ke 3.3V (pembagi tegangan 1k & 2k).
const int TRIG_DEPAN = 18;
const int ECHO_DEPAN = 19;

const int TRIG_KIRI = 4;
const int ECHO_KIRI = 2;

const int TRIG_KANAN = 21;
const int ECHO_KANAN = 22;

// Nilai sentinel saat sensor tidak menerima pantulan.
const int JARAK_TIDAK_ADA_CM = 400;

// ==================== PENGATURAN PWM ESP32 ====================
const int PWM_FREQ = 1000;
const int PWM_RES = 10;   // 0 - 1023
const int PWM_MAX = 1023;

// ==================== NILAI DEFAULT ====================
const int DEFAULT_BASE_SPEED = 560;  // 0-1023
const int DEFAULT_MAX_SPEED = 1023;  // 0-1023
const int DEFAULT_TURN_SPEED = 800;  // kecepatan putar balik semua-hitam
const int DEFAULT_TURN90_SPEED = 800; // kecepatan belok kanan 90 derajat
const int DEFAULT_MAJU_MS = 400;     // durasi maju manuver hitam ke-1
const int DEFAULT_MAJU2_MS = 400;    // durasi maju manuver hitam ke-2+
const int DEFAULT_MUNDUR_MS = 200;   // durasi mundur manuver hitam ke-1
const int DEFAULT_MUNDUR2_MS = 200;  // durasi mundur manuver hitam ke-2+
const int DEFAULT_PUTAR_BALIK_MS = 600;  // durasi putar balik manuver hitam ke-1
const int DEFAULT_PUTAR_BALIK2_MS = 600; // durasi putar balik manuver hitam ke-2+
const int DEFAULT_BELOK90_MS = 300;  // durasi belok kanan 90 derajat
const int MAJU_MS_MAX = 3000;        // batas aman durasi maju
const int MUNDUR_MS_MAX = 3000;      // batas aman durasi mundur
const int TURN_MS_MAX = 3000;        // batas aman durasi putar
// Setiap area semua-hitam yang ada objek di depannya menjalankan manuver
// maju/mundur/putar balik. Manuver PERTAMA diakhiri belok kanan mulus;
// manuver kedua dan seterusnya berhenti setelah putar balik.
// Counter dibatasi agar tidak terjadi manuver tanpa henti.
const int BATAS_MANUVER_SEMUA_HITAM = 4;

// Belok kanan mulus setelah putar balik, hanya untuk manuver pertama.
const bool BELOK_KANAN_SETELAH_MANEUVER_AKTIF = true;
const int BELOK_SETELAH_MANEUVER_MULT = 2;
// PWM roda dalam saat arc. 0 = roda dalam berhenti (arc paling tajam);
// isi misalnya 100-200 agar roda dalam tetap maju pelan.
const int BELOK_SETELAH_MANEUVER_INNER_PWM = 0;
const int BATAS_BELOK_KANAN = 1;         // maksimal belok kanan 90° per sesi
// Mode pola 3 sensor kanan hitam:
// false = ditangani PID line follower biasa (belok kanan mulus).
// true  = pola 3 kanan pertama memutar 90° open-loop seperti versi lama.
const bool BELOK_KANAN_90_AKTIF = false;
const float DEFAULT_KP = 140.0;
const float DEFAULT_KI = 0.0;
const float DEFAULT_KD = 600.0;

// ==================== DEFAULT OBSTACLE & WALL FOLLOWER ====================
const int DEFAULT_OBSTACLE_CM = 20;          // ambang deteksi obstacle depan
const int DEFAULT_OBSTACLE_TURN_MS = 300;    // durasi belok obstacle (kanan/kiri)
const int DEFAULT_OBSTACLE_TURN_SPEED = 800; // kecepatan belok obstacle
const int DEFAULT_OBSTACLE_COOLDOWN_MS = 300; // jeda sebelum deteksi berikutnya
const int DEFAULT_WALL_BASE_SPEED = 450;     // kecepatan maju wall follower
const int DEFAULT_WALL_TARGET_CM = 20;       // jarak target ke dinding kiri/kanan
const int DEFAULT_WALL_MAX_CM = 100;         // jarak maksimum dinding dianggap ada
const float DEFAULT_KP_WALL = 30.0;
const float DEFAULT_KI_WALL = 0.0;
const float DEFAULT_KD_WALL = 80.0;

// Batas validasi pengaturan obstacle/dinding.
const int OBSTACLE_CM_MIN = 2;
const int OBSTACLE_CM_MAX = 200;
const int OBSTACLE_TURN_MS_MAX = 3000;
const int OBSTACLE_COOLDOWN_MS_MAX = 5000;
const int WALL_TARGET_CM_MIN = 2;
const int WALL_TARGET_CM_MAX = 200;
const int WALL_MAX_CM_MIN = 5;
const int WALL_MAX_CM_MAX = 400;
const int OBSTACLE_READ_INTERVAL_MS = 60;
// Ada 4 objek yang polanya bisa diatur dari web. Bit 0..3 mewakili objek
// ke-1..ke-4; bit 1 = dianggap obstacle. Pola berulang setiap 4 objek.
const int OBJEK_JUMLAH = 4;
const uint8_t DEFAULT_POLA_OBJEK = 0x09; // objek 1 & 4 obstacle (0b1001)
// Objek dianggap sudah lewat setelah tidak terlihat selama ini.
const int OBJEK_CLEAR_MS = 250;
// Histeresis jarak agar satu objek tidak terhitung berkali-kali.
const int OBSTACLE_HYSTERESIS_CM = 5;
// HC-SR04 butuh jeda sekitar 60 ms antar ping. Membaca terlalu cepat bisa
// menghasilkan echo palsu (jarak kecil) sehingga koreksi wall follower salah.
const int WALL_READ_INTERVAL_MS = 60;
const int DEBUG_ULTRASONIC_GAP_MS = 60;
// Saat dinding aktif tiba-tiba hilang (misalnya tembok berbelok tajam),
// robot berbelok ke sisi dinding itu untuk mencari garis/dinding baru.
const int WALL_LOST_CONFIRM_READS = 2; // 2 x 60 ms agar tidak terpicu noise
const int WALL_LOST_TURN_MS = 1200;    // batas aman putaran pencarian
// Saat dinding hilang dan robot belok ke sisi dinding, roda dalam tetap
// bergerak maju pelan (wallBaseSpeed / pembagi), tidak berhenti/mundur.
const int WALL_LOST_INNER_DIV = 4;
const float WALL_INTEGRAL_MAX = 100.0;
const int WALL_PID_LIMIT = 400;
const int WALL_LINE_ARM_MS = 100;

// ==================== NILAI AKTIF (BISA DIUBAH DARI WEB) ====================
int baseSpeed = DEFAULT_BASE_SPEED;
int maxSpeed = DEFAULT_MAX_SPEED;
int turnSpeed = DEFAULT_TURN_SPEED;
int turn90Speed = DEFAULT_TURN90_SPEED;
int majuMs = DEFAULT_MAJU_MS;
int maju2Ms = DEFAULT_MAJU2_MS;
int mundurMs = DEFAULT_MUNDUR_MS;
int mundur2Ms = DEFAULT_MUNDUR2_MS;
int putarBalikMs = DEFAULT_PUTAR_BALIK_MS;
int putarBalik2Ms = DEFAULT_PUTAR_BALIK2_MS;
int belok90Ms = DEFAULT_BELOK90_MS;
float Kp = DEFAULT_KP;
float Ki = DEFAULT_KI;
float Kd = DEFAULT_KD;

// Nilai aktif obstacle & wall follower (bisa diubah dari web).
int obstacleCm = DEFAULT_OBSTACLE_CM;
int obstacleTurnMs = DEFAULT_OBSTACLE_TURN_MS;
int obstacleTurnSpeed = DEFAULT_OBSTACLE_TURN_SPEED;
int obstacleCooldownMs = DEFAULT_OBSTACLE_COOLDOWN_MS;
int wallBaseSpeed = DEFAULT_WALL_BASE_SPEED;
int wallTargetCm = DEFAULT_WALL_TARGET_CM;
int wallMaxCm = DEFAULT_WALL_MAX_CM;
float KpWall = DEFAULT_KP_WALL;
float KiWall = DEFAULT_KI_WALL;
float KdWall = DEFAULT_KD_WALL;

// ==================== KONFIGURASI EEPROM ====================
const uint32_t CONFIG_MAGIC = 0x4C465049; // "LFPI"
const uint16_t CONFIG_VERSION = 2;        // bump versi karena struktur berubah
const int EEPROM_SIZE = 128;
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
const uint16_t MANEUVER_VERSION = 6;

struct PengaturanManuver {
  uint32_t magic;
  uint16_t versi;
  uint16_t turnSpeed;
  uint16_t majuMs;
  uint16_t turn90Speed;
  uint16_t mundurMs;
  uint16_t belok90Ms;
  uint16_t putarBalikMs;  // manuver hitam ke-1
  uint16_t putarBalik2Ms; // manuver hitam ke-2 dan seterusnya
  uint16_t maju2Ms;       // manuver hitam ke-2 dan seterusnya
  uint16_t mundur2Ms;     // manuver hitam ke-2 dan seterusnya
};

// Pengaturan obstacle dan wall follower disimpan terpisah agar nilai
// line follower/manuver yang sudah ada tidak hilang.
const int EEPROM_ADDR_DINDING = 64;
const uint32_t WALL_MAGIC = 0x57414C4C; // "WALL"
const uint16_t WALL_VERSION = 1;

struct PengaturanDinding {
  uint32_t magic;
  uint16_t versi;
  uint16_t obstacleCm;
  uint16_t obstacleTurnMs;
  uint16_t obstacleTurnSpeed;
  uint16_t wallBaseSpeed;
  uint16_t wallTargetCm;
  uint16_t wallMaxCm;
  uint16_t obstacleCooldownMs;
  float kp;
  float ki;
  float kd;
};

// Pola 4 objek disimpan terpisah agar layout konfigurasi lain tidak berubah.
const int EEPROM_ADDR_POLA = 96;
const uint32_t POLA_MAGIC = 0x504F4C41; // "POLA"
const uint16_t POLA_VERSION = 1;

struct PengaturanPola {
  uint32_t magic;
  uint16_t versi;
  uint8_t pola;     // bit 0..3 = objek 1..4, bit 1 = obstacle
  uint8_t reserved;
};

// Jaga agar layout EEPROM tidak berubah tanpa sengaja.
static_assert(sizeof(Konfigurasi) == 24, "Layout EEPROM konfigurasi harus 24 byte");
static_assert(sizeof(PengaturanManuver) == 24, "Layout EEPROM manuver harus 24 byte");
static_assert(sizeof(PengaturanDinding) == 32, "Layout EEPROM dinding harus 32 byte");
static_assert(sizeof(PengaturanPola) == 8, "Layout EEPROM pola objek harus 8 byte");
static_assert(EEPROM_ADDR_DINDING + sizeof(PengaturanDinding) <= EEPROM_SIZE,
              "Pengaturan dinding melebihi ukuran EEPROM");
static_assert(EEPROM_ADDR_POLA + sizeof(PengaturanPola) <= EEPROM_SIZE,
              "Pengaturan pola objek melebihi ukuran EEPROM");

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
bool manuverHitamSudahDitangani = false;

// Jumlah manuver semua-hitam yang sudah dijalankan pada sesi ini.
// Dibatasi BATAS_MANUVER_SEMUA_HITAM dan di-reset lewat tombol Mode Debug.
int semuaHitamCount = 0;

// Mencegah belokan 90 derajat terpicu berulang saat pola 3 sensor kanan
// masih terbaca. Akan aktif lagi setelah pola tersebut hilang.
bool belokKananSudahDitangani = false;

// Jumlah belokan kanan 90° yang sudah dijalankan pada sesi ini.
// Dibatasi BATAS_BELOK_KANAN dan di-reset lewat tombol Mode Debug.
int belokKananCount = 0;

// ==================== STATE OBSTACLE & WALL FOLLOWER ====================
enum ModeRobot {
  ROBOT_LINE,
  ROBOT_WALL,
  ROBOT_OBSTACLE
};

// Sisi dinding yang sedang diikuti. Nilai parameter wall follower sama untuk
// kedua sisi; hanya sensor dan arah koreksi yang dibalik.
enum SisiDinding {
  DINDING_KIRI,
  DINDING_KANAN
};

ModeRobot modeRobot = ROBOT_LINE;
SisiDinding sisiDindingAktif = DINDING_KIRI;

// Obstacle pertama memakai dinding kiri, obstacle berikutnya bergantian
// kanan/kiri. Counter ini hanya runtime dan di-reset lewat Mode Debug.
int obstacleDilewatiCount = 0;

// PID wall follower terpisah dari PID line follower.
float wallError = 0;
float wallLastError = 0;
float wallIntegral = 0;
bool wallPrevValid = false;

// Jarak ultrasonik terakhir (cm). JARAK_TIDAK_ADA_CM = tidak ada pantulan.
int jarakDepanCm = JARAK_TIDAK_ADA_CM;
int jarakKiriCm = JARAK_TIDAK_ADA_CM;
int jarakKananCm = JARAK_TIDAK_ADA_CM;

unsigned long waktuCekObstacle = 0;
unsigned long waktuObstacleTerakhir = 0;
int deteksiObstacleBerturut = 0;

// Counter dan latch deteksi objek depan. Satu objek dihitung sekali sampai
// objek tersebut benar-benar lewat (jarak kembali jauh selama OBJEK_CLEAR_MS).
int objekDeteksiCount = 0;
bool objekTerlihat = false;
unsigned long waktuObjekJauh = 0;

// Pola objek aktif (bit 0..3). Bisa diubah dari web dan disimpan di EEPROM.
uint8_t polaObjek = DEFAULT_POLA_OBJEK;

// Jadwal pembacaan sensor ultrasonik wall follower. Dipisah agar sensor
// tidak diping terlalu cepat (HC-SR04 butuh ~60 ms antar pengukuran).
unsigned long waktuBacaWall = 0;
bool wallPerluBaca = true;

// Deteksi dinding hilang. Jika dinding pernah terlihat lalu hilang, robot
// berbelok ke sisi dinding untuk mengikuti tikungan tajam atau menemukan
// garis. Debounce mencegah noise ultrasonik memicu putaran.
bool wallPernahTerlihat = false;
int wallHilangBerturut = 0;
unsigned long wallHilangSejak = 0;

// Supaya robot tidak langsung kembali ke line mode saat garis lama masih
// terbaca setelah berbelok obstacle. Wall mode "disiapkan" setelah semua
// sensor garis sempat putih selama WALL_LINE_ARM_MS.
bool wallLineArmed = false;
unsigned long wallLineWhiteSince = 0;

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
void muatDinding();
bool simpanDinding(const PengaturanDinding &d);
bool bacaDinding(PengaturanDinding &d);
bool tulisDinding(const PengaturanDinding &d);
void isiDefaultDinding(PengaturanDinding &d);
void terapkanDinding(const PengaturanDinding &d);
bool dindingValid(const PengaturanDinding &d);
void muatPola();
bool simpanPola(const PengaturanPola &p);
bool bacaPola(PengaturanPola &p);
bool tulisPola(const PengaturanPola &p);
void isiDefaultPola(PengaturanPola &p);
void terapkanPola(const PengaturanPola &p);
bool polaValid(const PengaturanPola &p);
String labelPolaObjek();
bool pidValid(float nilai);
void mulaiWebServer();
void handleRoot();
void handleSave();
void handleStatus();
void handleModeNormal();
void handleModeDebug();
void handleTestWallKiri();
void handleTestWallKanan();
void kirimRedirect(const char *status);
void resetPIDState();
void resetWallPIDState();
void bacaSensorGaris();
int hitungError();
void setMotor(int speedKiri, int speedKanan);
void berhenti();
void manuverSemuaHitam();
void belokKananMulusSetelahManuver();
void belokKanan90();
void belokObstacle90(bool keKanan);
bool cekObstacleDepan();
void tanganiObstacle();
void jalankanWallFollower();
const char *namaModeRobot();
const char *namaSisiDinding();
void cetakDebug();
int bacaJarakCM(int trigPin, int echoPin, unsigned long timeoutUs = 20000);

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

  // Sensor ultrasonik: depan untuk obstacle, kiri/kanan untuk wall follower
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

  // 2. Mode debug: motor tetap berhenti, sensor garis & ultrasonik dibaca
  if (modeDebug) {
    error = hitungError();
    berhenti();
    // Beri jeda antar sensor agar ping HC-SR04 tidak saling mengganggu.
    jarakDepanCm = bacaJarakCM(TRIG_DEPAN, ECHO_DEPAN);
    delay(DEBUG_ULTRASONIC_GAP_MS);
    jarakKiriCm = bacaJarakCM(TRIG_KIRI, ECHO_KIRI);
    delay(DEBUG_ULTRASONIC_GAP_MS);
    jarakKananCm = bacaJarakCM(TRIG_KANAN, ECHO_KANAN);
    cetakDebug();
    delay(20);
    return;
  }

  // 3. Wall follower: kembali ke line saat minimal 1 sensor garis hitam.
  if (modeRobot == ROBOT_WALL) {
    bool adaGaris = sensor[0] || sensor[1] || sensor[2] || sensor[3];
    bool semuaPutih = !sensor[0] && !sensor[1] && !sensor[2] && !sensor[3];

    if (!wallLineArmed) {
      // Tunggu sampai garis lama benar-benar lepas agar robot tidak langsung
      // kembali ke line mode setelah berbelok obstacle.
      if (semuaPutih) {
        if (wallLineWhiteSince == 0) wallLineWhiteSince = millis();
        if (millis() - wallLineWhiteSince >= (unsigned long)WALL_LINE_ARM_MS) {
          wallLineArmed = true;
        }
      } else {
        wallLineWhiteSince = 0;
      }
    } else if (adaGaris) {
      Serial.println("Garis terdeteksi -> kembali ke line follower.");
      modeRobot = ROBOT_LINE;
      resetPIDState();
      resetWallPIDState();
      waktuObstacleTerakhir = millis();
      deteksiObstacleBerturut = 0;
      // Lanjut ke logika line follower di bawah.
    }

    if (modeRobot == ROBOT_WALL) {
      jalankanWallFollower();
      cetakDebug();
      delay(10);
      return;
    }
  }

  // 4. Cek obstacle depan sekali per loop (line mode).
  bool adaObstacle = (modeRobot == ROBOT_LINE) && cekObstacleDepan();

  // 5. Pola sensor khusus.
  bool semuaHitam = sensor[0] && sensor[1] && sensor[2] && sensor[3];
  bool tigaKanan = !sensor[0] && sensor[1] && sensor[2] && sensor[3];

  // Penanda belok kanan hanya berlaku selama pola 3 kanan masih terbaca.
  // Reset di awal loop agar tetap ter-reset walaupun cabang lain (misalnya
  // 3 sensor kiri) sempat mengambil alih.
  if (!tigaKanan) {
    belokKananSudahDitangani = false;
  }

  // 5a. Setiap area semua-hitam dievaluasi sekali. Jika ada objek di depan,
  // jalankan manuver maju, mundur, putar balik (tanpa belok kanan).
  if (semuaHitam) {
    // Tunggu pembacaan ultrasonik yang masih segar agar area hitam tidak
    // habis saat sensor belum sempat membaca (misalnya baru lepas cooldown).
    bool jarakDepanSegar =
        (millis() - waktuCekObstacle <=
         (unsigned long)OBSTACLE_READ_INTERVAL_MS + 20);

    if (!manuverHitamSudahDitangani && jarakDepanSegar) {
      manuverHitamSudahDitangani = true;

      // Objek dianggap ada jika sensor depan membaca jarak valid <= obstacleCm.
      bool adaObjekDepan = (jarakDepanCm > 0 && jarakDepanCm <= obstacleCm);
      if (adaObjekDepan &&
          semuaHitamCount < BATAS_MANUVER_SEMUA_HITAM) {
        semuaHitamCount++;
        manuverSemuaHitam();
        return;
      }
    }
  } else {
    // Sudah keluar dari area hitam; area berikutnya boleh manuver lagi.
    manuverHitamSudahDitangani = false;
  }

  // 6. Obstacle depan normal. Saat masih berada di area hitam yang sudah
  // ditangani, jangan picu obstacle avoidance agar tidak terjadi manuver ganda.
  if (modeRobot == ROBOT_LINE && adaObstacle) {
    bool sedangDiAreaHitam = semuaHitam && manuverHitamSudahDitangani;
    if (!sedangDiAreaHitam) {
      tanganiObstacle();
      return;
    }
  }

  // 7. Tiga sensor kiri hitam (S1, S2, S3) -> tetap lurus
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

  // 8. Tiga sensor kanan hitam (S2, S3, S4).
  // Default: tangani dengan PID line follower agar robot berbelok kanan
  // secara mulus. Mode putar 90° hanya aktif jika BELOK_KANAN_90_AKTIF=true.
  if (BELOK_KANAN_90_AKTIF && tigaKanan && !belokKananSudahDitangani) {
    belokKananSudahDitangani = true;

    // Batasi belok kanan 90° hanya satu kali per sesi. Setelah itu,
    // pola 3 kanan ditangani oleh PID biasa.
    if (belokKananCount < BATAS_BELOK_KANAN) {
      belokKananCount++;
      belokKanan90();
      return;
    }
  }

  // Saat masuk pola 3 kanan, error melompat ke +2. Samakan lastError agar
  // suku derivative tidak memberi sentakan awal yang terlalu keras. Setelah
  // itu PID berjalan normal dan robot berbelok kanan secara bertahap.
  if (tigaKanan &&
      (!BELOK_KANAN_90_AKTIF || belokKananCount >= BATAS_BELOK_KANAN) &&
      lastError != 2) {
    lastError = 2;
    integral = 0;
  }

  // 9. Hitung error posisi garis
  error = hitungError();

  // 10. Kalkulasi PID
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

// Reset PID wall follower dan state deteksi garis untuk mode dinding.
void resetWallPIDState() {
  wallError = 0;
  wallLastError = 0;
  wallIntegral = 0;
  wallPrevValid = false;
  wallLineArmed = false;
  wallLineWhiteSince = 0;
  jarakKiriCm = JARAK_TIDAK_ADA_CM;
  jarakKananCm = JARAK_TIDAK_ADA_CM;
  wallPerluBaca = true;
  wallPernahTerlihat = false;
  wallHilangBerturut = 0;
  wallHilangSejak = 0;
}

// ============================================================
//          MANUVER SEMUA SENSOR HITAM
// ============================================================
void manuverSemuaHitam() {
  int durasiMaju = (semuaHitamCount == 1) ? majuMs : maju2Ms;
  int durasiMundur = (semuaHitamCount == 1) ? mundurMs : mundur2Ms;
  int durasiPutar = (semuaHitamCount == 1) ? putarBalikMs : putarBalik2Ms;

  Serial.print("Semua sensor hitam -> maju ");
  Serial.print(durasiMaju);
  Serial.print(" ms, mundur ");
  Serial.print(durasiMundur);
  Serial.print(" ms, lalu putar balik ");
  Serial.print(durasiPutar);
  Serial.println(" ms");

  // 1. Maju lurus sebentar. Karena tidak ada encoder, "jarak" diatur
  //    sebagai durasi waktu pada kecepatan dasar.
  if (durasiMaju > 0) {
    setMotor(baseSpeed, baseSpeed);
    unsigned long mulaiMaju = millis();
    while (millis() - mulaiMaju < (unsigned long)durasiMaju) {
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
  if (durasiMundur > 0) {
    setMotor(-baseSpeed, -baseSpeed);
    unsigned long mulaiMundur = millis();
    while (millis() - mulaiMundur < (unsigned long)durasiMundur) {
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

  // 4. Putar balik dengan durasi tetap. Tidak mencari garis; durasi
  //    dikalibrasi terpisah untuk manuver ke-1 dan ke-2+.
  if (durasiPutar > 0) {
    setMotor(turnSpeed, -turnSpeed);
    unsigned long mulaiPutar = millis();
    while (millis() - mulaiPutar < (unsigned long)durasiPutar) {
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

  // Hanya manuver PERTAMA yang diakhiri belok kanan mulus.
  // Manuver kedua dan seterusnya berhenti setelah putar balik.
  if (BELOK_KANAN_SETELAH_MANEUVER_AKTIF && semuaHitamCount == 1) {
    belokKananMulusSetelahManuver();
  }

  // Objek yang memicu manuver ini sudah dianggap ditangani. Cegah obstacle
  // avoidance langsung terpicu lagi oleh objek yang sama setelah manuver.
  objekTerlihat = true;
  waktuObjekJauh = 0;
  deteksiObstacleBerturut = 0;
  waktuObstacleTerakhir = millis();
}

// ============================================================
//   BELOK KANAN MULUS SETELAH PUTAR BALIK MANUVER PERTAMA
// ============================================================
void belokKananMulusSetelahManuver() {
  int total = belok90Ms * BELOK_SETELAH_MANEUVER_MULT;
  Serial.printf("Manuver hitam pertama -> belok kanan mulus (speed %d, durasi %d ms)\n",
                turn90Speed, total);

  if (total <= 0 || turn90Speed <= 0) {
    resetPIDState();
    return;
  }

  int ramp = total / 6;
  if (ramp > 100) ramp = 100;
  if (ramp < 10) ramp = 10;
  int hold = total - 2 * ramp;
  if (hold < 0) {
    ramp = total / 2;
    hold = 0;
  }
  if (ramp < 1) ramp = 1;

  // Naikkan kecepatan bertahap agar tidak menyentak.
  for (int t = 0; t < ramp; t += 5) {
    int pwm = (int)((long)turn90Speed * t / ramp);
    int pwmDalam = (int)((long)BELOK_SETELAH_MANEUVER_INNER_PWM * t / ramp);
    setMotor(pwm, pwmDalam); // belok kanan: roda kiri lebih cepat
    server.handleClient();
    if (modeDebug) {
      berhenti();
      resetPIDState();
      return;
    }
    delay(5);
  }

  // Tahan kecepatan penuh.
  unsigned long mulai = millis();
  while (millis() - mulai < (unsigned long)hold) {
    setMotor(turn90Speed, BELOK_SETELAH_MANEUVER_INNER_PWM);
    server.handleClient();
    if (modeDebug) {
      berhenti();
      resetPIDState();
      return;
    }
    delay(5);
  }

  // Turunkan kecepatan bertahap agar berhenti halus.
  for (int t = ramp; t > 0; t -= 5) {
    int pwm = (int)((long)turn90Speed * t / ramp);
    int pwmDalam = (int)((long)BELOK_SETELAH_MANEUVER_INNER_PWM * t / ramp);
    setMotor(pwm, pwmDalam);
    server.handleClient();
    if (modeDebug) {
      berhenti();
      resetPIDState();
      return;
    }
    delay(5);
  }

  berhenti();
  delay(100);
  resetPIDState();
  lastKnownDirection = 1;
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
//          BELOK 90 DERAJAT (OBSTACLE)
// ============================================================
void belokObstacle90(bool keKanan) {
  Serial.printf("Obstacle: belok %s (speed %d, durasi %d ms)\n",
                keKanan ? "kanan" : "kiri", obstacleTurnSpeed, obstacleTurnMs);

  // Putar di tempat dengan durasi tetap. Parameter ini terpisah dari belok
  // 90 derajat saat deteksi garis (turn90Speed/belok90Ms). Arah putar
  // disesuaikan dengan sisi dinding yang akan diikuti:
  // - dinding kiri  -> belok kanan, obstacle ada di kiri robot
  // - dinding kanan -> belok kiri,  obstacle ada di kanan robot
  int arah = keKanan ? 1 : -1;

  if (obstacleTurnMs > 0) {
    setMotor(arah * obstacleTurnSpeed, -arah * obstacleTurnSpeed);
    unsigned long mulai = millis();
    while (millis() - mulai < (unsigned long)obstacleTurnMs) {
      server.handleClient();
      if (modeDebug || modeRobot != ROBOT_OBSTACLE) {
        berhenti();
        return;
      }
      delay(5);
    }

    setMotor(-arah * obstacleTurnSpeed / 2, arah * obstacleTurnSpeed / 2);
    delay(50);
  }

  berhenti();
  delay(100);
}

// ============================================================
//          DETEKSI OBSTACLE DEPAN
// ============================================================
bool cekObstacleDepan() {
  unsigned long sekarang = millis();

  // Jeda setelah obstacle terakhir agar robot tidak langsung memicu
  // obstacle berikutnya saat masih berputar/menjauh.
  if (sekarang - waktuObstacleTerakhir < (unsigned long)obstacleCooldownMs) {
    deteksiObstacleBerturut = 0;
    return false;
  }

  // Batasi pembacaan ultrasonik agar loop line follower tidak terlalu lambat.
  if (sekarang - waktuCekObstacle < (unsigned long)OBSTACLE_READ_INTERVAL_MS) {
    return false;
  }
  waktuCekObstacle = sekarang;

  int jarak = bacaJarakCM(TRIG_DEPAN, ECHO_DEPAN);
  jarakDepanCm = jarak;

  bool dekat = (jarak > 0 && jarak <= obstacleCm);
  bool masihAda = (jarak > 0 && jarak <= obstacleCm + OBSTACLE_HYSTERESIS_CM);

  if (dekat) {
    if (!objekTerlihat) {
      // Perlu dua pembacaan berturut-turut agar noise tidak memicu hitungan.
      deteksiObstacleBerturut++;
      if (deteksiObstacleBerturut >= 2) {
        deteksiObstacleBerturut = 0;
        objekTerlihat = true;
        waktuObjekJauh = 0;
        objekDeteksiCount++;

        // Pola 4 objek: bit 0..3 menentukan objek mana yang dianggap
        // obstacle. Setelah objek ke-4, pola berulang dari objek ke-1.
        int indexPola = (objekDeteksiCount - 1) % OBJEK_JUMLAH;
        bool dianggapObstacle = (polaObjek & (1 << indexPola)) != 0;
        Serial.printf("Objek terdeteksi ke-%d (pola %s) -> %s\n",
                      objekDeteksiCount,
                      labelPolaObjek().c_str(),
                      dianggapObstacle ? "OBSTACLE" : "diabaikan");

        return dianggapObstacle;
      }
    }

    // Objek yang sama masih terlihat; jangan hitung ulang.
    return false;
  }

  // Objek tidak lagi berada di ambang deteksi.
  deteksiObstacleBerturut = 0;

  if (objekTerlihat) {
    if (masihAda) {
      // Masih dalam zona histeresis, anggap objek yang sama.
      waktuObjekJauh = 0;
    } else {
      // Tunggu objek benar-benar lewat sebelum siap menghitung objek baru.
      if (waktuObjekJauh == 0) {
        waktuObjekJauh = sekarang;
      } else if (sekarang - waktuObjekJauh >= (unsigned long)OBJEK_CLEAR_MS) {
        objekTerlihat = false;
        waktuObjekJauh = 0;
        Serial.println("Objek sudah lewat, siap mendeteksi objek berikutnya.");
      }
    }
  }

  return false;
}

void tanganiObstacle() {
  // Obstacle pertama -> dinding kiri (belok kanan).
  // Obstacle kedua dan seterusnya bergantian -> dinding kanan (belok kiri).
  SisiDinding sisi = (obstacleDilewatiCount % 2 == 0) ? DINDING_KIRI : DINDING_KANAN;
  sisiDindingAktif = sisi;
  bool belokKeKanan = (sisi == DINDING_KIRI);

  Serial.printf("Obstacle depan %d cm -> berhenti, belok %s 90, wall follower %s.\n",
                jarakDepanCm, belokKeKanan ? "kanan" : "kiri",
                sisi == DINDING_KIRI ? "kiri" : "kanan");

  modeRobot = ROBOT_OBSTACLE;
  berhenti();
  delay(250);

  belokObstacle90(belokKeKanan);

  // Batal jika Mode Debug atau mode lain (Normal/Test Wall) dipilih saat
  // berbelok. Jangan paksa kembali ke LINE jika user sudah memilih mode lain.
  if (modeDebug || modeRobot != ROBOT_OBSTACLE) {
    if (modeDebug) {
      modeRobot = ROBOT_LINE;
    }
    return;
  }

  // Baru dihitung setelah obstacle berhasil dilewati, sehingga kalau
  // dibatalkan urutan sisi dinding tidak melompat.
  obstacleDilewatiCount++;

  // Latch objek tetap aktif sampai objek ini benar-benar lewat. Ini mencegah
  // objek yang sama terhitung ulang kalau hasil belokan masih menghadapnya.
  jarakDepanCm = JARAK_TIDAK_ADA_CM;

  modeRobot = ROBOT_WALL;
  resetPIDState();
  resetWallPIDState();
  waktuObstacleTerakhir = millis();
  deteksiObstacleBerturut = 0;
  Serial.printf("Wall follower aktif: mengikuti dinding %s. Kembali ke line saat ada sensor garis hitam.\n",
                sisi == DINDING_KIRI ? "kiri" : "kanan");
}

// ============================================================
//          WALL FOLLOWER PID (DINDING KIRI / KANAN)
// ============================================================
void jalankanWallFollower() {
  bool ikutiKanan = (sisiDindingAktif == DINDING_KANAN);

  // Ping ultrasonik maksimal tiap 60 ms. PID dan output motor hanya
  // diperbarui saat ada jarak baru, sehingga integral/derivative tidak
  // terakumulasi berkali-kali untuk satu pembacaan sensor.
  unsigned long sekarang = millis();
  if (!wallPerluBaca && sekarang - waktuBacaWall < (unsigned long)WALL_READ_INTERVAL_MS) {
    return;
  }
  wallPerluBaca = false;
  waktuBacaWall = sekarang;

  int jarak = ikutiKanan
      ? bacaJarakCM(TRIG_KANAN, ECHO_KANAN)
      : bacaJarakCM(TRIG_KIRI, ECHO_KIRI);

  if (ikutiKanan) {
    jarakKananCm = jarak;
  } else {
    jarakKiriCm = jarak;
  }

  // Dinding tidak terdeteksi. Jika sebelumnya sempat terlihat, berarti
  // kemungkinan tembok berbelok tajam ke sisi dinding. Robot berbelok ke
  // sisi itu (kiri untuk dinding kiri, kanan untuk dinding kanan) sampai
  // garis terdeteksi, dinding terlihat lagi, atau batas waktu habis.
  bool dindingAda = (jarak > 0 && jarak < JARAK_TIDAK_ADA_CM && jarak <= wallMaxCm);
  if (!dindingAda) {
    wallError = 0;
    wallLastError = 0;
    wallIntegral = 0;
    wallPrevValid = false;
    wallHilangBerturut++;

    // Tunggu beberapa pembacaan agar noise tidak langsung memicu putaran.
    if (wallHilangBerturut < WALL_LOST_CONFIRM_READS) {
      setMotor(wallBaseSpeed, wallBaseSpeed);
      return;
    }

    // Dinding belum pernah terlihat sejak masuk mode wall: jalan lurus
    // untuk mencari dinding, jangan berputar di tempat terbuka.
    if (!wallPernahTerlihat) {
      setMotor(wallBaseSpeed, wallBaseSpeed);
      return;
    }

    if (wallHilangSejak == 0) {
      wallHilangSejak = sekarang;
      Serial.printf("Dinding %s hilang -> belok %s mencari garis/dinding.\n",
                    ikutiKanan ? "kanan" : "kiri",
                    ikutiKanan ? "kanan" : "kiri");
    }

    if (sekarang - wallHilangSejak <= (unsigned long)WALL_LOST_TURN_MS) {
      // Belok mulus ke sisi dinding. Roda dalam tidak berhenti dan tidak
      // mundur: tetap maju pelan (wallBaseSpeed / WALL_LOST_INNER_DIV).
      int dalam = wallBaseSpeed / WALL_LOST_INNER_DIV;
      int luar = wallBaseSpeed;
      if (ikutiKanan) {
        setMotor(luar, dalam); // belok kanan: roda kanan tetap maju pelan
      } else {
        setMotor(dalam, luar); // belok kiri: roda kiri tetap maju pelan
      }
    } else {
      // Batas aman: jangan berputar terus-menerus di tempat terbuka.
      setMotor(wallBaseSpeed, wallBaseSpeed);
    }
    return;
  }

  // Dinding terlihat lagi: pulihkan state PID dan siap mengikuti dinding.
  wallPernahTerlihat = true;
  wallHilangBerturut = 0;
  wallHilangSejak = 0;

  // Error positif = terlalu jauh dari dinding yang diikuti.
  wallError = (float)jarak - (float)wallTargetCm;
  wallIntegral += wallError;
  wallIntegral = constrain(wallIntegral, -WALL_INTEGRAL_MAX, WALL_INTEGRAL_MAX);

  // Saat dinding baru terdeteksi lagi, derivative dibuat 0 agar tidak ada
  // lonjakan koreksi akibat perubahan jarak yang besar.
  float derivative = wallPrevValid ? (wallError - wallLastError) : 0.0;
  wallLastError = wallError;
  wallPrevValid = true;

  float pid = KpWall * wallError + KiWall * wallIntegral + KdWall * derivative;
  int pidLimit = min(WALL_PID_LIMIT, wallBaseSpeed);
  pid = constrain(pid, -(float)pidLimit, (float)pidLimit);

  // Arah koreksi dibalik untuk dinding kanan.
  // Kiri : error positif -> belok kiri (motor kiri lambat, kanan cepat).
  // Kanan: error positif -> belok kanan (motor kiri cepat, kanan lambat).
  int arahKoreksi = ikutiKanan ? 1 : -1;
  int left = wallBaseSpeed + arahKoreksi * (int)pid;
  int right = wallBaseSpeed - arahKoreksi * (int)pid;

  left = constrain(left, -maxSpeed, maxSpeed);
  right = constrain(right, -maxSpeed, maxSpeed);
  setMotor(left, right);
}

const char *namaModeRobot() {
  switch (modeRobot) {
    case ROBOT_WALL: return "WALL";
    case ROBOT_OBSTACLE: return "OBSTACLE";
    default: return "LINE";
  }
}

const char *namaSisiDinding() {
  return (sisiDindingAktif == DINDING_KANAN) ? "kanan" : "kiri";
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

  Serial.print(" | 3kanan: ");
  if (BELOK_KANAN_90_AKTIF) {
    Serial.print("90 ");
    Serial.print(belokKananCount);
    Serial.print("/");
    Serial.print(BATAS_BELOK_KANAN);
  } else {
    Serial.print("PID");
  }

  Serial.print(" | obstacle: ");
  Serial.print(obstacleDilewatiCount);
  Serial.print(" nextWall: ");
  Serial.print((obstacleDilewatiCount % 2 == 0) ? "KIRI" : "KANAN");

  Serial.print(" | objek: ");
  Serial.print(objekDeteksiCount);
  Serial.print(" pola: ");
  Serial.print(labelPolaObjek());
  Serial.print(" nextObjek: ");
  int indexBerikut = objekDeteksiCount % OBJEK_JUMLAH;
  Serial.print((polaObjek & (1 << indexBerikut)) ? "OBSTACLE" : "abaikan");

  Serial.print(" | robot: ");
  Serial.print(namaModeRobot());
  Serial.print(" | sisi: ");
  Serial.print(namaSisiDinding());
  Serial.print(" | depan: ");
  Serial.print(jarakDepanCm);
  Serial.print("cm kiri: ");
  Serial.print(jarakKiriCm);
  Serial.print("cm kanan: ");
  Serial.print(jarakKananCm);
  Serial.print("cm wallErr: ");
  Serial.print(wallError, 1);
  Serial.print(" wallCari: ");
  bool wallCari = (modeRobot == ROBOT_WALL && wallPernahTerlihat &&
                   wallHilangBerturut >= WALL_LOST_CONFIRM_READS);
  Serial.print(wallCari ? "YA" : "tidak");

  Serial.print(" | base: ");
  Serial.print(baseSpeed);
  Serial.print(" turn:");
  Serial.print(turnSpeed);
  Serial.print(" turn90:");
  Serial.print(turn90Speed);
  Serial.print(" maju:");
  Serial.print(majuMs);
  Serial.print(" maju2:");
  Serial.print(maju2Ms);
  Serial.print(" mundur:");
  Serial.print(mundurMs);
  Serial.print(" mundur2:");
  Serial.print(mundur2Ms);
  Serial.print(" putar:");
  Serial.print(putarBalikMs);
  Serial.print(" putar2:");
  Serial.print(putarBalik2Ms);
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
  muatDinding();
  muatPola();

  Serial.printf("Config aktif: base=%d max=%d turn=%d turn90=%d maju=%dms maju2=%dms mundur=%dms mundur2=%dms putar=%dms putar2=%dms belok90=%dms Kp=%.2f Ki=%.2f Kd=%.2f\n",
                baseSpeed, maxSpeed, turnSpeed, turn90Speed, majuMs, maju2Ms,
                mundurMs, mundur2Ms, putarBalikMs, putarBalik2Ms, belok90Ms,
                Kp, Ki, Kd);
  Serial.printf("Config wall: obstacle=%dcm turn=%dms speed=%d cooldown=%dms wallBase=%d target=%dcm max=%dcm Kp=%.2f Ki=%.2f Kd=%.2f\n",
                obstacleCm, obstacleTurnMs, obstacleTurnSpeed, obstacleCooldownMs,
                wallBaseSpeed, wallTargetCm, wallMaxCm, KpWall, KiWall, KdWall);
  Serial.printf("Pola objek aktif: %s (bit=%d)\n", labelPolaObjek().c_str(), polaObjek);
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
    m.putarBalik2Ms = m.putarBalikMs;
    m.maju2Ms = m.majuMs;
    m.mundur2Ms = m.mundurMs;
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
    m.putarBalik2Ms = m.putarBalikMs;
    m.maju2Ms = m.majuMs;
    m.mundur2Ms = m.mundurMs;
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
    m.putarBalik2Ms = m.putarBalikMs;
    m.maju2Ms = m.majuMs;
    m.mundur2Ms = m.mundurMs;
    m.versi = MANEUVER_VERSION;
    if (!tulisManuver(m)) {
      Serial.println("Gagal menyimpan migrasi pengaturan manuver.");
    }
    return true;
  }

  // Migrasi dari versi 4: durasi putar balik ke-2 belum ada.
  // Salin nilai lama agar tuning pengguna tidak hilang.
  if (m.versi == 4) {
    m.putarBalik2Ms = m.putarBalikMs;
    m.maju2Ms = m.majuMs;
    m.mundur2Ms = m.mundurMs;
    m.versi = MANEUVER_VERSION;
    if (!tulisManuver(m)) {
      Serial.println("Gagal menyimpan migrasi pengaturan manuver.");
    }
    return true;
  }

  // Migrasi dari versi 5: durasi maju/mundur ke-2 belum ada.
  // Salin nilai lama agar tuning pengguna tidak hilang.
  if (m.versi == 5) {
    m.maju2Ms = m.majuMs;
    m.mundur2Ms = m.mundurMs;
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
  m.putarBalik2Ms = DEFAULT_PUTAR_BALIK2_MS;
  m.maju2Ms = DEFAULT_MAJU2_MS;
  m.mundur2Ms = DEFAULT_MUNDUR2_MS;
}

void terapkanManuver(const PengaturanManuver &m) {
  turnSpeed = constrain((int)m.turnSpeed, 0, PWM_MAX);
  majuMs = constrain((int)m.majuMs, 0, MAJU_MS_MAX);
  turn90Speed = constrain((int)m.turn90Speed, 0, PWM_MAX);
  mundurMs = constrain((int)m.mundurMs, 0, MUNDUR_MS_MAX);
  belok90Ms = constrain((int)m.belok90Ms, 0, TURN_MS_MAX);
  putarBalikMs = constrain((int)m.putarBalikMs, 0, TURN_MS_MAX);
  putarBalik2Ms = constrain((int)m.putarBalik2Ms, 0, TURN_MS_MAX);
  maju2Ms = constrain((int)m.maju2Ms, 0, MAJU_MS_MAX);
  mundur2Ms = constrain((int)m.mundur2Ms, 0, MUNDUR_MS_MAX);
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
  if (m.putarBalik2Ms > TURN_MS_MAX) return false;
  if (m.maju2Ms > MAJU_MS_MAX) return false;
  if (m.mundur2Ms > MUNDUR_MS_MAX) return false;
  return true;
}

// ==================== EEPROM OBSTACLE & WALL FOLLOWER ====================
void muatDinding() {
  PengaturanDinding d;

  if (!bacaDinding(d)) {
    Serial.println("EEPROM pengaturan obstacle/dinding kosong/rusak -> menulis default.");
    isiDefaultDinding(d);

    if (!tulisDinding(d)) {
      Serial.println("Gagal menyimpan pengaturan obstacle/dinding default.");
    }
  }

  terapkanDinding(d);
}

bool simpanDinding(const PengaturanDinding &d) {
  if (!tulisDinding(d)) {
    Serial.println("Gagal menyimpan pengaturan obstacle/dinding ke EEPROM.");
    return false;
  }

  PengaturanDinding hasilBaca;
  if (!bacaDinding(hasilBaca)) {
    Serial.println("Gagal membaca ulang pengaturan obstacle/dinding dari EEPROM.");
    return false;
  }

  terapkanDinding(hasilBaca);
  Serial.println("Pengaturan obstacle/dinding disimpan dan diterapkan dari EEPROM.");
  return true;
}

bool bacaDinding(PengaturanDinding &d) {
  EEPROM.get(EEPROM_ADDR_DINDING, d);
  return dindingValid(d);
}

bool tulisDinding(const PengaturanDinding &d) {
  EEPROM.put(EEPROM_ADDR_DINDING, d);
  return EEPROM.commit();
}

void isiDefaultDinding(PengaturanDinding &d) {
  d.magic = WALL_MAGIC;
  d.versi = WALL_VERSION;
  d.obstacleCm = DEFAULT_OBSTACLE_CM;
  d.obstacleTurnMs = DEFAULT_OBSTACLE_TURN_MS;
  d.obstacleTurnSpeed = DEFAULT_OBSTACLE_TURN_SPEED;
  d.wallBaseSpeed = DEFAULT_WALL_BASE_SPEED;
  d.wallTargetCm = DEFAULT_WALL_TARGET_CM;
  d.wallMaxCm = DEFAULT_WALL_MAX_CM;
  d.obstacleCooldownMs = DEFAULT_OBSTACLE_COOLDOWN_MS;
  d.kp = DEFAULT_KP_WALL;
  d.ki = DEFAULT_KI_WALL;
  d.kd = DEFAULT_KD_WALL;
}

void terapkanDinding(const PengaturanDinding &d) {
  obstacleCm = constrain((int)d.obstacleCm, OBSTACLE_CM_MIN, OBSTACLE_CM_MAX);
  obstacleTurnMs = constrain((int)d.obstacleTurnMs, 0, OBSTACLE_TURN_MS_MAX);
  obstacleTurnSpeed = constrain((int)d.obstacleTurnSpeed, 0, PWM_MAX);
  wallBaseSpeed = constrain((int)d.wallBaseSpeed, 0, PWM_MAX);
  wallTargetCm = constrain((int)d.wallTargetCm, WALL_TARGET_CM_MIN, WALL_TARGET_CM_MAX);
  wallMaxCm = constrain((int)d.wallMaxCm, WALL_MAX_CM_MIN, WALL_MAX_CM_MAX);
  obstacleCooldownMs = constrain((int)d.obstacleCooldownMs, 0, OBSTACLE_COOLDOWN_MS_MAX);
  KpWall = d.kp;
  KiWall = d.ki;
  KdWall = d.kd;
  resetWallPIDState();
}

bool dindingValid(const PengaturanDinding &d) {
  if (d.magic != WALL_MAGIC) return false;
  if (d.versi != WALL_VERSION) return false;
  if (d.obstacleCm < OBSTACLE_CM_MIN || d.obstacleCm > OBSTACLE_CM_MAX) return false;
  if (d.obstacleTurnMs > OBSTACLE_TURN_MS_MAX) return false;
  if (d.obstacleTurnSpeed > PWM_MAX) return false;
  if (d.wallBaseSpeed > PWM_MAX) return false;
  if (d.wallTargetCm < WALL_TARGET_CM_MIN || d.wallTargetCm > WALL_TARGET_CM_MAX) return false;
  if (d.wallMaxCm < WALL_MAX_CM_MIN || d.wallMaxCm > WALL_MAX_CM_MAX) return false;
  if (d.obstacleCooldownMs > OBSTACLE_COOLDOWN_MS_MAX) return false;
  if (!pidValid(d.kp)) return false;
  if (!pidValid(d.ki)) return false;
  if (!pidValid(d.kd)) return false;
  return true;
}

// ==================== EEPROM POLA OBJEK ====================
void muatPola() {
  PengaturanPola p;

  if (!bacaPola(p)) {
    Serial.println("EEPROM pola objek kosong/rusak -> menulis default (objek 1 & 4 obstacle).");
    isiDefaultPola(p);

    if (!tulisPola(p)) {
      Serial.println("Gagal menyimpan pola objek default.");
    }
  }

  terapkanPola(p);
}

bool simpanPola(const PengaturanPola &p) {
  if (!tulisPola(p)) {
    Serial.println("Gagal menyimpan pola objek ke EEPROM.");
    return false;
  }

  PengaturanPola hasilBaca;
  if (!bacaPola(hasilBaca)) {
    Serial.println("Gagal membaca ulang pola objek dari EEPROM.");
    return false;
  }

  terapkanPola(hasilBaca);
  Serial.printf("Pola objek disimpan dan diterapkan: %s\n", labelPolaObjek().c_str());
  return true;
}

bool bacaPola(PengaturanPola &p) {
  EEPROM.get(EEPROM_ADDR_POLA, p);
  return polaValid(p);
}

bool tulisPola(const PengaturanPola &p) {
  EEPROM.put(EEPROM_ADDR_POLA, p);
  return EEPROM.commit();
}

void isiDefaultPola(PengaturanPola &p) {
  p.magic = POLA_MAGIC;
  p.versi = POLA_VERSION;
  p.pola = DEFAULT_POLA_OBJEK;
  p.reserved = 0;
}

void terapkanPola(const PengaturanPola &p) {
  polaObjek = p.pola & ((1 << OBJEK_JUMLAH) - 1);
}

bool polaValid(const PengaturanPola &p) {
  if (p.magic != POLA_MAGIC) return false;
  if (p.versi != POLA_VERSION) return false;
  if (p.pola > ((1 << OBJEK_JUMLAH) - 1)) return false;
  return true;
}

// Label ringkas untuk web/Serial, misalnya "1,4" atau "tidak ada".
String labelPolaObjek() {
  String label = "";
  for (int i = 0; i < OBJEK_JUMLAH; i++) {
    if (polaObjek & (1 << i)) {
      if (label.length() > 0) label += ",";
      label += String(i + 1);
    }
  }
  if (label.length() == 0) label = "tidak ada";
  return label;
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
  server.on("/mode/wall-kiri", HTTP_POST, handleTestWallKiri);
  server.on("/mode/wall-kanan", HTTP_POST, handleTestWallKanan);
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

  String gerak = "LINE";
  String gerakClass = "move-line";
  bool wallLost = (modeRobot == ROBOT_WALL && wallPernahTerlihat &&
                   wallHilangBerturut >= WALL_LOST_CONFIRM_READS);
  bool wallTurning = wallLost && wallHilangSejak != 0 &&
                     (millis() - wallHilangSejak <= (unsigned long)WALL_LOST_TURN_MS);
  if (modeDebug) {
    gerak = "STOP";
    gerakClass = "move-stop";
  } else if (modeRobot == ROBOT_WALL) {
    gerak = "WALL ";
    gerak += (sisiDindingAktif == DINDING_KANAN) ? "KANAN" : "KIRI";
    if (wallLost) gerak += " / CARI";
    gerakClass = "move-wall";
  } else if (modeRobot == ROBOT_OBSTACLE) {
    gerak = "OBSTACLE";
    gerakClass = "move-obstacle";
  }
  html.replace("{{GERAK}}", gerak);
  html.replace("{{GERAK_CLASS}}", gerakClass);

  String modeHint = "Mode normal: robot mengikuti garis.";
  if (modeDebug) {
    modeHint = "Mode debug: motor berhenti, sensor tetap dibaca.";
  } else if (modeRobot == ROBOT_WALL) {
    String sisi = (sisiDindingAktif == DINDING_KANAN) ? "kanan" : "kiri";
    if (wallLost) {
      if (wallTurning) {
        modeHint = "Dinding " + sisi + " hilang: robot berbelok " + sisi +
                   " mencari garis atau dinding berikutnya.";
      } else {
        modeHint = "Dinding " + sisi + " hilang: robot berjalan lurus " +
                   "mencari garis atau dinding berikutnya.";
      }
    } else {
      modeHint = "Wall follower aktif: mengikuti dinding " + sisi +
                 ". Kembali ke line saat ada sensor garis hitam.";
    }
  } else if (modeRobot == ROBOT_OBSTACLE) {
    modeHint = "Obstacle: robot sedang berbelok 90 derajat.";
  }
  html.replace("{{MODE_HINT}}", modeHint);
  html.replace("{{MODE_3KANAN}}", BELOK_KANAN_90_AKTIF
    ? "belok kanan 90&deg;"
    : "PID belok kanan mulus");
  html.replace("{{ERROR}}", String(error));
  html.replace("{{PWML}}", String(pwmKiri));
  html.replace("{{PWMR}}", String(pwmKanan));
  html.replace("{{SPEED}}", String(baseSpeed));
  html.replace("{{MAXSPEED}}", String(maxSpeed));
  html.replace("{{TURNSPEED}}", String(turnSpeed));
  html.replace("{{TURN90}}", String(turn90Speed));
  html.replace("{{MAJU}}", String(majuMs));
  html.replace("{{MAJU2}}", String(maju2Ms));
  html.replace("{{MUNDUR}}", String(mundurMs));
  html.replace("{{MUNDUR2}}", String(mundur2Ms));
  html.replace("{{BELOK90MS}}", String(belok90Ms));
  html.replace("{{PUTARBALIKMS}}", String(putarBalikMs));
  html.replace("{{PUTARBALIK2MS}}", String(putarBalik2Ms));
  html.replace("{{OBSTACLECM}}", String(obstacleCm));
  html.replace("{{OBSTACLETURNMS}}", String(obstacleTurnMs));
  html.replace("{{OBSTACLETURNSPEED}}", String(obstacleTurnSpeed));
  html.replace("{{OBSTACLECOOLDOWN}}", String(obstacleCooldownMs));
  html.replace("{{WALLBASE}}", String(wallBaseSpeed));
  html.replace("{{WALLTARGET}}", String(wallTargetCm));
  html.replace("{{WALLMAX}}", String(wallMaxCm));
  html.replace("{{KPWALL}}", String(KpWall, 2));
  html.replace("{{KIWALL}}", String(KiWall, 2));
  html.replace("{{KDWALL}}", String(KdWall, 2));
  html.replace("{{POLA_LABEL}}", labelPolaObjek());
  for (int i = 0; i < OBJEK_JUMLAH; i++) {
    String key = "{{OBJ" + String(i + 1) + "_CHECKED}}";
    html.replace(key, (polaObjek & (1 << i)) ? "checked" : "");
  }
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
  modeRobot = ROBOT_LINE;
  sisiDindingAktif = DINDING_KIRI;
  manuverHitamSudahDitangani = false;
  belokKananSudahDitangani = false;
  deteksiObstacleBerturut = 0;
  objekTerlihat = false;
  waktuObjekJauh = 0;
  waktuObstacleTerakhir = 0;
  waktuCekObstacle = 0;
  resetPIDState();
  resetWallPIDState();
  Serial.println("Mode NORMAL aktif.");
  server.sendHeader("Location", "/");
  server.send(303, "text/plain; charset=utf-8", "");
}

void handleModeDebug() {
  modeDebug = true;
  modeRobot = ROBOT_LINE;
  sisiDindingAktif = DINDING_KIRI;
  semuaHitamCount = 0;
  manuverHitamSudahDitangani = false;
  belokKananCount = 0;
  obstacleDilewatiCount = 0;
  objekDeteksiCount = 0;
  objekTerlihat = false;
  waktuObjekJauh = 0;
  deteksiObstacleBerturut = 0;
  waktuObstacleTerakhir = 0;
  waktuCekObstacle = 0;
  berhenti();
  resetPIDState();
  resetWallPIDState();
  Serial.println("Mode DEBUG aktif: motor berhenti, sensor tetap dibaca.");
  Serial.println("Counter semua-hitam, kunci area hitam, belok-kanan, urutan dinding, dan urutan objek di-reset.");
  server.sendHeader("Location", "/");
  server.send(303, "text/plain; charset=utf-8", "");
}

// Mulai wall follower langsung tanpa harus memicu obstacle. Berguna untuk
// mengetes sensor dinding dan arah koreksi motor.
void mulaiTestWall(SisiDinding sisi) {
  berhenti();
  modeDebug = false;
  modeRobot = ROBOT_WALL;
  sisiDindingAktif = sisi;
  resetPIDState();
  resetWallPIDState();
  jarakDepanCm = JARAK_TIDAK_ADA_CM;
  waktuObstacleTerakhir = millis();
  deteksiObstacleBerturut = 0;
  Serial.printf("TEST wall follower %s aktif.\n",
                sisi == DINDING_KIRI ? "kiri" : "kanan");
}

void handleTestWallKiri() {
  mulaiTestWall(DINDING_KIRI);
  server.sendHeader("Location", "/");
  server.send(303, "text/plain; charset=utf-8", "");
}

void handleTestWallKanan() {
  mulaiTestWall(DINDING_KANAN);
  server.sendHeader("Location", "/");
  server.send(303, "text/plain; charset=utf-8", "");
}

void handleStatus() {
  String json;
  json.reserve(520);
  json += "{\"mode\":\"";
  json += modeDebug ? "debug" : "normal";
  json += "\",\"robot\":\"";
  json += namaModeRobot();
  json += "\",\"sisiDinding\":\"";
  json += namaSisiDinding();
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
  json += ",\"jarakDepan\":";
  json += jarakDepanCm;
  json += ",\"jarakKiri\":";
  json += jarakKiriCm;
  json += ",\"jarakKanan\":";
  json += jarakKananCm;
  json += ",\"wallError\":";
  json += String(wallError, 1);
  json += ",\"allBlack\":";
  json += semuaHitamCount;
  json += ",\"allBlackMax\":";
  json += BATAS_MANUVER_SEMUA_HITAM;
  json += ",\"mode90\":";
  json += BELOK_KANAN_90_AKTIF ? "true" : "false";
  json += ",\"belokKanan\":";
  json += belokKananCount;
  json += ",\"belokKananMax\":";
  json += BATAS_BELOK_KANAN;
  json += ",\"objekDeteksi\":";
  json += objekDeteksiCount;
  json += ",\"polaObjek\":";
  json += (int)polaObjek;
  json += ",\"polaLabel\":\"";
  json += labelPolaObjek();
  json += "\",\"nextObjek\":\"";
  int indexBerikut = objekDeteksiCount % OBJEK_JUMLAH;
  json += (polaObjek & (1 << indexBerikut)) ? "obstacle" : "abaikan";
  json += "\",\"wallLost\":";
  bool wallLost = (modeRobot == ROBOT_WALL && wallPernahTerlihat &&
                   wallHilangBerturut >= WALL_LOST_CONFIRM_READS);
  json += wallLost ? "true" : "false";
  json += ",\"wallTurning\":";
  bool wallTurning = wallLost && wallHilangSejak != 0 &&
                     (millis() - wallHilangSejak <= (unsigned long)WALL_LOST_TURN_MS);
  json += wallTurning ? "true" : "false";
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
  long maju2 = server.hasArg("maju2") ? server.arg("maju2").toInt() : maju2Ms;
  long mundur = server.hasArg("mundur") ? server.arg("mundur").toInt() : mundurMs;
  long mundur2 = server.hasArg("mundur2") ? server.arg("mundur2").toInt() : mundur2Ms;
  long belok90 = server.hasArg("belok90") ? server.arg("belok90").toInt() : belok90Ms;
  long putar = server.hasArg("putarbalik") ? server.arg("putarbalik").toInt() : putarBalikMs;
  long putar2 = server.hasArg("putarbalik2") ? server.arg("putarbalik2").toInt() : putarBalik2Ms;
  long obstacleCmVal = server.hasArg("obstaclecm") ? server.arg("obstaclecm").toInt() : obstacleCm;
  long obstacleTurnMsVal = server.hasArg("obstacleturnms") ? server.arg("obstacleturnms").toInt() : obstacleTurnMs;
  long obstacleTurnSpeedVal = server.hasArg("obstacleturnspeed") ? server.arg("obstacleturnspeed").toInt() : obstacleTurnSpeed;
  long obstacleCooldownVal = server.hasArg("obstaclecooldown") ? server.arg("obstaclecooldown").toInt() : obstacleCooldownMs;
  long wallBaseVal = server.hasArg("wallbase") ? server.arg("wallbase").toInt() : wallBaseSpeed;
  long wallTargetVal = server.hasArg("walltarget") ? server.arg("walltarget").toInt() : wallTargetCm;
  long wallMaxVal = server.hasArg("wallmax") ? server.arg("wallmax").toInt() : wallMaxCm;
  float kp = server.arg("kp").toFloat();
  float ki = server.arg("ki").toFloat();
  float kd = server.arg("kd").toFloat();
  float kpWallVal = server.hasArg("kpwall") ? server.arg("kpwall").toFloat() : KpWall;
  float kiWallVal = server.hasArg("kiwall") ? server.arg("kiwall").toFloat() : KiWall;
  float kdWallVal = server.hasArg("kdwall") ? server.arg("kdwall").toFloat() : KdWall;

  // Halaman baru mengirim pola_present. Halaman lama (cache) tidak punya
  // checkbox, jadi nilai pola yang tersimpan dipertahankan.
  uint8_t polaVal = polaObjek;
  if (server.hasArg("pola_present")) {
    polaVal = 0;
    if (server.hasArg("obj1")) polaVal |= 1 << 0;
    if (server.hasArg("obj2")) polaVal |= 1 << 1;
    if (server.hasArg("obj3")) polaVal |= 1 << 2;
    if (server.hasArg("obj4")) polaVal |= 1 << 3;
  }

  bool valid = (speed >= 0 && speed <= PWM_MAX) &&
               (maxSpd >= 0 && maxSpd <= PWM_MAX) &&
               (turnSpd >= 0 && turnSpd <= PWM_MAX) &&
               (turn90Spd >= 0 && turn90Spd <= PWM_MAX) &&
               (maju >= 0 && maju <= MAJU_MS_MAX) &&
               (maju2 >= 0 && maju2 <= MAJU_MS_MAX) &&
               (mundur >= 0 && mundur <= MUNDUR_MS_MAX) &&
               (mundur2 >= 0 && mundur2 <= MUNDUR_MS_MAX) &&
               (belok90 >= 0 && belok90 <= TURN_MS_MAX) &&
               (putar >= 0 && putar <= TURN_MS_MAX) &&
               (putar2 >= 0 && putar2 <= TURN_MS_MAX) &&
               (obstacleCmVal >= OBSTACLE_CM_MIN && obstacleCmVal <= OBSTACLE_CM_MAX) &&
               (obstacleTurnMsVal >= 0 && obstacleTurnMsVal <= OBSTACLE_TURN_MS_MAX) &&
               (obstacleTurnSpeedVal >= 0 && obstacleTurnSpeedVal <= PWM_MAX) &&
               (obstacleCooldownVal >= 0 && obstacleCooldownVal <= OBSTACLE_COOLDOWN_MS_MAX) &&
               (wallBaseVal >= 0 && wallBaseVal <= PWM_MAX) &&
               (wallTargetVal >= WALL_TARGET_CM_MIN && wallTargetVal <= WALL_TARGET_CM_MAX) &&
               (wallMaxVal >= WALL_MAX_CM_MIN && wallMaxVal <= WALL_MAX_CM_MAX) &&
               (polaVal <= ((1 << OBJEK_JUMLAH) - 1)) &&
               pidValid(kp) && pidValid(ki) && pidValid(kd) &&
               pidValid(kpWallVal) && pidValid(kiWallVal) && pidValid(kdWallVal);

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
  baruManuver.putarBalik2Ms = (uint16_t)putar2;
  baruManuver.maju2Ms = (uint16_t)maju2;
  baruManuver.mundur2Ms = (uint16_t)mundur2;

  PengaturanDinding baruDinding;
  baruDinding.magic = WALL_MAGIC;
  baruDinding.versi = WALL_VERSION;
  baruDinding.obstacleCm = (uint16_t)obstacleCmVal;
  baruDinding.obstacleTurnMs = (uint16_t)obstacleTurnMsVal;
  baruDinding.obstacleTurnSpeed = (uint16_t)obstacleTurnSpeedVal;
  baruDinding.wallBaseSpeed = (uint16_t)wallBaseVal;
  baruDinding.wallTargetCm = (uint16_t)wallTargetVal;
  baruDinding.wallMaxCm = (uint16_t)wallMaxVal;
  baruDinding.obstacleCooldownMs = (uint16_t)obstacleCooldownVal;
  baruDinding.kp = kpWallVal;
  baruDinding.ki = kiWallVal;
  baruDinding.kd = kdWallVal;

  PengaturanPola baruPola;
  baruPola.magic = POLA_MAGIC;
  baruPola.versi = POLA_VERSION;
  baruPola.pola = polaVal;
  baruPola.reserved = 0;

  bool berhasil = simpanKonfigurasi(baru);
  if (berhasil) {
    berhasil = simpanManuver(baruManuver);
  }
  if (berhasil) {
    berhasil = simpanDinding(baruDinding);
  }
  if (berhasil) {
    berhasil = simpanPola(baruPola);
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
//          FUNGSI ULTRASONIK
// ============================================================
// Dipakai obstacle detection (depan) dan wall follower (kiri).
int bacaJarakCM(int trigPin, int echoPin, unsigned long timeoutUs) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long durasi = pulseIn(echoPin, HIGH, timeoutUs);

  if (durasi == 0) {
    return JARAK_TIDAK_ADA_CM; // Tidak ada pantulan, anggap jauh
  }

  return (int)(durasi * 0.034 / 2);
}
