# Line Follower PID ESP32

Robot line follower berbasis ESP32 dengan **4 sensor garis TCRT5000**, **driver motor L298N**, dan **3 sensor ultrasonik HC-SR04**. Kontrol pergerakan menggunakan **PID diskrit (gaya error -3..3)** dengan PWM ESP32 **10-bit (0-1023)**, dan parameter kecepatan/PID dapat diatur melalui **web interface** lalu disimpan di **EEPROM**.

## Status fitur

| Fitur | Status |
|---|---|
| Line follower PID | Aktif |
| Web interface pengaturan | Aktif |
| Tombol Mode Normal / Mode Debug | Aktif |
| Status sensor langsung di web | Aktif |
| Aksi khusus 3 sensor kanan / 3 sensor kiri | Aktif |
| Maju + mundur + putar balik saat semua sensor hitam | Aktif |
| Simpan/baca EEPROM | Aktif |
| Obstacle evasion | Belum aktif (pin ultrasonik sudah disiapkan) |

## Komponen

- ESP32 Dev Module
- Driver motor L298N
- 2 motor DC + chassis
- 4 sensor garis TCRT5000
- 3 sensor ultrasonik HC-SR04 (depan, kiri, kanan)
- Baterai motor
- Kabel jumper dan pembagi tegangan untuk pin ECHO

## Koneksi pin

### Driver motor L298N

| Pin L298N | Pin ESP32 | Keterangan |
|---|---|---|
| ENA | GPIO 13 | PWM motor kiri |
| IN1 | GPIO 14 | Arah motor kiri |
| IN2 | GPIO 27 | Arah motor kiri |
| IN3 | GPIO 26 | Arah motor kanan |
| IN4 | GPIO 25 | Arah motor kanan |
| ENB | GPIO 33 | PWM motor kanan |
| GND | GND ESP32 | Ground harus disatukan |
| VCC | Baterai motor | Sesuai tegangan motor |
| OUT1 / OUT2 | Motor kiri | — |
| OUT3 / OUT4 | Motor kanan | — |

> Jika arah putaran motor terbalik, tukar kabel IN1/IN2 untuk motor kiri atau IN3/IN4 untuk motor kanan. Jangan membalik polaritas catu daya L298N.

### Sensor garis TCRT5000

| Sensor | Pin ESP32 | Posisi |
|---|---|---|
| S1 | GPIO 34 | Paling kiri |
| S2 | GPIO 35 | Kiri |
| S3 | GPIO 32 | Kanan |
| S4 | GPIO 23 | Paling kanan |
| VCC | 3.3V | Disarankan 3.3V |
| GND | GND | Ground bersama |

Urutan sensor **dari kiri ke kanan** harus sesuai dengan array di kode:

```cpp
const int PIN_GARIS[4] = {34, 35, 32, 23};
```

Catatan:

- GPIO 34 dan 35 adalah pin **input-only** dan tidak memiliki pull-up internal. Modul TCRT5000 harus memiliki output digital (umumnya sudah dilengkapi komparator LM393).
- Jika modul TCRT5000 diberi VCC 5V, output digital-nya juga 5V. Gunakan pembagi tegangan atau level shifter sebelum masuk ke ESP32.
- Jika logika sensor terbalik, ubah:
  ```cpp
  const int GARIS = HIGH; // coba LOW jika terbalik
  ```

### Sensor ultrasonik HC-SR04

| Sensor | TRIG | ECHO |
|---|---|---|
| Depan | GPIO 18 | GPIO 19 |
| Kiri | GPIO 4 | GPIO 2 |
| Kanan | GPIO 21 | GPIO 22 |

> GPIO 16 dan 17 tidak dipakai karena pada beberapa board ESP32 (misalnya yang memakai PSRAM) pin tersebut tidak tersedia. GPIO 2 masih ada di board 30-pin dan aman untuk ECHO karena ESP32 tetap bisa SPI boot walaupun GPIO 2 bernilai LOW. Jika board memiliki LED onboard di GPIO 2, LED tersebut mungkin berkedip saat sensor membaca.

Koneksi daya:

- VCC HC-SR04 ke **5V**.
- GND ke **GND bersama**.
- Pin ECHO mengeluarkan 5V. Turunkan ke 3.3V menggunakan pembagi tegangan:
  - ECHO → resistor 1kΩ → node → resistor 2kΩ → GND
  - Node dihubungkan ke pin ECHO ESP32

> Sensor ultrasonik saat ini hanya disiapkan pin dan fungsi `bacaJarakCM()`. Belum dipanggil di `loop()` karena obstacle evasion dibuat pada tahap berikutnya.

## Web interface

### Cara mengakses

1. Upload sketch ke ESP32.
2. Buka WiFi di HP/laptop, sambungkan ke:
   - **SSID:** `LineFollower-ESP32`
   - **Password:** `12345678`
3. Buka browser ke:
   - **http://192.168.4.1**
4. Ubah nilai yang diinginkan, lalu tekan **Update & Simpan ke EEPROM**.

> Jika browser tidak membuka halaman, pilih opsi **tetap terhubung** saat muncul notifikasi "WiFi tanpa internet", atau matikan sementara data seluler di HP.

### Mode Normal dan Mode Debug

Di bagian atas halaman web ada dua tombol:

| Tombol | Perilaku |
|---|---|
| **Mode Normal** | Robot mengikuti garis dengan kontrol PID seperti biasa. |
| **Mode Debug** | Motor langsung berhenti dan tetap berhenti. Sensor garis tetap dibaca, lalu statusnya ditampilkan di web dan Serial Monitor. |

Panel **Status langsung** di bawah tombol menampilkan:

- `S1`–`S4`: sensor mana yang sedang mendeteksi garis (hijau = mendeteksi).
- `err`: nilai error posisi garis saat ini.
- `PWM L / R`: output motor saat ini. Di mode debug nilainya `0` karena motor berhenti.

Gunakan **Mode Debug** saat memasang sensor, memeriksa apakah hitam/putih sudah benar, atau memastikan robot membaca garis sebelum menjalankan motor. Mode debug **tidak disimpan ke EEPROM**; setiap kali ESP32 dinyalakan, robot kembali ke Mode Normal.

SSID dan password dapat diubah di bagian atas `line-follower.ino`:

```cpp
const char *AP_SSID = "LineFollower-ESP32";
const char *AP_PASSWORD = "12345678"; // minimal 8 karakter
```

### Parameter yang bisa diatur

| Parameter | Default | Rentang |
|---|---:|---:|
| Kecepatan dasar (`baseSpeed`) | 560 | 0–1023 |
| Kecepatan maksimum (`maxSpeed`) | 1023 | 0–1023 |
| Kecepatan putar balik / semua hitam (`turnSpeed`) | 800 | 0–1023 |
| Kecepatan belok 90° / 3 kanan (`turn90Speed`) | 800 | 0–1023 |
| Jarak maju saat semua hitam (`majuMs`) | 400 | 0–3000 ms |
| Jarak mundur saat semua hitam (`mundurMs`) | 200 | 0–3000 ms |
| Lama putar balik saat semua hitam (`putarBalikMs`) | 600 | 0–3000 ms |
| Lama belok 90° / 3 kanan (`belok90Ms`) | 300 | 0–3000 ms |
| Kp | 140.00 | 0–2000 |
| Ki | 0.00 | 0–2000 |
| Kd | 600.00 | 0–2000 |

> Nilai default ini titik awal. Tuning paling berpengaruh: turunkan `baseSpeed` jika zigzag, naikkan `Kd` untuk meredam osilasi, dan naikkan `Kp` jika robot lambat kembali ke garis.

### Perilaku sensor khusus

| Pola sensor | Aksi robot |
|---|---|
| S1, S2, S3 hitam (3 sensor kiri) | Tetap lurus. Integral dan derivative direset agar tidak berbelok. |
| S2, S3, S4 hitam (3 sensor kanan) | Putar kanan di tempat selama `belok90Ms` dengan kecepatan `turn90Speed`. Hanya dilakukan **satu kali per sesi**; setelah itu pola 3 kanan ditangani PID biasa. |
| S1, S2, S3, S4 hitam (semua) | Maju lurus selama `majuMs`, berhenti, mundur selama `mundurMs`, lalu putar balik selama `putarBalikMs` dengan kecepatan `turnSpeed`. |

Catatan manuver semua-hitam:

- Karena tidak ada encoder, **“jarak maju”, “jarak mundur”, dan sudut putar diatur sebagai durasi waktu (ms)**. Kalibrasi nilainya sesuai kecepatan robot.
- Setelah maju, robot berhenti sebentar, mundur selama `mundurMs`, lalu berputar balik selama `putarBalikMs`.
- **Putaran tidak lagi mencari garis.** Robot berhenti berputar setelah durasi habis, lalu kontrol PID aktif kembali.
- Durasi mundur, putar balik, dan belok 90° dapat diubah langsung dari web tanpa edit kode.
- Jika setelah manuver selesai robot masih membaca semua sensor hitam (misalnya durasi putar terlalu pendek), robot **berhenti** dan menunggu sampai ada sensor yang membaca putih. Ini mencegah robot tiba-tiba maju setelah mundur.
- Manuver tidak langsung terpicu berulang selama robot masih berada di area hitam yang sama. Manuver akan siap lagi setelah ada sensor yang membaca putih.
- Manuver semua-hitam dibatasi **maksimal 2 kali per sesi**. Deteksi ke-3 dan seterusnya hanya membuat robot berhenti, tidak melakukan maju/mundur/putar balik.
- Counter semua-hitam di-reset ke **0** saat tombol **Mode Debug** ditekan. Counter ditampilkan di Serial Monitor (`allBlack: 0/2`) dan di status langsung web (`all-black 0/2`).
- Belokan 90 derajat saat 3 sensor kanan hitam memakai `turn90Speed` selama `belok90Ms`. Kalibrasi durasinya agar hasil putaran mendekati 90°.
- Belokan kanan 90° juga dibatasi **satu kali per sesi**. Deteksi pola 3 kanan berikutnya tidak memicu putaran 90° lagi, melainkan mengikuti PID biasa. Counter `belokKanan` di-reset ke **0** saat tombol **Mode Debug** ditekan, dan ditampilkan di Serial Monitor (`belokKanan: 0/1`) serta status web (`belok-kanan 0/1`).
- Menekan **Mode Debug** saat manuver berlangsung akan langsung menghentikan motor.

### Cara kerja penyimpanan

1. Saat tombol **Update** ditekan, ESP32 memvalidasi nilai dari form.
2. Nilai PID/kecepatan dan pengaturan manuver ditulis ke EEPROM menggunakan `EEPROM.put()` lalu `EEPROM.commit()`.
3. Setelah berhasil disimpan, ESP32 **membaca ulang EEPROM** menggunakan `EEPROM.get()`.
4. Hasil pembacaan divalidasi, lalu diterapkan ke variabel aktif.
5. Jika penyimpanan gagal, nilai lama tetap dipakai dan web menampilkan pesan error.
6. Saat boot, ESP32 membaca EEPROM. Jika kosong, rusak, atau magic/version tidak cocok, nilai **default otomatis ditulis** ke EEPROM.
7. Pengaturan manuver disimpan di alamat EEPROM terpisah agar nilai PID yang sudah ada tidak hilang saat fitur manuver ditambahkan.
8. Saat firmware baru pertama kali dijalankan, pengaturan manuver versi lama (v1/v2/v3) dimigrasikan ke v4: `turn90Speed` lama tetap dipakai (untuk v1), `mundurMs` diisi default `200 ms`, dan `belok90Ms`/`putarBalikMs` diisi default `300/600 ms`, agar tuning tidak hilang.

> Pada ESP32, library `EEPROM` merupakan emulasi penyimpanan di flash/NVS, bukan EEPROM fisik. Data tetap tersimpan saat reboot atau daya dimatikan. Menghapus seluruh flash (erase flash) akan mengembalikan nilai ke default. Untuk reset tanpa erase flash, cukup isi kembali nilai default melalui web.

> Perubahan langsung dipakai tanpa restart. Sebaiknya atur parameter saat robot sedang dipegang atau dimatikan agar aman.

## Tuning PID

Buka Serial Monitor dengan baud rate **115200**. Contoh output:

```text
Sensor: 0110 | err: 0 | I: 0.0 | PWM L: 560 R: 560 | mode: NORMAL | allBlack: 0/2 | belokKanan: 0/1 | base: 560 turn:800 turn90:800 maju:400 mundur:200 putar:600 belok90:300ms Kp:140.0 Ki:0.00 Kd:600.0
```

Keterangan:

- `Sensor: 0110` → S2 dan S3 mendeteksi garis (posisi tengah).
- `err` → posisi garis diskrit (`-3` kiri jauh sampai `+3` kanan jauh, `0` tengah).
- `I` → akumulasi integral (dibatasi).
- `PWM L / R` → output PWM motor (rentang -1023 sampai 1023). Di mode debug nilainya `0`.
- `mode` → `NORMAL` atau `DEBUG`.
- `allBlack` → jumlah manuver semua-hitam yang sudah dijalankan dari batas 2 kali.
- `belokKanan` → jumlah belokan kanan 90° yang sudah dijalankan dari batas 1 kali.
- `turn` → kecepatan putar balik saat semua sensor hitam.
- `turn90` → kecepatan belok kanan 90° saat 3 sensor kanan hitam.
- `maju` → durasi maju lurus saat semua sensor hitam.
- `mundur` → durasi mundur sebelum putar balik saat semua sensor hitam.
- `putar` → durasi putar balik saat semua sensor hitam.
- `belok90` → durasi belok kanan 90° saat 3 sensor kanan hitam.

Langkah tuning yang disarankan:

1. Pastikan keempat sensor membaca garis dengan benar (pakai project `sensor-test`).
2. Mulai dengan `Ki = 0`.
3. Set `baseSpeed` rendah dulu (mis. 350-450) saat tuning.
4. Naikkan `Kp` sampai robot mulai mengikuti garis tapi masih agak lambat merespons.
5. Naikkan `Kd` sampai zigzag berkurang.
6. Naikkan `baseSpeed` bertahap setelah respons stabil.
7. Tambahkan `Ki` kecil (mis. 0.1-1.0) hanya jika robot punya bias belok ke satu sisi.

Gejala umum:

| Gejala | Solusi |
|---|---|
| Robot zig-zag cepat | Turunkan `Kp` / turunkan `baseSpeed` / naikkan `Kd` |
| Robot lambat merespons tikungan | Naikkan `Kp` sedikit atau turunkan `baseSpeed` |
| Robot bergetar halus | Turunkan `Kd` sedikit |
| Robot keluar garis saat cepat | Turunkan `baseSpeed` |
| Robot berbelok ke arah salah | Periksa urutan sensor kiri–kanan atau tukar kabel motor |
| Belok kanan 90° kurang tajam | Naikkan `belok90Ms` atau `turn90Speed` |
| Belok kanan 90° overshoot / terlalu jauh | Turunkan `belok90Ms` atau `turn90Speed` |
| Robot maju terlalu jauh sebelum berbalik | Turunkan `majuMs` |
| Robot mundur terlalu jauh / menabrak belakang | Turunkan `mundurMs` |
| Robot kurang punya ruang saat berbalik | Naikkan `mundurMs` |
| Putar balik kurang / tidak sampai 180° | Naikkan `putarBalikMs` atau `turnSpeed` |
| Putar balik kelebihan / berputar terlalu jauh | Turunkan `putarBalikMs` atau `turnSpeed` |

## Build dan upload

Board yang digunakan:

```text
ESP32 Dev Module
```

Library yang dibutuhkan:

- `WiFi.h` (built-in ESP32)
- `WebServer.h` (built-in ESP32)
- `EEPROM.h` (built-in ESP32)
- `math.h` (built-in)

Tidak diperlukan lagi library `ESP32Servo`.

Contoh compile dengan `arduino-cli`:

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 .
```

## Struktur file

```text
line-follower/
├── line-follower.ino   # program utama, PID, EEPROM, web server
├── web_page.h          # halaman HTML web interface
└── README.md
```

## Catatan pengembangan berikutnya

Tahap obstacle evasion belum diimplementasikan. Yang sudah disiapkan:

- Pin TRIG/ECHO untuk 3 sensor ultrasonik.
- Fungsi `bacaJarakCM(int trigPin, int echoPin)`.
- Struktur `loop()` yang sudah memisahkan kontrol PID dan pembacaan sensor.

Pada tahap berikutnya, obstacle evasion dapat ditambahkan di dalam `loop()` atau sebagai state terpisah agar tidak mengganggu kontrol PID.
