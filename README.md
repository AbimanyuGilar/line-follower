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
| Maju + mundur + putar balik saat semua sensor hitam (durasi ke-1/ke-2 terpisah) | Aktif |
| Obstacle evasion dengan sensor ultrasonik depan | Aktif |
| Pola 4 objek (centang obstacle/mana yang diabaikan) dari web | Aktif |
| Wall follower PID dinding kiri & kanan (bergantian) | Aktif |
| Tombol Test Wall Kiri / Test Wall Kanan | Aktif |
| Simpan/baca EEPROM | Aktif |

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

> Sensor depan dipakai untuk mendeteksi obstacle. Sensor kiri dan kanan dipakai untuk wall follower: obstacle yang ditangani bergantian mengikuti dinding kiri, lalu dinding kanan, dst. Objek mana yang dianggap obstacle diatur lewat checkbox **Pola 4 objek** di web. Nilai PID dan jarak target sama untuk kedua sisi; arah koreksi dibalik otomatis.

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

Di bagian atas halaman web ada empat tombol:

| Tombol | Perilaku |
|---|---|
| **Mode Normal** | Robot mengikuti garis dengan kontrol PID seperti biasa. |
| **Mode Debug** | Motor langsung berhenti dan tetap berhenti. Sensor garis dan ultrasonik tetap dibaca, lalu statusnya ditampilkan di web dan Serial Monitor. |
| **Test Wall Kiri** | Langsung mengaktifkan wall follower dinding kiri tanpa menunggu obstacle. Berguna untuk mengetes sensor dan arah koreksi. |
| **Test Wall Kanan** | Langsung mengaktifkan wall follower dinding kanan tanpa menunggu obstacle. |

Di samping badge mode ada badge **Gerak** yang menunjukkan kondisi robot saat ini:

- `LINE` — robot sedang line follower.
- `WALL KIRI` / `WALL KANAN` — robot sedang wall follower.
- `WALL KIRI / CARI` / `WALL KANAN / CARI` — dinding yang diikuti hilang; robot berbelok mulus ke sisi dinding (roda dalam tetap maju pelan), lalu lurus jika batas waktu habis.
- `OBSTACLE` — robot sedang berbelok menghindari obstacle.
- `STOP` — mode debug, motor berhenti.

Panel **Status langsung** di bawah tombol menampilkan:

- `S1`–`S4`: sensor mana yang sedang mendeteksi garis (hijau = mendeteksi).
- `err`: nilai error posisi garis saat ini.
- `PWM L / R`: output motor saat ini. Di mode debug nilainya `0` karena motor berhenti.
- `robot`: mode gerak saat ini, yaitu `LINE`, `WALL`, atau `OBSTACLE`.
- `sisi`: sisi dinding yang diikuti, yaitu `kiri` atau `kanan` (ditampilkan saat wall follower aktif).
- `depan` / `kiri` / `kanan`: jarak terakhir sensor ultrasonik depan, kiri, dan kanan.
- `wall err`: error PID wall follower (`jarak sisi aktif − wallTargetCm`).
- `all-black` / `3 kanan`: counter manuver semua-hitam (maksimal 4) dan status pola 3 kanan (`PID` atau `90 0/1`).
- `objek` / `pola` / `next`: jumlah objek yang sudah terdeteksi, pola 4 objek aktif (misalnya `1,4`), dan keputusan untuk objek berikutnya (`OBSTACLE` atau `abaikan`).

Jika badge **Gerak** masih `LINE` padahal robot seharusnya wall follower, berarti robot belum masuk mode wall. Gunakan tombol **Test Wall Kiri/Kanan** untuk memastikan mode wall benar-benar aktif.

Gunakan **Mode Debug** saat memasang sensor, memeriksa apakah hitam/putih sudah benar, atau memastikan robot membaca garis sebelum menjalankan motor. Mode debug **tidak disimpan ke EEPROM**; setiap kali ESP32 dinyalakan, robot kembali ke Mode Normal.

### Pola 4 objek

Di bagian **Obstacle & Wall Follower** ada empat checkbox: **Objek 1**, **Objek 2**, **Objek 3**, dan **Objek 4**.

- Centang objek yang harus dianggap **obstacle** (robot berhenti, belok 90°, lalu wall follower).
- Biarkan kosong objek yang **diabaikan** (robot tetap line following dan tidak menghindar).
- Pola berulang setiap 4 objek: setelah objek ke-4, urutan kembali ke objek ke-1.
- Default: objek 1 dan 4 dicentang, objek 2 dan 3 kosong. Urutannya menjadi: 1 obstacle, 2 abaikan, 3 abaikan, 4 obstacle, 5 obstacle (kembali ke objek 1), 6 abaikan, dst.
- Pola disimpan ke EEPROM dan langsung dipakai setelah tombol **Update & Simpan ke EEPROM**.
- Jika keempat checkbox kosong, robot tidak akan pernah masuk wall follower dari obstacle.
- Objek yang diabaikan tidak dihindari, jadi pastikan objek tersebut tidak berada tepat di jalur garis.
- Counter objek (`objekDeteksiCount`) hanya runtime dan di-reset ke 0 lewat **Mode Debug**.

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
| Kecepatan belok kanan manuver hitam pertama / 90° (`turn90Speed`) | 800 | 0–1023 |
| Jarak maju semua hitam ke-1 (`majuMs`) | 400 | 0–3000 ms |
| Jarak maju semua hitam ke-2 dan seterusnya (`maju2Ms`) | 400 | 0–3000 ms |
| Jarak mundur semua hitam ke-1 (`mundurMs`) | 200 | 0–3000 ms |
| Jarak mundur semua hitam ke-2 dan seterusnya (`mundur2Ms`) | 200 | 0–3000 ms |
| Lama putar balik semua hitam ke-1 (`putarBalikMs`) | 600 | 0–3000 ms |
| Lama putar balik semua hitam ke-2 dan seterusnya (`putarBalik2Ms`) | 600 | 0–3000 ms |
| Lama belok kanan manuver hitam pertama (`belok90Ms`; total arc ×2) | 300 | 0–3000 ms |
| Kp | 140.00 | 0–2000 |
| Ki | 0.00 | 0–2000 |
| Kd | 600.00 | 0–2000 |
| Jarak deteksi obstacle depan (`obstacleCm`) | 20 cm | 2–200 cm |
| Kecepatan belok obstacle (`obstacleTurnSpeed`) | 800 | 0–1023 |
| Lama belok obstacle kanan/kiri (`obstacleTurnMs`) | 300 ms | 0–3000 ms |
| Jeda deteksi obstacle berikutnya (`obstacleCooldownMs`) | 300 ms | 0–5000 ms |
| Pola 4 objek (`polaObjek`) | objek 1 & 4 | checkbox objek 1–4 |
| Kecepatan dasar wall follower (`wallBaseSpeed`) | 450 | 0–1023 |
| Jarak target dinding kiri/kanan (`wallTargetCm`) | 20 cm | 2–200 cm |
| Jarak maksimum deteksi dinding (`wallMaxCm`) | 100 cm | 5–400 cm |
| Kp wall follower (`KpWall`) | 30.00 | 0–2000 |
| Ki wall follower (`KiWall`) | 0.00 | 0–2000 |
| Kd wall follower (`KdWall`) | 80.00 | 0–2000 |

> Nilai default ini titik awal. Tuning paling berpengaruh: turunkan `baseSpeed` jika zigzag, naikkan `Kd` untuk meredam osilasi, dan naikkan `Kp` jika robot lambat kembali ke garis.

### Perilaku sensor khusus

| Pola sensor | Aksi robot |
|---|---|
| S1, S2, S3 hitam (3 sensor kiri) | Tetap lurus. Integral dan derivative direset agar tidak berbelok. |
| S2, S3, S4 hitam (3 sensor kanan) | Default: ditangani **PID line follower** dengan error `+2`, jadi robot berbelok kanan secara mulus/bertahap. Mode putar 90° open-loop hanya aktif jika `BELOK_KANAN_90_AKTIF = true` di kode. |
| S1, S2, S3, S4 hitam (semua) | Setiap area semua-hitam yang ada objek di depannya menjalankan manuver **maju, berhenti, mundur, putar balik**. Manuver **ke-1** diakhiri **belok kanan mulus**; manuver **ke-2 dan seterusnya** berhenti setelah putar balik tanpa belok kanan. |

Catatan manuver semua-hitam:

- Karena tidak ada encoder, **“jarak maju”, “jarak mundur”, dan sudut putar diatur sebagai durasi waktu (ms)**. Kalibrasi nilainya sesuai kecepatan robot.
- Manuver dijalankan **setiap area semua-hitam yang ada objek di depannya**. Setelah maju, robot berhenti sebentar, mundur, lalu berputar balik. Manuver **ke-1** memakai `majuMs`, `mundurMs`, `putarBalikMs`; manuver **ke-2 dan seterusnya** memakai `maju2Ms`, `mundur2Ms`, `putarBalik2Ms`.
- **Manuver pertama** diakhiri **belok kanan mulus** (arc) untuk masuk cabang. Arc memakai `turn90Speed` dan total durasi `belok90Ms × 2`. Roda dalam berhenti secara default (`BELOK_SETELAH_MANEUVER_INNER_PWM = 0`); isi 100–200 jika ingin roda dalam tetap maju pelan.
- **Manuver kedua dan seterusnya** hanya sampai putar balik, **tanpa belok kanan**. Setelah itu robot kembali ke line following.
- Setiap area hitam hanya dievaluasi sekali; manuver tidak terpicu berulang selama robot masih berada di area hitam yang sama. Area hitam berikutnya (setelah ada sensor putih) boleh memicu manuver lagi, termasuk untuk objek kedua dan seterusnya.
- Manuver semua-hitam dibatasi **maksimal 4 kali per sesi** untuk mencegah gerakan tanpa henti. Counter di-reset lewat **Mode Debug**.
- **Putaran tidak mencari garis.** Robot berhenti berputar setelah durasi habis, lalu kontrol PID aktif kembali.
- Durasi **maju, mundur, dan putar balik** dapat diubah langsung dari web dan dipisahkan untuk manuver ke-1 vs ke-2+. Field `turn90Speed`/`belok90Ms` dipakai untuk belok kanan pada manuver hitam pertama, dan juga untuk mode opsional putaran 90° 3 kanan.
- **Event semua-hitam lainnya tidak punya logika khusus.** Robot tidak berhenti dan tidak manuver; PID line follower lanjut memakai `lastError`. Ini mencegah manuver berulang di area hitam yang sama.
- Setiap area hitam dievaluasi sekali. Jika saat evaluasi tidak ada objek, area tersebut tidak memicu manuver. Area hitam berikutnya setelah ada sensor putih akan dievaluasi lagi, termasuk untuk objek kedua dan seterusnya.
- Manuver semua-hitam dibatasi **maksimal 4 kali per sesi**. Counter di-reset lewat tombol **Mode Debug**.
- Counter semua-hitam ditampilkan di Serial Monitor (`allBlack: 0/4`) dan di status langsung web (`all-black 0/4`).
- **Objek yang dimaksud** adalah objek yang terbaca sensor ultrasonik depan pada jarak valid `<= obstacleCm`. Deteksi ini terpisah dari pola 4 objek; pola tetap dipakai untuk obstacle avoidance/wall follower.
- **Pola 3 sensor kanan hitam** secara default ditangani PID line follower, bukan putaran 90° open-loop. `hitungError()` mengembalikan error `+2`, lalu PID membuat motor kiri lebih cepat dan motor kanan lebih lambat sehingga robot berbelok kanan mulus.
- Saat masuk pola 3 kanan, `lastError` disamakan dengan `+2` dan integral direset agar suku derivative tidak memberi sentakan awal. Setelah itu PID berjalan normal.
- Mode putar 90° lama masih tersedia tetapi **nonaktif secara default**. Ubah `const bool BELOK_KANAN_90_AKTIF = false;` menjadi `true` di `line-follower.ino` jika ingin kembali ke putaran 90° satu kali per sesi. Saat mode itu aktif, counter `belokKanan` ditampilkan di Serial Monitor (`belokKanan: 0/1`) dan status web.
- Menekan **Mode Debug** saat manuver berlangsung akan langsung menghentikan motor.

### Obstacle avoidance dan wall follower

Alur state robot:

```text
LINE FOLLOWING
   │ sensor ultrasonik depan mendeteksi objek
   ▼
Pola 4 objek dari web, misalnya: 1 = obstacle, 2 = abaikan,
3 = abaikan, 4 = obstacle, lalu berulang
   │ hanya objek yang dicentang sebagai obstacle
   ▼
BERHENTI (250 ms)
   ▼
┌ obstacle tertangani ke-1, ke-3, ... → belok KANAN 90° → wall follower KIRI
└ obstacle tertangani ke-2, ke-4, ... → belok KIRI 90°  → wall follower KANAN
   │ minimal 1 sensor garis (S1–S4) mendeteksi hitam
   ▼
LINE FOLLOWING
```

Cara kerja:

1. Saat berada di mode line follower, sensor ultrasonik depan dibaca setiap ±60 ms.
2. Sebuah objek dianggap terdeteksi jika jarak depan ≤ `obstacleCm` selama **dua pembacaan berturut-turut**. Ini mengurangi false trigger akibat noise HC-SR04.
3. Setiap objek **dihitung satu kali**. Setelah objek lewat (jarak kembali > `obstacleCm + 5 cm` selama ±250 ms), robot siap menghitung objek berikutnya.
4. Pola keputusan objek memakai 4 checkbox di web. Contoh default:
   - Objek ke-**1** → **obstacle**.
   - Objek ke-**2** → **diabaikan**.
   - Objek ke-**3** → **diabaikan**.
   - Objek ke-**4** → **obstacle**.
   - Objek ke-5 kembali mengikuti checkbox objek ke-1, dst.
   - Objek yang diabaikan tidak dihindari. Pastikan objek tersebut tidak berada tepat di jalur garis.
5. Jika dianggap obstacle, robot berhenti lalu memilih sisi dinding berdasarkan urutan obstacle yang sudah ditangani:
   - **Obstacle tertangani ke-1, ke-3, ...** → belok kanan 90°, lalu mengikuti **dinding kiri**.
   - **Obstacle tertangani ke-2, ke-4, ...** → belok kiri 90°, lalu mengikuti **dinding kanan**.
   - Belok memakai `obstacleTurnSpeed` selama `obstacleTurnMs`. Parameter ini **terpisah** dari belok 90° saat deteksi garis (`turn90Speed`/`belok90Ms`).
6. Wall follower memakai PID sendiri: `KpWall`, `KiWall`, `KdWall`. Sensor yang dibaca menyesuaikan sisi dinding:
   - Dinding kiri → sensor ultrasonik kiri, error = `jarak kiri − wallTargetCm`.
   - Dinding kanan → sensor ultrasonik kanan, error = `jarak kanan − wallTargetCm`.
   - Terlalu jauh dari dinding yang diikuti → robot mengoreksi ke arah dinding.
   - Terlalu dekat → robot mengoreksi menjauh dari dinding.
   - Tidak ada dinding dalam `wallMaxCm`:
     - Jika dinding belum pernah terlihat sejak masuk mode wall, robot berjalan lurus untuk mencari dinding.
     - Jika dinding sebelumnya sudah terlihat lalu hilang (misalnya tembok berbelok tajam), robot berbelok **mulus** ke sisi dinding: **kiri** untuk dinding kiri, **kanan** untuk dinding kanan. Roda dalam tidak berhenti/mundur, tetapi tetap maju pelan (`wallBaseSpeed / WALL_LOST_INNER_DIV`). Robot berhenti berbelok saat garis terdeteksi, dinding terlihat lagi, atau batas aman `WALL_LOST_TURN_MS` (1200 ms) habis.
   - Sensor ultrasonik wall follower dibaca maksimal setiap **60 ms**. HC-SR04 butuh jeda antar ping; membaca terlalu cepat bisa menghasilkan echo palsu berupa jarak kecil sehingga robot mengoreksi ke arah yang salah.
7. Nilai PID, `wallBaseSpeed`, `wallTargetCm`, dan `wallMaxCm` **sama untuk kedua sisi**. Hanya sensor dan arah koreksi motor yang dibalik.
8. Robot kembali ke line follower saat **minimal satu sensor garis** (S1–S4) mendeteksi hitam.
9. Agar tidak langsung kembali ke garis lama setelah berbelok obstacle, wall follower baru "siap" mendeteksi garis setelah semua sensor sempat membaca putih selama ±100 ms. Setelah itu, garis pertama yang terdeteksi akan mengakhiri mode wall follower.
10. `obstacleCooldownMs` memberi jeda setelah obstacle ditangani supaya robot tidak langsung memicu obstacle berikutnya saat masih berputar.

Catatan:

- Pola 4 objek disimpan di EEPROM alamat **96** dengan magic `POLA` versi `1`. Bit 0..3 mewakili objek 1..4; bit 1 berarti obstacle.
- Perubahan checkbox langsung disimpan dan diterapkan setelah menekan **Update & Simpan ke EEPROM**.
- Urutan sisi dinding disimpan sebagai counter runtime (`obstacleDilewatiCount`). Menekan **Mode Debug** mereset urutan sehingga obstacle berikutnya kembali ke dinding kiri. Reboot juga mereset urutan.
- Counter deteksi objek (`objekDeteksiCount`) juga runtime. **Mode Debug** mereset ke `0`, sehingga deteksi berikutnya kembali memakai checkbox objek ke-1. Reboot juga mereset counter ini.
- Satu objek dihitung sekali. Objek baru baru dihitung setelah objek sebelumnya berada di luar `obstacleCm + 5 cm` selama ±250 ms. Ini mencegah satu objek terhitung berkali-kali.
- Saat dinding aktif hilang setelah sempat terlihat, robot masuk mode pencarian: berbelok mulus ke sisi dinding (kiri/kanan) selama maksimal `WALL_LOST_TURN_MS` (1200 ms). Roda dalam tetap maju pelan sebesar `wallBaseSpeed / WALL_LOST_INNER_DIV` (default pembagi 4), jadi tidak berhenti atau mundur. Badge web berubah menjadi `WALL KIRI / CARI` atau `WALL KANAN / CARI`, dan Serial Monitor menampilkan `wallCari: YA`. Mode ini berakhir saat garis terdeteksi, dinding terlihat lagi, atau batas waktu habis.
- Jika dinding belum pernah terlihat sejak masuk mode wall, robot tetap berjalan lurus (bukan berputar) agar tidak spin di area terbuka.
- Objek yang diabaikan **tidak dihindari**. Robot tetap mengikuti garis, jadi pastikan objek tersebut tidak berada tepat di jalur garis.
- Semua durasi belok memakai waktu (ms), bukan encoder/IMU, jadi kalibrasi `obstacleTurnMs` sesuai kecepatan dan permukaan lantai. Nilai yang sama dipakai untuk belok kanan maupun kiri.
- `obstacleTurnMs`, `obstacleTurnSpeed`, PID wall, dan jarak target dapat diubah dari web lalu disimpan ke EEPROM.
- Saat wall follower aktif, status web menampilkan `robot WALL`, `sisi` (`kiri`/`kanan`), jarak depan/kiri/kanan, dan `wall err`. Serial Monitor juga menampilkan nilai yang sama.

### Jika wall follower tidak bekerja

1. Lihat badge **Gerak** di web. Jika masih `LINE`, robot belum masuk mode wall. Tekan **Test Wall Kiri** atau **Test Wall Kanan** untuk memastikan.
2. Buka **Mode Debug** dan periksa nilai `kiri`/`kanan`:
   - Saat ada dinding, nilainya harus mendekati jarak sebenarnya.
   - Nilai `400` berarti sensor tidak menerima pantulan (tidak ada dinding / kabel / sensor bermasalah).
   - Nilai kecil yang tidak wajar (misalnya `0`–`2` cm padahal tidak ada dinding) biasanya echo palsu. Pastikan sensor tidak diping terlalu cepat dan tidak saling mengganggu.
3. Periksa sisi dinding yang aktif. Jika badge menunjukkan `WALL KANAN`, robot membaca sensor kanan; roda kiri memang bisa lebih cepat saat mengoreksi ke kanan. Itu normal, bukan tanda mengikuti dinding kiri.
4. Jika tidak ada dinding dalam `wallMaxCm`:
   - Dinding belum pernah terlihat → robot berjalan lurus mencari dinding; ini bukan kerusakan.
   - Dinding sebelumnya terlihat lalu hilang → robot berbelok mulus ke sisi dinding (badge `WALL ... / CARI`). Roda dalam tetap maju pelan, bukan berhenti. Ini perilaku untuk mengikuti tikungan tajam tembok. Jika robot berputar terus, periksa nilai `wallMaxCm` dan pastikan setelah tikungan memang ada garis.
5. Periksa pemasangan sensor ultrasonik kiri. `ECHO_KIRI` memakai GPIO 2, yang juga terhubung ke LED onboard pada banyak board ESP32 Dev Module. Jika pembacaan kiri tidak stabil, coba pindahkan `ECHO_KIRI` ke GPIO lain yang aman (misalnya GPIO 16 atau 17) dan sesuaikan kode serta wiring.
6. Pastikan sensor garis tidak langsung mengakhiri wall follower. Setelah berbelok, wall follower baru kembali ke line setelah semua sensor garis sempat putih ±100 ms. Jika badge cepat berubah dari `WALL ...` ke `LINE`, berarti garis terdeteksi lebih dulu.
7. Sesuaikan `wallTargetCm`, `wallMaxCm`, `wallBaseSpeed`, dan `KpWall`/`KdWall` di web. Mulai dengan `KiWall = 0`.

### Cara kerja penyimpanan

1. Saat tombol **Update** ditekan, ESP32 memvalidasi nilai dari form.
2. Nilai PID/kecepatan, pengaturan manuver, pengaturan obstacle/wall follower, serta pola 4 objek ditulis ke EEPROM menggunakan `EEPROM.put()` lalu `EEPROM.commit()`.
3. Setelah berhasil disimpan, ESP32 **membaca ulang EEPROM** menggunakan `EEPROM.get()`.
4. Hasil pembacaan divalidasi, lalu diterapkan ke variabel aktif.
5. Jika penyimpanan gagal, nilai lama tetap dipakai dan web menampilkan pesan error.
6. Saat boot, ESP32 membaca EEPROM. Jika kosong, rusak, atau magic/version tidak cocok, nilai **default otomatis ditulis** ke EEPROM.
7. Pengaturan manuver disimpan di alamat EEPROM terpisah agar nilai PID yang sudah ada tidak hilang saat fitur manuver ditambahkan.
8. Saat firmware baru pertama kali dijalankan, pengaturan manuver versi lama dimigrasikan ke v6: `turn90Speed` lama tetap dipakai (untuk v1), `mundurMs` diisi default `200 ms` bila belum ada, `belok90Ms`/`putarBalikMs` diisi default `300/600 ms` bila belum ada, dan `putarBalik2Ms`/`maju2Ms`/`mundur2Ms` disalin dari nilai manuver ke-1 agar tuning lama tetap terpakai untuk manuver kedua.
9. Pengaturan obstacle/wall follower disimpan terpisah di alamat **64** dengan magic `WALL` dan versi `1`. Ukuran emulasi EEPROM dinaikkan dari 64 menjadi **128 byte**; library EEPROM ESP32 mempertahankan 64 byte lama saat ukuran diperbesar, sehingga tuning line follower dan manuver tidak hilang.
10. Pola 4 objek disimpan terpisah di alamat **96** dengan magic `POLA` dan versi `1`, berukuran 8 byte. Nilai default `objek 1 & 4 obstacle` ditulis otomatis jika area ini masih kosong/rusak, sehingga perilaku lama tetap sama.
11. Jika magic/version pengaturan obstacle/wall atau pola objek tidak cocok (misalnya pertama kali setelah update), hanya bagian tersebut yang diisi default; tuning lain tetap dipertahankan.

> Pada ESP32, library `EEPROM` merupakan emulasi penyimpanan di flash/NVS, bukan EEPROM fisik. Data tetap tersimpan saat reboot atau daya dimatikan. Menghapus seluruh flash (erase flash) akan mengembalikan nilai ke default. Untuk reset tanpa erase flash, cukup isi kembali nilai default melalui web.

> Perubahan langsung dipakai tanpa restart. Sebaiknya atur parameter saat robot sedang dipegang atau dimatikan agar aman.

## Tuning PID

Buka Serial Monitor dengan baud rate **115200**. Contoh output:

```text
Sensor: 0110 | err: 0 | I: 0.0 | PWM L: 560 R: 560 | mode: NORMAL | allBlack: 0/4 | 3kanan: PID | obstacle: 0 nextWall: KIRI | objek: 0 pola: 1,4 nextObjek: OBSTACLE | robot: LINE | sisi: kiri | depan: 45cm kiri: 400cm kanan: 400cm wallErr: 0.0 wallCari: tidak | base: 560 turn:800 turn90:800 maju:400 maju2:400 mundur:200 mundur2:200 putar:600 putar2:600 belok90:300ms Kp:140.0 Ki:0.00 Kd:600.0
```

Keterangan:

- `Sensor: 0110` → S2 dan S3 mendeteksi garis (posisi tengah).
- `err` → posisi garis diskrit (`-3` kiri jauh sampai `+3` kanan jauh, `0` tengah).
- `I` → akumulasi integral (dibatasi).
- `PWM L / R` → output PWM motor (rentang -1023 sampai 1023). Di mode debug nilainya `0`.
- `mode` → `NORMAL` atau `DEBUG`.
- `allBlack` → jumlah manuver semua-hitam yang sudah dijalankan (maksimal 4). Manuver jalan setiap area semua-hitam yang ada objek di depan.
- `3kanan` → `PID` jika pola 3 kanan ditangani PID mulus (default), atau `90 0/1` jika mode 90° opsional diaktifkan.
- `obstacle` → jumlah obstacle yang sudah berhasil dilewati.
- `nextWall` → sisi dinding untuk **obstacle tertangani** berikutnya (`KIRI`/`KANAN`).
- `objek` → jumlah objek yang sudah terdeteksi (termasuk yang diabaikan).
- `pola` → pola 4 objek aktif, misalnya `1,4` berarti objek 1 dan 4 obstacle; `tidak ada` berarti semuanya diabaikan.
- `nextObjek` → keputusan untuk objek berikutnya: `OBSTACLE` atau `abaikan`.
- `turn` → kecepatan putar balik saat semua sensor hitam.
- `turn90` → kecepatan belok kanan pada manuver semua-hitam pertama; juga dipakai putaran 90° opsional pola 3 kanan.
- `maju` → durasi maju lurus manuver semua-hitam **ke-1**.
- `maju2` → durasi maju lurus manuver semua-hitam **ke-2 dan seterusnya**.
- `mundur` → durasi mundur sebelum putar balik manuver **ke-1**.
- `mundur2` → durasi mundur sebelum putar balik manuver **ke-2 dan seterusnya**.
- `putar` → durasi putar balik manuver semua-hitam **ke-1**.
- `putar2` → durasi putar balik manuver semua-hitam **ke-2 dan seterusnya**.
- `belok90` → durasi dasar belok kanan manuver hitam pertama; arc total memakai `belok90 × 2`. Juga dipakai putaran 90° opsional pola 3 kanan.
- `robot` → mode gerak saat ini: `LINE`, `WALL` (wall follower), atau `OBSTACLE` (sedang berbelok obstacle).
- `sisi` → sisi dinding yang diikuti: `kiri` atau `kanan`.
- `depan` → jarak terakhir sensor ultrasonik depan.
- `kiri` / `kanan` → jarak terakhir sensor ultrasonik kiri dan kanan.
- `wallErr` → error PID wall follower (`jarak sisi aktif − wallTargetCm`).
- `wallCari` → `YA` jika dinding yang diikuti hilang dan robot sedang berbelok mencari garis/dinding; `tidak` jika normal.

Langkah tuning yang disarankan:

1. Pastikan keempat sensor membaca garis dengan benar (pakai project `sensor-test`).
2. Mulai dengan `Ki = 0`.
3. Set `baseSpeed` rendah dulu (mis. 350-450) saat tuning.
4. Naikkan `Kp` sampai robot mulai mengikuti garis tapi masih agak lambat merespons.
5. Naikkan `Kd` sampai zigzag berkurang.
6. Naikkan `baseSpeed` bertahap setelah respons stabil.
7. Tambahkan `Ki` kecil (mis. 0.1-1.0) hanya jika robot punya bias belok ke satu sisi.
8. Untuk obstacle/wall follower, tuning terpisah:
   - Pastikan sensor depan membaca obstacle pada jarak yang aman, lalu sesuaikan `obstacleCm`.
   - Kalibrasi `obstacleTurnMs` dan `obstacleTurnSpeed` sampai putaran mendekati 90° (dipakai untuk belok kanan maupun kiri).
   - Atur `wallTargetCm` sesuai posisi pemasangan sensor kiri/kanan. Nilainya sama untuk kedua sisi.
   - Mulai `KpWall` kecil (20–30), `KiWall = 0`, lalu naikkan `KdWall` sampai gerak mengikuti dinding tidak zigzag.
   - `wallBaseSpeed` bisa lebih rendah dari `baseSpeed` agar wall follower lebih stabil.
   - Uji obstacle pertama (dinding kiri) dan obstacle kedua (dinding kanan). Tekan **Mode Debug** untuk mereset urutan sisi dinding bila perlu.
   - Atur checkbox **Pola 4 objek** sesuai lintasan: centang objek yang harus dihindari, kosongkan yang harus dilewati. Tekan **Mode Debug** untuk mereset counter objek sebelum uji ulang.

Gejala umum:

| Gejala | Solusi |
|---|---|
| Robot zig-zag cepat | Turunkan `Kp` / turunkan `baseSpeed` / naikkan `Kd` |
| Robot lambat merespons tikungan | Naikkan `Kp` sedikit atau turunkan `baseSpeed` |
| Robot bergetar halus | Turunkan `Kd` sedikit |
| Robot keluar garis saat cepat | Turunkan `baseSpeed` |
| Robot berbelok ke arah salah | Periksa urutan sensor kiri–kanan atau tukar kabel motor |
| Belok kanan 3 sensor terlalu tajam / menyalip garis | Turunkan `Kp` atau `baseSpeed`; cek juga reset derivative saat masuk pola 3 kanan |
| Belok kanan 3 sensor kurang tajam | Naikkan `Kp` sedikit atau turunkan `baseSpeed` |
| Putaran 90° opsional 3 kanan kurang tajam | Naikkan `belok90Ms` atau `turn90Speed` |
| Putaran 90° opsional 3 kanan overshoot | Turunkan `belok90Ms` atau `turn90Speed` |
| Manuver semua-hitam tidak terpicu | Pastikan sensor ultrasonik depan membaca objek `<= obstacleCm`, dan robot sudah keluar dari area hitam sebelumnya (ada sensor putih) agar area baru dievaluasi |
| Objek kedua/ketiga tidak memicu manuver | Cek counter `allBlack`; batasnya 4 per sesi. Tekan **Mode Debug** untuk reset counter |
| Belok kanan manuver hitam pertama kurang tajam | Naikkan `belok90Ms` atau `turn90Speed` |
| Belok kanan manuver hitam pertama overshoot | Turunkan `belok90Ms` atau `turn90Speed` |
| Manuver kedua/ketiga ikut belok kanan | Seharusnya tidak; arc hanya jalan saat `semuaHitamCount == 1`. Jika tetap berbelok, kemungkinan itu PID pola 3 kanan setelah manuver, bukan arc manuver |
| Robot maju terlalu jauh sebelum berbalik (manuver ke-1) | Turunkan `majuMs` |
| Robot maju terlalu jauh sebelum berbalik (manuver ke-2+) | Turunkan `maju2Ms` |
| Robot mundur terlalu jauh / menabrak belakang (manuver ke-1) | Turunkan `mundurMs` |
| Robot mundur terlalu jauh / menabrak belakang (manuver ke-2+) | Turunkan `mundur2Ms` |
| Robot kurang punya ruang saat berbalik (manuver ke-1) | Naikkan `mundurMs` |
| Robot kurang punya ruang saat berbalik (manuver ke-2+) | Naikkan `mundur2Ms` |
| Putar balik manuver ke-1 kurang / tidak sampai 180° | Naikkan `putarBalikMs` atau `turnSpeed` |
| Putar balik manuver ke-1 kelebihan / berputar terlalu jauh | Turunkan `putarBalikMs` atau `turnSpeed` |
| Putar balik manuver ke-2 dan seterusnya kurang / tidak sampai 180° | Naikkan `putarBalik2Ms` atau `turnSpeed` |
| Putar balik manuver ke-2 dan seterusnya kelebihan | Turunkan `putarBalik2Ms` atau `turnSpeed` |
| Obstacle tidak terdeteksi | Naikkan `obstacleCm`, pastikan sensor depan tidak terhalang, dan sensor mengarah horizontal |
| Objek ke-2/ke-3 ikut dihindari | Buka web, kosongkan checkbox objek yang tidak ingin dihindari, lalu simpan. Reset counter lewat **Mode Debug** sebelum uji ulang |
| Pola objek bergeser / objek yang dicentang tidak dihindari | Kemungkinan ada objek yang terlewat saat `obstacleCooldownMs` masih aktif. Kecilkan `obstacleCooldownMs` (misalnya 0–300 ms) atau reset lewat **Mode Debug** |
| Semua objek diabaikan | Pastikan minimal satu checkbox **Pola 4 objek** dicentang lalu tekan **Update & Simpan ke EEPROM** |
| Objek yang sama terhitung berkali-kali | Pastikan jarak sempat > `obstacleCm + 5 cm` selama ±250 ms; naikkan `OBJEK_CLEAR_MS` di kode bila perlu |
| Robot menabrak objek yang diabaikan | Objek yang diabaikan tidak dihindari; pindahkan objek dari jalur garis atau ubah pola deteksi |
| Robot berhenti terlalu dekat obstacle | Naikkan `obstacleCm` |
| Robot berhenti terlalu jauh dari obstacle | Turunkan `obstacleCm` |
| Belok obstacle kurang 90° (kanan/kiri) | Naikkan `obstacleTurnMs` atau `obstacleTurnSpeed` |
| Belok obstacle overshoot (kanan/kiri) | Turunkan `obstacleTurnMs` atau `obstacleTurnSpeed` |
| Obstacle terpicu berulang saat robot berputar | Naikkan `obstacleCooldownMs` |
| Wall follower zigzag | Turunkan `KpWall`/`KdWall` atau `wallBaseSpeed` |
| Robot terlalu jauh dari dinding kiri/kanan | Turunkan `wallTargetCm` |
| Robot terlalu dekat / menabrak dinding kiri/kanan | Naikkan `wallTargetCm` |
| Wall follower kehilangan dinding | Naikkan `wallMaxCm` atau sesuaikan `wallTargetCm` |
| Tembok berbelok tajam tetapi robot tetap lurus | Robot hanya berbelok jika dinding sempat terlihat lalu hilang. Pastikan sensor aktif sempat membaca dinding sebelum tikungan; cek badge `WALL ... / CARI` |
| Roda dalam berhenti/mundur saat dinding hilang | Pastikan memakai firmware terbaru; pada mode CARI, roda dalam maju `wallBaseSpeed / WALL_LOST_INNER_DIV`. Kecilkan `WALL_LOST_INNER_DIV` jika ingin roda dalam lebih lambat |
| Belok kiri/kanan saat dinding hilang kurang tajam | Kecilkan `WALL_LOST_INNER_DIV` (mis. 3) atau naikkan `WALL_LOST_TURN_MS` |
| Belok kiri/kanan saat dinding hilang terlalu tajam | Besarkan `WALL_LOST_INNER_DIV` (mis. 5–6) |
| Robot berputar terus saat dinding hilang | Setelah `WALL_LOST_TURN_MS` (1200 ms) robot berhenti berputar dan jalan lurus. Jika masih berputar, pastikan garis setelah tikungan benar-benar terdeteksi dan `wallMaxCm` tidak terlalu kecil |
| Wall follower tidak pernah aktif | Pastikan obstacle terdeteksi, atau tekan **Test Wall Kiri/Kanan**; cek badge **Gerak** |
| Roda kiri terus cepat saat wall follower | Cek badge sisi aktif dan nilai `kiri`/`kanan` di Mode Debug; bisa jadi sisi aktif kanan, atau sensor kiri membaca jarak kecil palsu |
| Dinding kanan tidak dikoreksi / arah salah | Pastikan sensor kanan berfungsi; arah koreksi otomatis dibalik, PID tetap sama |
| Urutan sisi dinding tidak sesuai | Tekan **Mode Debug** untuk reset; obstacle berikutnya kembali ke dinding kiri |
| Robot tidak kembali ke line follower | Pastikan sensor garis berfungsi; robot perlu melihat semua sensor putih sebentar sebelum bisa mendeteksi garis baru |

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

Fitur obstacle evasion dan wall follower sudah aktif. Beberapa hal yang masih bisa dikembangkan:

- Wall follower memakai sensor kiri dan kanan secara bergantian: obstacle tertangani ke-1/ke-3/... mengikuti dinding kiri, ke-2/ke-4/... mengikuti dinding kanan.
- Pola 4 objek dapat diatur dari web (checkbox) dan disimpan di EEPROM.
- Urutan sisi dinding bersifat runtime dan dapat di-reset lewat **Mode Debug**.
- Belum ada deteksi obstacle saat wall follower aktif; obstacle hanya diperiksa pada mode line follower.
- Durasi belok masih berbasis waktu (tanpa encoder/IMU), sehingga perlu kalibrasi di lapangan.
- Jika diinginkan, urutan sisi dinding bisa dibuat tetap (selalu kiri atau selalu kanan) melalui pengaturan tambahan di web.
- Manuver tambahan (misalnya obstacle saat wall follower) dapat ditambahkan sebagai state baru agar tidak mengganggu PID line follower.
