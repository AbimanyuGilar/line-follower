#pragma once

#include <Arduino.h>

// Halaman web disimpan di flash (PROGMEM) agar tidak menghabiskan RAM.
// Token {{...}} akan diisi oleh handleRoot() di line-follower.ino.
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="id">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Line Follower PID</title>
  <style>
    :root {
      color-scheme: dark;
      --bg: #0b1220;
      --card: #111c30;
      --line: #24344f;
      --text: #e6edf7;
      --muted: #8ba0bd;
      --accent: #22c55e;
      --accent2: #16a34a;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      min-height: 100vh;
      padding: 24px 16px;
      background: radial-gradient(circle at top, #14233d, var(--bg) 55%);
      color: var(--text);
      font-family: system-ui, -apple-system, "Segoe UI", Roboto, sans-serif;
    }
    .card {
      max-width: 760px;
      margin: 0 auto;
      background: var(--card);
      border: 1px solid var(--line);
      border-radius: 18px;
      padding: 24px;
      box-shadow: 0 20px 50px rgba(0, 0, 0, 0.35);
    }
    h1 { margin: 0 0 6px; font-size: 1.45rem; }
    .sub {
      margin: 0 0 22px;
      color: var(--muted);
      font-size: 0.92rem;
      line-height: 1.5;
    }
    .grid {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 16px;
    }
    @media (max-width: 620px) {
      .grid { grid-template-columns: 1fr; }
    }
    label {
      display: block;
      margin-bottom: 7px;
      color: #c8d5e6;
      font-size: 0.85rem;
      font-weight: 600;
    }
    input {
      width: 100%;
      padding: 11px 13px;
      border-radius: 10px;
      border: 1px solid #355073;
      background: #0a1424;
      color: var(--text);
      font-size: 1rem;
    }
    input:focus {
      outline: 2px solid var(--accent);
      outline-offset: 1px;
      border-color: transparent;
    }
    .checks {
      display: flex;
      flex-wrap: wrap;
      gap: 10px;
      margin: 8px 0 18px;
    }
    .check {
      display: inline-flex;
      align-items: center;
      gap: 8px;
      width: auto;
      margin: 0;
      padding: 9px 12px;
      border: 1px solid #355073;
      border-radius: 10px;
      background: #0a1424;
      color: var(--text);
      font-size: 0.85rem;
      font-weight: 700;
      cursor: pointer;
    }
    .check input {
      width: auto;
      margin: 0;
      padding: 0;
      accent-color: var(--accent);
    }
    button {
      width: 100%;
      margin-top: 22px;
      padding: 13px 16px;
      border: 0;
      border-radius: 11px;
      background: linear-gradient(180deg, var(--accent), var(--accent2));
      color: #04220f;
      font-size: 1rem;
      font-weight: 800;
      cursor: pointer;
    }
    button:active { transform: translateY(1px); }
    .modebar {
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      justify-content: space-between;
      gap: 12px;
      margin-bottom: 16px;
      padding: 14px;
      border: 1px solid var(--line);
      border-radius: 14px;
      background: #0d1727;
    }
    .mode-label {
      margin-right: 8px;
      color: var(--muted);
      font-size: 0.8rem;
    }
    .badge {
      display: inline-block;
      padding: 4px 10px;
      border-radius: 999px;
      font-size: 0.75rem;
      font-weight: 800;
      letter-spacing: 0.04em;
    }
    .badge.normal {
      color: #86efac;
      background: rgba(34, 197, 94, 0.12);
      border: 1px solid rgba(34, 197, 94, 0.45);
    }
    .badge.debug {
      color: #fde68a;
      background: rgba(245, 158, 11, 0.12);
      border: 1px solid rgba(245, 158, 11, 0.45);
    }
    .badge.move-line {
      color: #93c5fd;
      background: rgba(59, 130, 246, 0.12);
      border: 1px solid rgba(59, 130, 246, 0.45);
    }
    .badge.move-wall {
      color: #86efac;
      background: rgba(34, 197, 94, 0.12);
      border: 1px solid rgba(34, 197, 94, 0.45);
    }
    .badge.move-obstacle {
      color: #fde68a;
      background: rgba(245, 158, 11, 0.12);
      border: 1px solid rgba(245, 158, 11, 0.45);
    }
    .badge.move-stop {
      color: #cbd5e1;
      background: rgba(148, 163, 184, 0.12);
      border: 1px solid rgba(148, 163, 184, 0.45);
    }
    .mode-actions {
      display: flex;
      flex-wrap: wrap;
      gap: 8px;
    }
    .mode-actions form { margin: 0; }
    .btn {
      width: auto;
      margin-top: 0;
      padding: 9px 13px;
      border: 1px solid #355073;
      border-radius: 9px;
      background: #1e293b;
      color: var(--text);
      font-size: 0.82rem;
      font-weight: 800;
      line-height: 1.1;
      cursor: pointer;
    }
    .btn:hover { background: #24344f; }
    .btn.normal {
      border-color: rgba(34, 197, 94, 0.5);
      color: #86efac;
    }
    .btn.debug {
      border-color: rgba(245, 158, 11, 0.5);
      color: #fde68a;
    }
    .btn.wall {
      border-color: rgba(59, 130, 246, 0.5);
      color: #93c5fd;
    }
    .live {
      margin-bottom: 18px;
      padding: 14px;
      border: 1px solid var(--line);
      border-radius: 14px;
      background: #0d1727;
    }
    .live-head {
      display: flex;
      flex-wrap: wrap;
      justify-content: space-between;
      gap: 10px;
      margin-bottom: 10px;
      color: var(--muted);
      font-size: 0.78rem;
    }
    .pills {
      display: flex;
      flex-wrap: wrap;
      gap: 8px;
    }
    .pill {
      padding: 7px 11px;
      border: 1px solid #355073;
      border-radius: 8px;
      background: #0a1424;
      color: #8ba0bd;
      font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
      font-size: 0.8rem;
      font-weight: 700;
    }
    .pill.on {
      color: #86efac;
      border-color: rgba(34, 197, 94, 0.5);
      background: rgba(34, 197, 94, 0.1);
    }
    .hint {
      margin-top: 10px;
      color: var(--muted);
      font-size: 0.78rem;
    }
    .section-title {
      margin: 26px 0 4px;
      font-size: 1rem;
      color: var(--text);
    }
    .section-sub {
      margin: 0 0 14px;
      color: var(--muted);
      font-size: 0.82rem;
      line-height: 1.5;
    }
    .notice {
      margin: 0 0 18px;
      padding: 12px 14px;
      border-radius: 10px;
      font-size: 0.9rem;
    }
    .notice.ok {
      background: rgba(34, 197, 94, 0.12);
      border: 1px solid rgba(34, 197, 94, 0.45);
      color: #86efac;
    }
    .notice.err {
      background: rgba(239, 68, 68, 0.12);
      border: 1px solid rgba(239, 68, 68, 0.45);
      color: #fca5a5;
    }
    .meta {
      margin-top: 22px;
      padding-top: 16px;
      border-top: 1px solid var(--line);
      color: var(--muted);
      font-size: 0.82rem;
      line-height: 1.8;
    }
    code {
      background: #0a1424;
      border: 1px solid #24344f;
      border-radius: 6px;
      padding: 2px 6px;
      color: #bfdbfe;
    }
  </style>
</head>
<body>
  <main class="card">
    <h1>Line Follower PID</h1>
    <p class="sub">
      Atur kecepatan dan konstanta PID. Tekan <strong>Update</strong> untuk
      menyimpan ke EEPROM. Nilai langsung dipakai tanpa restart.
    </p>
    {{NOTICE}}

    <div class="modebar">
      <div class="mode-info">
        <span class="mode-label">Mode aktif</span>
        <span id="modeBadge" class="badge {{MODE_CLASS}}">{{MODE}}</span>
        <span class="mode-label" style="margin-left:12px;">Gerak</span>
        <span id="moveBadge" class="badge {{GERAK_CLASS}}">{{GERAK}}</span>
      </div>
      <div class="mode-actions">
        <form method="POST" action="/mode/normal">
          <button type="submit" class="btn normal">Mode Normal</button>
        </form>
        <form method="POST" action="/mode/debug">
          <button type="submit" class="btn debug">Mode Debug</button>
        </form>
        <form method="POST" action="/mode/wall-kiri"
              onsubmit="return confirm('Robot akan bergerak mengikuti dinding kiri. Letakkan di area aman dan tanpa garis agar tidak langsung kembali ke line.');">
          <button type="submit" class="btn wall">Test Wall Kiri</button>
        </form>
        <form method="POST" action="/mode/wall-kanan"
              onsubmit="return confirm('Robot akan bergerak mengikuti dinding kanan. Letakkan di area aman dan tanpa garis agar tidak langsung kembali ke line.');">
          <button type="submit" class="btn wall">Test Wall Kanan</button>
        </form>
      </div>
    </div>

    <div class="live">
      <div class="live-head">
        <span>Status langsung</span>
        <span id="liveInfo">err {{ERROR}} &middot; PWM L {{PWML}} R {{PWMR}}</span>
      </div>
      <div class="pills">
        <span class="pill" id="s0">S1</span>
        <span class="pill" id="s1">S2</span>
        <span class="pill" id="s2">S3</span>
        <span class="pill" id="s3">S4</span>
      </div>
      <div class="hint" id="distanceInfo">robot - &middot; sisi - &middot; depan - cm &middot; kiri - cm &middot; kanan - cm &middot; wall err -</div>
      <div class="hint" id="modeHint">{{MODE_HINT}}</div>
    </div>

    <form method="POST" action="/save">
      <div class="grid">
        <div>
          <label for="speed">Kecepatan dasar (0&ndash;1023)</label>
          <input id="speed" name="speed" type="number" min="0" max="1023" step="1" value="{{SPEED}}" required>
        </div>
        <div>
          <label for="maxspeed">Kecepatan maksimum (0&ndash;1023)</label>
          <input id="maxspeed" name="maxspeed" type="number" min="0" max="1023" step="1" value="{{MAXSPEED}}" required>
        </div>
        <div>
          <label for="turnspeed">Kecepatan putar balik / semua hitam (0&ndash;1023)</label>
          <input id="turnspeed" name="turnspeed" type="number" min="0" max="1023" step="1" value="{{TURNSPEED}}" required>
        </div>
        <div>
          <label for="turn90">Kecepatan belok kanan manuver hitam pertama / 90&deg; (0&ndash;1023)</label>
          <input id="turn90" name="turn90" type="number" min="0" max="1023" step="1" value="{{TURN90}}" required>
        </div>
        <div>
          <label for="maju">Jarak maju semua hitam ke-1 (ms)</label>
          <input id="maju" name="maju" type="number" min="0" max="3000" step="10" value="{{MAJU}}" required>
        </div>
        <div>
          <label for="maju2">Jarak maju semua hitam ke-2 dan seterusnya (ms)</label>
          <input id="maju2" name="maju2" type="number" min="0" max="3000" step="10" value="{{MAJU2}}" required>
        </div>
        <div>
          <label for="mundur">Jarak mundur semua hitam ke-1 (ms)</label>
          <input id="mundur" name="mundur" type="number" min="0" max="3000" step="10" value="{{MUNDUR}}" required>
        </div>
        <div>
          <label for="mundur2">Jarak mundur semua hitam ke-2 dan seterusnya (ms)</label>
          <input id="mundur2" name="mundur2" type="number" min="0" max="3000" step="10" value="{{MUNDUR2}}" required>
        </div>
        <div>
          <label for="putarbalik">Lama putar balik semua hitam ke-1 (ms)</label>
          <input id="putarbalik" name="putarbalik" type="number" min="0" max="3000" step="10" value="{{PUTARBALIKMS}}" required>
        </div>
        <div>
          <label for="putarbalik2">Lama putar balik semua hitam ke-2 dan seterusnya (ms)</label>
          <input id="putarbalik2" name="putarbalik2" type="number" min="0" max="3000" step="10" value="{{PUTARBALIK2MS}}" required>
        </div>
        <div>
          <label for="belok90">Lama belok kanan manuver hitam pertama (ms; total &times;2)</label>
          <input id="belok90" name="belok90" type="number" min="0" max="3000" step="10" value="{{BELOK90MS}}" required>
        </div>
        <div>
          <label for="kp">Kp</label>
          <input id="kp" name="kp" type="number" min="0" max="2000" step="0.1" value="{{KP}}" required>
        </div>
        <div>
          <label for="ki">Ki</label>
          <input id="ki" name="ki" type="number" min="0" max="2000" step="0.01" value="{{KI}}" required>
        </div>
        <div>
          <label for="kd">Kd</label>
          <input id="kd" name="kd" type="number" min="0" max="2000" step="0.1" value="{{KD}}" required>
        </div>
      </div>

      <div class="section-title">Obstacle &amp; Wall Follower</div>
      <p class="section-sub">
        Parameter ini terpisah dari PID line follower dan dipakai untuk kedua
        sisi dinding. Ada 4 objek yang polanya bisa diatur: centang objek yang
        dianggap obstacle, biarkan kosong untuk objek yang diabaikan. Pola
        berulang setiap 4 objek. Obstacle yang ditangani bergantian mengikuti
        dinding kiri (belok kanan), lalu dinding kanan (belok kiri), dst.
        Nilai PID/jarak sama; arah koreksi dibalik otomatis.
        Gunakan <code>obstacleCooldownMs</code> kecil (0&ndash;300 ms) agar
        objek berikutnya tidak terlewat.
      </p>
      <input type="hidden" name="pola_present" value="1">
      <div class="checks">
        <label class="check"><input type="checkbox" name="obj1" value="1" {{OBJ1_CHECKED}}> Objek 1 = obstacle</label>
        <label class="check"><input type="checkbox" name="obj2" value="1" {{OBJ2_CHECKED}}> Objek 2 = obstacle</label>
        <label class="check"><input type="checkbox" name="obj3" value="1" {{OBJ3_CHECKED}}> Objek 3 = obstacle</label>
        <label class="check"><input type="checkbox" name="obj4" value="1" {{OBJ4_CHECKED}}> Objek 4 = obstacle</label>
      </div>
      <div class="grid">
        <div>
          <label for="obstaclecm">Jarak deteksi obstacle depan (cm)</label>
          <input id="obstaclecm" name="obstaclecm" type="number" min="2" max="200" step="1" value="{{OBSTACLECM}}" required>
        </div>
        <div>
          <label for="obstacleturnspeed">Kecepatan belok obstacle (0&ndash;1023)</label>
          <input id="obstacleturnspeed" name="obstacleturnspeed" type="number" min="0" max="1023" step="1" value="{{OBSTACLETURNSPEED}}" required>
        </div>
        <div>
          <label for="obstacleturnms">Lama belok obstacle kanan/kiri (ms)</label>
          <input id="obstacleturnms" name="obstacleturnms" type="number" min="0" max="3000" step="10" value="{{OBSTACLETURNMS}}" required>
        </div>
        <div>
          <label for="obstaclecooldown">Jeda deteksi obstacle berikutnya (ms)</label>
          <input id="obstaclecooldown" name="obstaclecooldown" type="number" min="0" max="5000" step="50" value="{{OBSTACLECOOLDOWN}}" required>
        </div>
        <div>
          <label for="wallbase">Kecepatan dasar wall follower (0&ndash;1023)</label>
          <input id="wallbase" name="wallbase" type="number" min="0" max="1023" step="1" value="{{WALLBASE}}" required>
        </div>
        <div>
          <label for="walltarget">Jarak target dinding kiri/kanan (cm)</label>
          <input id="walltarget" name="walltarget" type="number" min="2" max="200" step="1" value="{{WALLTARGET}}" required>
        </div>
        <div>
          <label for="wallmax">Jarak maksimum deteksi dinding (cm)</label>
          <input id="wallmax" name="wallmax" type="number" min="5" max="400" step="5" value="{{WALLMAX}}" required>
        </div>
        <div>
          <label for="kpwall">Kp wall follower</label>
          <input id="kpwall" name="kpwall" type="number" min="0" max="2000" step="0.1" value="{{KPWALL}}" required>
        </div>
        <div>
          <label for="kiwall">Ki wall follower</label>
          <input id="kiwall" name="kiwall" type="number" min="0" max="2000" step="0.01" value="{{KIWALL}}" required>
        </div>
        <div>
          <label for="kdwall">Kd wall follower</label>
          <input id="kdwall" name="kdwall" type="number" min="0" max="2000" step="0.1" value="{{KDWALL}}" required>
        </div>
      </div>
      <button type="submit">Update &amp; Simpan ke EEPROM</button>
    </form>
    <div class="hint">
      Aksi otomatis: S1&ndash;S3 hitam = lurus &middot;
      S2&ndash;S4 hitam = {{MODE_3KANAN}} &middot;
      semua hitam + ada objek di depan: manuver ke-1 = maju, mundur,
      putar balik, belok kanan; manuver ke-2 dan seterusnya = maju,
      mundur, putar balik saja (tanpa belok kanan). Durasi maju, mundur,
      dan putar balik diatur terpisah untuk ke-1 dan ke-2+.<br>
      Obstacle: sensor depan mendeteksi &rarr; berhenti &rarr; belok 90&deg;
      (parameter sendiri) &rarr; wall follower kiri/kanan (bergantian) &rarr;
      kembali ke line follower saat minimal 1 sensor garis mendeteksi hitam.<br>
      Pola objek: centang objek ke-1&ndash;4 yang dianggap obstacle; pola
      berulang setiap 4 objek. Objek yang tidak dicentang tetap line following
      dan tidak dihindari.<br>
      Tombol <strong>Test Wall Kiri/Kanan</strong> langsung mengaktifkan wall
      follower tanpa menunggu obstacle. Jika badge <strong>Gerak</strong>
      masih <strong>LINE</strong>, berarti robot belum masuk mode wall.
    </div>
    <div class="meta">
      <div>WiFi: <code>{{SSID}}</code> &middot; Buka <code>http://{{IP}}</code></div>
      <div>
        Aktif: speed <code>{{SPEED}}</code> &middot;
        max <code>{{MAXSPEED}}</code> &middot;
        turn <code>{{TURNSPEED}}</code> &middot;
        turn90 <code>{{TURN90}}</code> &middot;
        maju <code>{{MAJU}}</code> ms &middot;
        maju2 <code>{{MAJU2}}</code> ms &middot;
        mundur <code>{{MUNDUR}}</code> ms &middot;
        mundur2 <code>{{MUNDUR2}}</code> ms &middot;
        putar <code>{{PUTARBALIKMS}}</code> ms &middot;
        putar2 <code>{{PUTARBALIK2MS}}</code> ms &middot;
        belok90 <code>{{BELOK90MS}}</code> ms &middot;
        Kp <code>{{KP}}</code> &middot;
        Ki <code>{{KI}}</code> &middot;
        Kd <code>{{KD}}</code>
      </div>
      <div>
        obstacle <code>{{OBSTACLECM}}</code> cm &middot;
        belok obstacle <code>{{OBSTACLETURNMS}}</code> ms /
        <code>{{OBSTACLETURNSPEED}}</code> &middot;
        cooldown <code>{{OBSTACLECOOLDOWN}}</code> ms &middot;
        pola objek <code>{{POLA_LABEL}}</code> &middot;
        wall base <code>{{WALLBASE}}</code> &middot;
        target kiri/kanan <code>{{WALLTARGET}}</code> cm &middot;
        max <code>{{WALLMAX}}</code> cm &middot;
        wall Kp <code>{{KPWALL}}</code> &middot;
        Ki <code>{{KIWALL}}</code> &middot;
        Kd <code>{{KDWALL}}</code>
      </div>
    </div>
  </main>

  <script>
    function setModeUI(mode) {
      const debug = mode === 'debug';
      const badge = document.getElementById('modeBadge');
      badge.textContent = debug ? 'DEBUG' : 'NORMAL';
      badge.className = 'badge ' + (debug ? 'debug' : 'normal');
    }

    function setMoveUI(mode, robot, sisiDinding, wallLost, wallTurning) {
      const badge = document.getElementById('moveBadge');
      const hint = document.getElementById('modeHint');

      if (mode === 'debug') {
        badge.textContent = 'STOP';
        badge.className = 'badge move-stop';
        hint.textContent = 'Mode debug: motor berhenti, sensor tetap dibaca.';
        return;
      }

      if (robot === 'WALL') {
        const side = (sisiDinding || '').toUpperCase();
        if (wallLost) {
          badge.textContent = 'WALL ' + side + ' / CARI';
          badge.className = 'badge move-wall';
          hint.textContent = wallTurning
            ? 'Dinding ' + sisiDinding + ' hilang: robot berbelok ' +
              sisiDinding + ' mencari garis atau dinding berikutnya.'
            : 'Dinding ' + sisiDinding + ' hilang: robot berjalan lurus ' +
              'mencari garis atau dinding berikutnya.';
        } else {
          badge.textContent = 'WALL ' + side;
          badge.className = 'badge move-wall';
          hint.textContent = 'Wall follower aktif: mengikuti dinding ' +
            sisiDinding + '. Kembali ke line saat ada sensor garis hitam.';
        }
      } else if (robot === 'OBSTACLE') {
        badge.textContent = 'OBSTACLE';
        badge.className = 'badge move-obstacle';
        hint.textContent = 'Obstacle: robot sedang berbelok 90 derajat.';
      } else {
        badge.textContent = 'LINE';
        badge.className = 'badge move-line';
        hint.textContent = 'Line follower aktif: robot mengikuti garis.';
      }
    }

    async function refreshStatus() {
      try {
        const res = await fetch('/status', { cache: 'no-store' });
        if (!res.ok) throw new Error('HTTP ' + res.status);
        const data = await res.json();

        setModeUI(data.mode);
        setMoveUI(data.mode, data.robot, data.sisiDinding, data.wallLost, data.wallTurning);

        data.sensor.forEach(function (value, index) {
          const pill = document.getElementById('s' + index);
          pill.textContent = 'S' + (index + 1) + '=' + value;
          pill.classList.toggle('on', value === 1);
        });

        document.getElementById('liveInfo').textContent =
          'err ' + data.error + ' \u00b7 PWM L ' + data.pwmL + ' R ' + data.pwmR +
          ' \u00b7 all-black ' + data.allBlack + '/' + data.allBlackMax +
          ' \u00b7 3 kanan ' + (data.mode90
            ? '90\u00b0 ' + data.belokKanan + '/' + data.belokKananMax
            : 'PID') +
          ' \u00b7 objek ' + data.objekDeteksi + ' (pola ' + data.polaLabel +
          ', next ' + data.nextObjek + ')';

        const sisiInfo = data.robot === 'WALL'
          ? ' \u00b7 sisi ' + data.sisiDinding
          : '';
        document.getElementById('distanceInfo').textContent =
          'robot ' + data.robot + sisiInfo +
          ' \u00b7 depan ' + data.jarakDepan + ' cm' +
          ' \u00b7 kiri ' + data.jarakKiri + ' cm' +
          ' \u00b7 kanan ' + data.jarakKanan + ' cm' +
          ' \u00b7 wall err ' + data.wallError;
      } catch (err) {
        document.getElementById('liveInfo').textContent = 'Koneksi ke ESP32 terputus';
      }
    }

    refreshStatus();
    setInterval(refreshStatus, 500);
  </script>
</body>
</html>
)rawliteral";
