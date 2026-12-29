#pragma once
#include <Arduino.h>

const char WEB_UI_HTML[] PROGMEM = R"quadx_webui(
<!doctype html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<title>QuadX FC ESP32-S3 — Web Dashboard</title>
<style>
:root{color-scheme:light dark;--bg:#eef1f4;--pn:#fff;--ink:#1e2329;--mut:#626b75;--ln:#cfd6de;--ac:#ffbb00;--ac2:#d97706;--ok:#1a8f4c;--bad:#d93025;--in:#f8fafc;--hdr:#1f2328;--nav:#2b3036;--sky:#5aa7e8;--gnd:#a5774a;--note:#fff9e6}
@media(prefers-color-scheme:dark){:root{--bg:#111418;--pn:#1a1f25;--ink:#e6edf3;--mut:#8b949e;--ln:#30363d;--ac:#ffbb00;--ac2:#f59e0b;--ok:#3fb950;--bad:#f85149;--in:#13171c;--hdr:#161b22;--nav:#21262d;--sky:#2563a6;--gnd:#6b492c;--note:#262112}}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);font:13.5px/1.45 ui-sans-serif,system-ui,"Segoe UI",Roboto,sans-serif;padding-bottom:28px}
.mono,input[type=number],.t b{font-family:ui-monospace,Menlo,Consolas,monospace;font-variant-numeric:tabular-nums}
input,button,select{font:inherit;color:inherit}
input[type=number],select{background:var(--in);border:1px solid var(--ln);border-radius:4px;padding:4px 7px}
button{background:var(--in);border:1px solid var(--ln);border-radius:4px;padding:6px 12px;font-weight:600;cursor:pointer}
button:hover:not(:disabled){border-color:var(--ac)}
button:disabled{opacity:.45;cursor:not-allowed}
button.pri{background:var(--ac);border-color:var(--ac);color:#141414}
button.pri:hover:not(:disabled){background:#e6a800}
button.dan{border-color:var(--bad);color:var(--bad)}
button.danfill{background:var(--bad);border-color:var(--bad);color:#fff}
header{position:sticky;top:0;z-index:10;background:var(--hdr);color:#f0f6fc;border-bottom:2px solid var(--ac);padding:8px 14px;display:flex;flex-wrap:wrap;gap:8px;align-items:center}
header h1{margin:0;font-size:15px;font-weight:800;letter-spacing:.3px}
header h1 b{color:var(--ac)}
.dot{width:10px;height:10px;border-radius:50%;background:var(--bad);flex-shrink:0}.dot.on{background:var(--ok)}
.chips{display:flex;flex-wrap:wrap;gap:5px;margin-left:auto}
.chip{font-size:11.5px;padding:2px 9px;border-radius:999px;border:1px solid #484f58;background:#262c34;color:#c9d1d9;white-space:nowrap}
.chip.ok{color:#56d364;border-color:#2ea043}.chip.bad{color:#ff7b72;border-color:#da3633}.chip.warn{color:var(--ac);border-color:#d29922}
nav{display:flex;gap:2px;padding:0 14px;background:var(--nav);border-bottom:1px solid #1b1d20;overflow-x:auto}
nav button{border:0;border-bottom:3px solid transparent;border-radius:0;background:transparent;color:#c8cfd6;padding:9px 14px;white-space:nowrap}
nav button:hover{color:#fff;background:rgba(255,255,255,.06)}
nav button.on{color:var(--ac);background:rgba(255,187,0,.12);border-bottom-color:var(--ac)}
main{max-width:1280px;margin:auto;padding:12px}
.tab{display:none;gap:12px;grid-template-columns:repeat(auto-fit,minmax(330px,1fr))}
.tab.on{display:grid}
section{background:var(--pn);border:1px solid var(--ln);border-radius:6px;padding:10px 12px;min-width:0}
section.w{grid-column:1/-1}
h2{margin:-10px -12px 10px;padding:7px 12px;background:#2f353d;color:#fff;font-size:12.5px;font-weight:700;border-radius:5px 5px 0 0;display:flex;justify-content:space-between;align-items:center}
.banner{padding:9px 12px;border-radius:5px;text-align:center;font-weight:700;border:2px solid var(--ok);color:var(--ok);margin-bottom:8px}
.banner.warn{border-color:var(--ac2);color:var(--ac2)}.banner.bad{border-color:var(--bad);color:var(--bad)}
.tiles{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin:6px 0}
.t{border-left:3px solid var(--ac);padding-left:8px}.t b{display:block;font-size:18px;line-height:1.15}.t span{font-size:11.5px;color:var(--mut)}
.acts{display:flex;flex-wrap:wrap;gap:7px;align-items:center;margin:7px 0}
.hint{font-size:12px;color:var(--mut);margin:4px 0 0;line-height:1.45}
.bar{height:12px;border-radius:4px;background:var(--ln);overflow:hidden;margin:6px 0;position:relative}
.bar i{display:block;height:100%;width:0;background:var(--ac);transition:width .08s}
.rxbar{display:grid;grid-template-columns:92px 1fr 62px;gap:6px;align-items:center;margin:4px 0;font-size:12px}
.rxtrk{position:relative;height:16px;background:var(--in);border:1px solid var(--ln);border-radius:3px;overflow:hidden}
.rxfill{height:100%;width:0;background:var(--ac);transition:width .07s}
.rxfill.m{background:#2ea043}
.rxmid{position:absolute;left:50%;top:0;bottom:0;width:1px;background:var(--mut);opacity:.5}
.row{display:grid;grid-template-columns:138px 1fr 74px;gap:8px;align-items:center;margin:5px 0;font-size:12.5px}
.row input[type=range]{width:100%;accent-color:var(--ac)}
.row input[type=number]{width:100%;text-align:right}
.row.dirty input[type=number]{border-color:var(--ac2);background:rgba(245,158,11,.12)}
.grid2{display:grid;grid-template-columns:1fr 1fr;gap:10px;align-items:center}
.grid3{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:8px}
.grid3 label{display:flex;flex-direction:column;gap:3px;font-size:11.5px;color:var(--mut);font-weight:600}
svg{display:block;width:100%;max-width:210px;margin:auto}
.warnbox{border:1px solid var(--bad);background:rgba(217,48,37,.09);border-radius:5px;padding:8px 10px;font-size:12.5px;margin-bottom:8px}
.note{background:var(--note);border:1px solid var(--ln);border-left:4px solid var(--ac);border-radius:4px;padding:8px 10px;font-size:12px;margin:6px 0}
.calcard{border:1px solid var(--ln);border-radius:5px;padding:9px 10px;background:var(--in)}
.tbl{width:100%;border-collapse:collapse;font-size:12.5px;margin-top:6px}
.tbl th,.tbl td{border-bottom:1px solid var(--ln);padding:6px 8px;text-align:left}
.tbl th{color:var(--mut);font-weight:600}
canvas{width:100%;display:block;background:var(--in);border:1px solid var(--ln);border-radius:4px}
#toast{position:fixed;left:50%;bottom:18px;transform:translateX(-50%);background:#222;color:#fff;border-bottom:3px solid var(--ac);padding:8px 16px;border-radius:5px;opacity:0;pointer-events:none;transition:opacity .2s;z-index:20;max-width:92vw}
#toast.on{opacity:1}#toast.bad{background:var(--bad);border-bottom-color:#fff}
</style>
</head>
<body>
<header>
  <h1><b>QuadX</b> FC ESP32-S3</h1>
  <span class="dot" id="dot"></span>
  <span class="mono" id="cst" style="font-size:12px" data-i="st_conning">Đang kết nối...</span>
  <select id="lang" aria-label="Language" onchange="setLang(this.value)" style="background:#30363d;color:#f0f6fc;border-color:#484f58;font-size:11.5px;padding:3px 6px">
    <option value="vi">Tiếng Việt</option>
    <option value="en">English</option>
  </select>
  <div class="chips">
    <span class="chip" id="c_arm">DISARM</span>
    <span class="chip" id="c_mode">ANGLE</span>
    <span class="chip" id="c_rx">RX</span>
    <span class="chip" id="c_mpu">MPU</span>
    <span class="chip" id="c_mag">QMC</span>
    <span class="chip" id="c_bmp">BMP</span>
    <span class="chip" id="c_gps">GPS</span>
    <span class="chip" id="c_nvs">NVS: –</span>
    <span class="chip" id="c_bb">LOG: 0</span>
    <span class="chip" id="c_hz">– Hz</span>
  </div>
</header>

<nav id="nav">
  <button data-t="0" class="on" data-i="tab0">1. Tổng quan &amp; HUD</button>
  <button data-t="1" data-i="tab1">2. Hiệu chuẩn (NVS)</button>
  <button data-t="2" data-i="tab2">3. Tuning PID &amp; TPA</button>
  <button data-t="3" data-i="tab3">4. Motor &amp; Calib ESC</button>
  <button data-t="4" onclick="loadLogs(false)" data-i="tab4">5. Blackbox Log</button>
</nav>

<main>
  <!-- TAB 1: TONG QUAN -->
  <div class="tab on" id="t0">
    <section class="w">
      <div class="banner" id="banner" data-i="bn_init">Đang tải dữ liệu từ ESP32-S3...</div>
      <p class="hint" id="blk_hint" data-i="blk_hint">Điều kiện ARM: RX SBUS (GPIO17) OK · MPU6050 OK · Ga &le; 1050 µs · Nghiêng &lt; 25° · Không trong Calib · Gạt CH6 &gt; 1700 µs.</p>
    </section>

    <section>
      <h2 data-i="h_ahrs">Chân trời nhân tạo &amp; Góc bay</h2>
      <svg viewBox="-100 -100 200 200">
        <defs><clipPath id="cp"><circle r="90"/></clipPath></defs>
        <g clip-path="url(#cp)">
          <g id="hzg">
            <rect x="-260" y="-260" width="520" height="260" fill="var(--sky)"/>
            <rect x="-260" y="0" width="520" height="260" fill="var(--gnd)"/>
            <path d="M-260 0H260" stroke="#fff" stroke-width="2"/>
            <path d="M-24 -44H24M-14 -22H14M-14 22H14M-24 44H24" stroke="#fff" stroke-width="1.2"/>
          </g>
        </g>
        <circle r="90" fill="none" stroke="var(--ink)" stroke-width="3"/>
        <path d="M-38 0H-10L0 8L10 0H38" fill="none" stroke="#ffbb00" stroke-width="3"/>
      </svg>
      <div class="tiles">
        <div class="t"><b id="vr">–</b><span>Roll °</span></div>
        <div class="t"><b id="vp">–</b><span>Pitch °</span></div>
        <div class="t"><b id="vy">–</b><span>Yaw °</span></div>
      </div>
      <p class="hint">Mục tiêu R/P: <b class="mono" id="vtgt">– / –</b> ° · PID R/P/Y: <b class="mono" id="vpid">–</b></p>
    </section>

    <section>
      <h2 data-i="h_comp">La bàn QMC5883P (I2C0 0x2C)</h2>
      <svg viewBox="0 0 200 200">
        <circle cx="100" cy="100" r="88" fill="none" stroke="var(--ln)" stroke-width="2.5"/>
        <g id="rose">
          <g stroke="var(--mut)" stroke-width="2"><path d="M100 12v10M188 100h-10M100 188v-10M12 100h10"/></g>
          <g fill="var(--ink)" font-size="14" font-weight="700" text-anchor="middle">
            <text x="100" y="34">N</text><text x="168" y="105">E</text>
            <text x="100" y="176">S</text><text x="32" y="105">W</text>
          </g>
        </g>
        <path d="M100 32L90 104H110Z" fill="#d93025"/>
        <path d="M100 168L90 104H110Z" fill="#64748b"/>
        <circle cx="100" cy="104" r="5" fill="var(--pn)" stroke="var(--ink)" stroke-width="1.5"/>
      </svg>
      <div class="tiles">
        <div class="t"><b id="mhdg">–</b><span>Heading °</span></div>
        <div class="t"><b id="mdir">–</b><span>Hướng</span></div>
        <div class="t"><b id="mut">–</b><span>Từ trường µT</span></div>
      </div>
      <p class="hint">Xoay mũi sang <b>PHẢI (CW)</b>: cả <b>Yaw</b> và <b>Heading</b> cùng tăng (+) là đúng chiều.</p>
    </section>

    <section>
      <h2 data-i="h_mot4">4 Motor QuadX (PWM 400 Hz)</h2>
      <svg id="quadsvg" viewBox="0 0 220 220"></svg>
      <div id="escbars"></div>
      <p class="hint">FL: GPIO7 (CW) · FR: GPIO12 (CCW) · BL: GPIO6 (CCW) · BR: GPIO13 (CW)</p>
    </section>

    <section>
      <h2 data-i="h_sbus">Tay cầm SBUS (MC7RE V2 · GPIO17)</h2>
      <svg viewBox="0 0 250 130" style="max-width:320px">
        <g fill="none" stroke="var(--ln)"><rect x="5" y="8" width="100" height="100"/><rect x="145" y="8" width="100" height="100"/><path d="M55 8v100M5 58h100M195 8v100M145 58h100"/></g>
        <circle id="sL" cx="55" cy="108" r="6" fill="var(--ac)"/>
        <circle id="sR" cx="195" cy="58" r="6" fill="var(--ac2)"/>
        <g fill="var(--mut)" font-size="10" text-anchor="middle"><text x="55" y="123">Yaw ↔ / Ga ↕</text><text x="195" y="123">Roll ↔ / Pitch ↕</text></g>
      </svg>
      <div id="rcbars"></div>
      <div class="calcard" style="margin-top:8px">
        <div class="hint mono" id="rc_off">Lệch tâm 1500µs: R: – · P: – · Y: –</div>
        <div class="row"><label for="db_rp" data-i="lbl_dbrp">Deadband R/P (µs)</label><input type="range" id="db_rp_r" min="0" max="100" step="1" oninput="syncDb('rc_db',this.value)"><input type="number" id="db_rp" min="0" max="100" step="1" oninput="syncDb('rc_db',this.value)"></div>
        <div class="row"><label for="db_yaw" data-i="lbl_dby">Deadband Yaw (µs)</label><input type="range" id="db_yaw_r" min="0" max="100" step="1" oninput="syncDb('y_db',this.value)"><input type="number" id="db_yaw" min="0" max="100" step="1" oninput="syncDb('y_db',this.value)"></div>
        <div class="acts" style="margin-bottom:0">
          <button onclick="suggestDb()" data-i="btn_sug">Gợi ý theo cần nghỉ</button>
          <button onclick="applyDb(false)" data-i="btn_ram">Áp dụng RAM</button>
          <button class="pri" onclick="applyDb(true)" data-i="btn_nvs">Lưu NVS</button>
        </div>
      </div>
      <p class="hint">TPA hiện tại: <b class="mono" id="vtpa">1.00</b> · Vòng lặp: <b class="mono" id="vhz">–</b> Hz · Overrun: <b class="mono" id="vovr">0</b></p>
    </section>

    <section class="w">
      <h2 data-i="h_sens">Cảm biến MPU6050 · BMP280 · GPS NEO-6M</h2>
      <div class="tiles" style="grid-template-columns:repeat(auto-fit,minmax(145px,1fr))">
        <div class="t"><b id="gx">–</b><span>Gyro X °/s</span></div>
        <div class="t"><b id="gy">–</b><span>Gyro Y °/s</span></div>
        <div class="t"><b id="gz">–</b><span>Gyro Z °/s</span></div>
        <div class="t"><b id="balt">–</b><span>Độ cao Baro m</span></div>
        <div class="t"><b id="btmp">–</b><span>Áp suất / Nhiệt</span></div>
        <div class="t"><b id="gsat">–</b><span>GPS Sats / HDOP</span></div>
      </div>
      <p class="hint">Tọa độ GPS: <span class="mono" id="gpos">–</span> · Tốc độ: <span class="mono" id="gspd">–</span> km/h · PosHold Δ(N/E): <b class="mono" id="gerr">–</b> m</p>
    </section>
  </div>

  <!-- TAB 2: HIEU CHUAN NVS -->
  <div class="tab" id="t1">
    <section class="w">
      <h2>Trạng thái hiệu chuẩn đã lưu trong Flash NVS</h2>
      <div class="grid3">
        <div class="calcard">
          <div><b>1. Gyro (MPU6050)</b> · <span id="nv_gy" class="mono">–</span></div>
          <div class="hint mono" id="nv_gy_v">Bias: –</div>
        </div>
        <div class="calcard">
          <div><b>2. Mặt phẳng (Level)</b> · <span id="nv_lv" class="mono">–</span></div>
          <div class="hint mono" id="nv_lv_v">Trim: –</div>
        </div>
        <div class="calcard">
          <div><b>3. La bàn (QMC5883P)</b> · <span id="nv_mg" class="mono">–</span></div>
          <div class="hint mono" id="nv_mg_v">Offset: –</div>
        </div>
      </div>
      <div class="note">Mọi bước hiệu chỉnh thành công đều <b>tự động lưu vào Flash NVS</b> (bộ nhớ không mất khi rút pin) và đồng bộ trực tiếp với Menu trên màn hình OLED 0.96".</div>
    </section>

    <section class="w">
      <h2>Chuỗi hiệu chuẩn tổng hợp (Gyro → La bàn 30s → Mặt phẳng → NVS)</h2>
      <div class="banner" id="seq_banner">Sẵn sàng hiệu chuẩn</div>
      <div class="bar"><i id="seq_bar"></i></div>
      <div class="acts">
        <button class="pri" onclick="sendCmd('cal_combo')">Chạy chuỗi Combo (Gyro + La bàn + Mặt phẳng)</button>
        <button class="dan" onclick="sendCmd('cal_cancel')">Hủy hiệu chuẩn</button>
      </div>
    </section>

    <section>
      <h2>Cân Gyro &amp; Cân Mặt phẳng (Lưu NVS)</h2>
      <div class="bar"><i id="gylv_bar"></i></div>
      <div class="acts">
        <button class="pri" onclick="sendCmd('cal_gyro')">Cân Gyro (MPU6050)</button>
        <button class="pri" onclick="sendCmd('cal_level')">Cân Mặt phẳng (Level)</button>
        <button onclick="sendCmd('zero_baro')">Zero Baro (0 m)</button>
      </div>
      <p class="hint">Đặt drone đứng yên trên mặt phẳng nằm ngang trước khi cân Gyro / Mặt phẳng. Nếu rung lắc khi cân, firmware sẽ tự hủy và giữ lại giá trị cũ an toàn.</p>
    </section>

    <section>
      <h2>Cân La bàn QMC5883P 30s (3D Sphere/Ellipsoid → NVS)</h2>
      <div class="bar"><i id="mag_bar"></i></div>
      <p class="hint">Tiến độ: <b class="mono" id="mag_stat">Chờ lệnh</b> · Điểm 3D đã thu: <b class="mono" id="mag_pts">0</b></p>
      <div class="acts">
        <button class="pri" onclick="sendCmd('cal_mag')">Bắt đầu cân La bàn (30s)</button>
        <button onclick="sendCmd('zero_yaw')">Zero Yaw</button>
      </div>
      <div class="acts">
        <label for="m_ori"><b>Hướng lắp PCB:</b></label>
        <select id="m_ori">
          <option value="0">0: Chuẩn 0°</option><option value="1">1: CW 90°</option>
          <option value="2">2: CW 180°</option><option value="3">3: CW 270°</option>
          <option value="4">4: Lật úp 0°</option><option value="5">5: Lật úp CW 90°</option>
          <option value="6">6: Lật úp CW 180°</option><option value="7">7: Lật úp CW 270°</option>
          <option value="8">8: Đảo Y 0° (Mặc định)</option><option value="9">9: Đảo Y CW 90°</option>
          <option value="10">10: Đảo Y CW 180°</option><option value="11">11: Đảo Y CW 270°</option>
        </select>
        <button onclick="saveOrientNvs()">Lưu hướng vào NVS</button>
      </div>
      <p class="hint">Xoay đều drone 360° theo 3 trục (ngang 10s → chúc mũi 10s → lật nghiêng 10s) tránh xa sắt/nam châm.</p>
    </section>

    <section class="w">
      <h2>Chẩn đoán I2C0 / I2C1 &amp; Quản lý Flash NVS</h2>
      <div class="acts">
        <button onclick="scanI2c()">Quét Bus I2C0 &amp; I2C1</button>
        <button class="dan" onclick="if(confirm('Xóa toàn bộ hiệu chuẩn NVS và khôi phục PID mặc định?'))sendCmd('reset_nvs')">Xóa NVS &amp; Khôi phục mặc định</button>
      </div>
      <div id="i2cres" class="hint mono">Chưa quét bus I2C.</div>
    </section>
  </div>

  <!-- TAB 3: TUNING PID & TPA -->
  <div class="tab" id="t2">
    <section class="w">
      <div class="acts" style="justify-content:space-between">
        <div class="acts" style="margin:0">
          <button class="pri" onclick="applyCfg(false)" data-i="btn_ram">Áp dụng vào RAM</button>
          <label style="display:flex;align-items:center;gap:5px;font-size:12.5px"><input type="checkbox" id="live"> <span data-i="lbl_live">Áp dụng ngay khi kéo</span></label>
          <button class="pri" onclick="applyCfg(true)" data-i="btn_nvs">Lưu tất cả vào NVS</button>
          <button onclick="loadCfg(true)" data-i="btn_readfc">Đọc lại từ FC</button>
          <button class="dan" onclick="if(confirm(curLang==='en'?'Restore defaults & erase NVS?':'Khôi phục mặc định và xóa NVS?'))sendCmd('reset_nvs')" data-i="btn_def">Mặc định</button>
        </div>
        <span class="chip" id="c_dirty">Đã đồng bộ</span>
      </div>
    </section>

    <section>
      <h2>PID Vòng ngoài (Angle Loop) &amp; Giới hạn</h2>
      <div id="grp_ang"></div>
    </section>

    <section>
      <h2>PID Vòng trong (Rate Roll / Pitch)</h2>
      <div id="grp_rp"></div>
    </section>

    <section>
      <h2>PID Yaw &amp; Giữ hướng La bàn</h2>
      <div id="grp_yaw"></div>
    </section>

    <section>
      <h2>GPS Position Hold (CH5 &ge; 1300 µs)</h2>
      <div id="grp_pos"></div>
      <p class="hint">Yêu cầu: đã Calib La bàn + GPS Fix đủ vệ tinh &amp; HDOP đạt. Khi gạt cần R/P, TX lái trực tiếp; thả cần sẽ tự phanh &amp; neo vị trí mới.</p>
    </section>

    <section>
      <h2>TPA (Throttle PID Attenuation) &amp; Bộ lọc</h2>
      <div id="grp_tpa"></div>
      <p class="hint">Suy giảm P/D Roll &amp; Pitch: ở 1500µs còn <b class="mono" id="tpa_15">–</b> · ở 1800µs còn <b class="mono" id="tpa_18">–</b> · ở 2000µs còn <b class="mono" id="tpa_20">–</b></p>
    </section>

    <section class="w">
      <h2>Cấu hình Bộ thu SBUS &amp; Chiều trục IMU / RC</h2>
      <div class="grid3">
        <label>Thứ tự kênh RC (Map)<select id="rcMap"><option value="0">0: AETR (R/P/T/Y)</option><option value="1">1: TAER</option><option value="2">2: TEAR</option><option value="3">3: RETA</option></select></label>
        <label>SBUS Invert (UART2)<select id="sbInv"><option value="1">1: Đảo cực (MC7RE V2)</option><option value="0">0: Không đảo</option></select></label>
        <label>Giữ hướng Yaw (Heading Hold)<select id="yHold"><option value="1">1: Bật</option><option value="0">0: Tắt (chỉ Rate)</option></select></label>
        <label>IMU Roll Sign<select id="is0"><option value="1">+1</option><option value="-1">-1</option></select></label>
        <label>IMU Pitch Sign<select id="is1"><option value="1">+1</option><option value="-1">-1</option></select></label>
        <label>IMU Yaw Sign<select id="is2"><option value="1">+1</option><option value="-1">-1</option></select></label>
        <label>RC Roll Sign<select id="rs0"><option value="1">+1</option><option value="-1">-1</option></select></label>
        <label>RC Pitch Sign<select id="rs1"><option value="1">+1</option><option value="-1">-1</option></select></label>
        <label>RC Yaw Sign<select id="rs2"><option value="1">+1</option><option value="-1">-1</option></select></label>
        <label>Blackbox Sample Rate<select id="bbHz"><option value="10">10 Hz (Full bay dai)</option><option value="20">20 Hz (Full bay chuan)</option><option value="25">25 Hz (Can bang)</option><option value="50">50 Hz (Tieu chuan)</option><option value="100">100 Hz (Auto Full)</option><option value="200">200 Hz (Chi tiet)</option><option value="400">400 Hz (Toi da)</option></select></label>
      </div>
    </section>
  </div>

  <!-- TAB 4: KIEM TRA MOTOR & CALIB ESC -->
  <div class="tab" id="t3">
    <section class="w">
      <h2>Kiểm tra 4 Motor QuadX &amp; Hiệu chỉnh ESC (An toàn trên bàn)</h2>
      <div class="warnbox"><b>CẢNH BÁO AN TOÀN:</b> Bắt buộc <b>THÁO TOÀN BỘ 4 CÁNH QUẠT</b> trước khi thử motor hoặc hiệu chỉnh ESC! Chức năng chỉ chạy khi đang <b>DISARMED</b>.</div>
      <div class="acts">
        <label style="display:flex;align-items:center;gap:6px;font-weight:700"><input type="checkbox" id="m_safe" onchange="updMotorUi()"> Tôi xác nhận ĐÃ THÁO toàn bộ cánh quạt</label>
      </div>
      <div class="row">
        <label for="m_us">Mức ga test (µs)</label>
        <input type="range" id="m_us_r" min="1050" max="1550" step="10" value="1120" oninput="m_us.value=this.value">
        <input type="number" id="m_us" min="1050" max="1550" step="10" value="1120" oninput="m_us_r.value=this.value">
      </div>
      <div class="acts">
        <button id="mt1" disabled onclick="runMotor(1)">FL · GPIO7 (CW)</button>
        <button id="mt2" disabled onclick="runMotor(2)">FR · GPIO12 (CCW)</button>
        <button id="mt4" disabled onclick="runMotor(4)">BL · GPIO6 (CCW)</button>
        <button id="mt8" disabled onclick="runMotor(8)">BR · GPIO13 (CW)</button>
        <button id="mt15" class="pri" disabled onclick="runMotor(15)">Chạy cả 4 Motor</button>
        <button class="danfill" onclick="stopMotors()">DỪNG KHẨN CẤP (STOP)</button>
      </div>
      <p class="hint">Nếu motor quay ngược chiều ghi chú (FL/BR phải CW, FR/BL phải CCW), hãy đổi 2 trong 3 dây pha từ ESC sang motor.</p>
    </section>

    <section class="w">
      <h2>Hiệu chỉnh hành trình ga ESC (Throttle Range 1000 – 2000 µs)</h2>
      <div class="banner" id="ec_banner">ESC Calib đang tắt (4 ESC đang ở mức an toàn 1000 µs)</div>
      <div class="bar"><i id="ec_bar"></i></div>
      <div class="acts">
        <button id="ec_auto" class="pri" disabled onclick="sendCmd('esc_cal',{step:'3'})">Auto Calib ESC (8s MAX → 3.5s MIN)</button>
        <button id="ec_hi" disabled onclick="sendCmd('esc_cal',{step:'1'})">Thủ công B1: Phát MAX (2000 µs)</button>
        <button id="ec_lo" disabled onclick="sendCmd('esc_cal',{step:'2'})">Thủ công B2: Hạ MIN (1000 µs)</button>
        <button id="ec_off" onclick="sendCmd('esc_cal',{step:'0'})">Thoát về 1000 µs</button>
      </div>
      <div class="acts" style="margin-top:8px">
        <button id="ec_boot1" disabled onclick="sendCmd('esc_cal_boot',{en:'1'})">Hẹn Boot Calib ESC (1 lần khi cắm pin)</button>
        <button id="ec_boot0" onclick="sendCmd('esc_cal_boot',{en:'0'})">Hủy hẹn Boot Calib</button>
        <span class="chip" id="ec_boot_st">Boot Calib: Chưa hẹn</span>
      </div>
      <div class="note">
        <b>Hướng dẫn chuẩn (bắt buộc tháo hết cánh):</b><br>
        • <b>Cách 1 (Cấp nguồn ESP32 qua USB trước, cắm pin LiPo sau):</b> Rút pin LiPo → Bấm <b>Auto Calib ESC (8s MAX → 3.5s MIN)</b> → Cắm ngay pin LiPo vào drone trong 8s đầu khi ESC đang nhận 2000 µs (ESC kêu beep nhận MAX) → Đợi tự hạ về 1000 µs lưu điểm MIN (kêu beep xác nhận xong). Hoặc dùng <b>Thủ công B1 → B2</b>.<br>
        • <b>Cách 2 (ESP32 dùng chung nguồn từ BEC/pin LiPo):</b> Bấm <b>Hẹn Boot Calib ESC</b> → Rút USB/pin → Cắm pin LiPo (ESP32 phát ngay 2000 µs trong 3.5s rồi tự hạ 1000 µs 3s, tự xóa cờ sau 1 lần).
      </div>
    </section>
  </div>

  <!-- TAB 5: BLACKBOX LOGS -->
  <div class="tab" id="t4">
    <section class="w">
      <h2>Blackbox Flight Logger (Tự lưu toàn bộ cảm biến &amp; chuyển động khi DISARM)</h2>
      <div class="tiles">
        <div class="t"><b id="bb_st">Chờ ARM</b><span>Trạng thái ghi</span></div>
        <div class="t"><b id="bb_ram">0 / 0</b><span>Bộ đệm PSRAM/RAM</span></div>
        <div class="t"><b id="bb_fs">0 / 0 KB</b><span>Bộ nhớ Flash LittleFS</span></div>
      </div>
      <div class="acts">
        <button class="pri" onclick="loadLogs(true)">Làm mới danh sách</button>
        <a id="bb_ram_dl" href="/api/log.csv?id=ram" style="text-decoration:none"><button type="button">Tải log RAM gần nhất (.csv)</button></a>
        <button class="dan" onclick="if(confirm('Xóa toàn bộ file Blackbox trong Flash?'))sendCmd('log_clear').then(()=>loadLogs(false))">Xóa tất cả file</button>
      </div>
      <p class="hint">Khi <b>ARM</b>, FC ghi Roll/Pitch/Yaw, Gyro/Accel 6 trục, PID, TPA, La bàn QMC5883P, BMP280, GPS NEO-6M, SBUS RC và 4 ESC vào RAM/PSRAM. Khi <b>DISARM</b>, file tự lưu vào Flash LittleFS (cắm USB UART dùng <span class="mono">web_monitor</span> / <span class="mono">get_log_usb.py</span> hoặc tải trực tiếp bên dưới).</p>
      <div style="overflow-x:auto">
        <table class="tbl">
          <thead><tr><th>Chuyến</th><th>Tần số</th><th>Số mẫu</th><th>Thời lượng</th><th>Dung lượng</th><th>PID (Ang / P-I-D)</th><th>Thao tác</th></tr></thead>
          <tbody id="bb_tb"><tr><td colspan="7" class="hint">Bấm "Làm mới danh sách" để tải danh sách chuyến bay.</td></tr></tbody>
        </table>
      </div>
    </section>

    <section class="w">
      <h2>Xem đồ thị chuyến bay trực tiếp</h2>
      <div class="acts">
        <label>Nhóm tín hiệu:
          <select id="bb_grp" onchange="drawBbChart()">
            <option value="att">Góc bay (Roll / Pitch / Target °)</option>
            <option value="gyro">Gyro (°/s: X / Y / Z)</option>
            <option value="acc">Accel (g: X / Y / Z)</option>
            <option value="pid">Đầu ra PID (R / P / Y)</option>
            <option value="esc">Xung 4 ESC (µs: FL/FR/BL/BR)</option>
            <option value="alt">Độ cao Baro (m) &amp; Vận tốc đứng (m/s)</option>
          </select>
        </label>
        <span class="hint mono" id="bb_info">Chưa chọn chuyến bay để xem.</span>
      </div>
      <canvas id="bb_cv" width="960" height="280" style="height:280px"></canvas>
    </section>
  </div>
</main>
<div id="toast"></div>

<script>
const $=id=>document.getElementById(id);
const DIRS=['Bắc (N)','Đông Bắc (NE)','Đông (E)','Đông Nam (SE)','Nam (S)','Tây Nam (SW)','Tây (W)','Tây Bắc (NW)'];
const FIELDS={
  ang:[
    ['ar_p','Angle Roll P',0,15,0.05],
    ['ap_p','Angle Pitch P',0,15,0.05],
    ['m_ang','Góc nghiêng Max °',5,55,1],
    ['m_rt','Max Rate R/P °/s',40,500,5]
  ],
  rp:[
    ['rp_p','Rate R/P P',0,8,0.02],
    ['rp_i','Rate R/P I',0,5,0.01],
    ['rp_d','Rate R/P D',0,0.2,0.001],
    ['rp_im','Rate Imax',0,150,1]
  ],
  yaw:[
    ['ya_p','Yaw Angle P',0,12,0.05],
    ['yr_p','Yaw Rate P',0,10,0.02],
    ['yr_i','Yaw Rate I',0,4,0.01],
    ['yr_d','Yaw Rate D',0,0.2,0.001],
    ['m_yrt','Max Yaw Rate °/s',30,360,5],
    ['m_bld','Trộn La bàn 1/s',0,2,0.05],
    ['m_dec','Độ lệch từ °',-180,180,0.5]
  ],
  pos:[
    ['pos_p','Pos P (m/s / m)',0.1,3.0,0.05],
    ['pv_p','Vel P (° / m/s)',0.5,8.0,0.1],
    ['pv_i','Vel I (bù gió)',0,3.0,0.05],
    ['pv_d','Vel D (giảm chấn)',0,2.0,0.05],
    ['pm_t','Góc GPS Max °',4,22,0.5],
    ['gp_s','Vệ tinh Min',4,12,1],
    ['gp_h','HDOP Max',1.0,6.0,0.1]
  ],
  tpa:[
    ['tpa_b','TPA Breakpoint µs',1050,1950,10],
    ['tpa_r','TPA Rate (0..0.85)',0,0.85,0.02],
    ['g_lpf','Gyro LPF (Hz)',20,180,2],
    ['d_lpf','D-Term LPF (Hz)',10,120,2],
    ['c_tau','Comp Tau (s)',0.1,5,0.05],
    ['rc_db','Deadband R/P µs',0,100,1],
    ['y_db','Deadband Yaw µs',0,100,1],
    ['rc_ex','RC Expo',0,0.8,0.02]
  ]
};
let dirty=false,lastSeq=0,lastEvId=0,motorPing=null,liveTimer=null,lastRc=[1500,1500,1000,1500,1000,1000],curLang='vi',lastTel=null;
const W_I18N={
  vi:{st_conning:'Đang kết nối...',st_conn:'Đã kết nối',st_lost:'Mất kết nối Wi-Fi',tab0:'1. Tổng quan & HUD',tab1:'2. Hiệu chuẩn (NVS)',tab2:'3. Tuning PID & TPA',tab3:'4. Motor & Calib ESC',tab4:'5. Blackbox Log',bn_init:'Đang tải dữ liệu từ ESP32-S3...',blk_hint:'Điều kiện ARM: RX SBUS (GPIO17) OK · MPU6050 OK · Ga ≤ 1050 µs · Nghiêng < 25° · Không trong Calib · Gạt CH6 > 1700 µs.',h_ahrs:'Chân trời nhân tạo & Góc bay',h_comp:'La bàn QMC5883P (I2C0 0x2C)',h_mot4:'4 Motor QuadX (PWM 400 Hz)',h_sbus:'Tay cầm SBUS (MC7RE V2 · GPIO17)',lbl_dbrp:'Deadband R/P (µs)',lbl_dby:'Deadband Yaw (µs)',btn_sug:'Gợi ý theo cần nghỉ',btn_ram:'Áp dụng RAM',btn_nvs:'Lưu NVS',h_sens:'Cảm biến MPU6050 · BMP280 · GPS NEO-6M',lbl_live:'Áp dụng ngay khi kéo',btn_readfc:'Đọc lại từ FC',btn_def:'Mặc định',synced:'Đã đồng bộ',unsynced:'Chưa lưu FC/NVS'},
  en:{st_conning:'Connecting...',st_conn:'Connected',st_lost:'Wi-Fi Disconnected',tab0:'1. Overview & HUD',tab1:'2. Calibration (NVS)',tab2:'3. PID & TPA Tuning',tab3:'4. Motor & ESC Calib',tab4:'5. Blackbox Log',bn_init:'Loading data from ESP32-S3...',blk_hint:'ARM check: SBUS RX (GPIO17) OK · MPU6050 OK · Thr ≤ 1050 µs · Tilt < 25° · Not Calibrating · CH6 > 1700 µs.',h_ahrs:'Artificial Horizon & Attitude',h_comp:'Compass QMC5883P (I2C0 0x2C)',h_mot4:'4 Motors QuadX (PWM 400 Hz)',h_sbus:'SBUS Radio (MC7RE V2 · GPIO17)',lbl_dbrp:'Deadband R/P (µs)',lbl_dby:'Deadband Yaw (µs)',btn_sug:'Suggest Idle DB',btn_ram:'Apply RAM',btn_nvs:'Save NVS',h_sens:'Sensors MPU6050 · BMP280 · GPS NEO-6M',lbl_live:'Apply live while dragging',btn_readfc:'Read from FC',btn_def:'Defaults',synced:'Synced',unsynced:'Unsaved'}
};
function wtr(k){return (W_I18N[curLang]&&W_I18N[curLang][k])||W_I18N.vi[k]||k;}
function setLang(l){
  curLang=(l==='en')?'en':'vi';document.documentElement.lang=curLang;
  if($('lang'))$('lang').value=curLang;
  try{localStorage.setItem('quadx_lang',curLang);}catch(e){}
  document.querySelectorAll('[data-i]').forEach(el=>{el.textContent=wtr(el.dataset.i);});
  setDirty(dirty);if(lastTel)updTelem(lastTel);
}

function toast(msg,bad){
  const t=$('toast');t.textContent=msg;t.className='on'+(bad?' bad':'');
  clearTimeout(t._tm);t._tm=setTimeout(()=>t.className='',2600);
}
function setDirty(v){
  dirty=v;const c=$('c_dirty');
  c.textContent=v?wtr('unsynced'):wtr('synced');
  c.className='chip '+(v?'warn':'ok');
}
function buildControls(){
  for(const [grp,list] of Object.entries(FIELDS)){
    const el=$('grp_'+grp);el.innerHTML='';
    for(const [k,lbl,mn,mx,st] of list){
      const row=document.createElement('div');row.className='row';row.id='row_'+k;
      row.innerHTML=`<label for="${k}">${lbl}</label><input type="range" id="${k}_r" min="${mn}" max="${mx}" step="${st}"><input type="number" id="${k}" min="${mn}" max="${mx}" step="${st}">`;
      el.appendChild(row);
      const rg=$(k+'_r'),nb=$(k);
      const onCh=(val)=>{
        rg.value=val;nb.value=val;row.classList.add('dirty');setDirty(true);updTpaPreview();
        if(k==='rc_db'){if($('db_rp')){$('db_rp').value=val;$('db_rp_r').value=val;}}
        if(k==='y_db'){if($('db_yaw')){$('db_yaw').value=val;$('db_yaw_r').value=val;}}
        if($('live').checked){clearTimeout(liveTimer);liveTimer=setTimeout(()=>applyCfg(false),120);}
      };
      rg.oninput=()=>onCh(rg.value);
      nb.oninput=()=>onCh(nb.value);
    }
  }
  ['rcMap','sbInv','yHold','is0','is1','is2','rs0','rs1','rs2','bbHz'].forEach(id=>{
    $(id).onchange=()=>{setDirty(true);if($('live').checked)applyCfg(false);};
  });
}
function setFieldVal(k,v){
  const el=$(k),rg=$(k+'_r');
  if(!el||!rg)return;
  el.value=v;rg.value=v;
  if(k==='rc_db'&&$('db_rp')){$('db_rp').value=v;$('db_rp_r').value=v;}
  if(k==='y_db'&&$('db_yaw')){$('db_yaw').value=v;$('db_yaw_r').value=v;}
  const row=$('row_'+k);if(row)row.classList.remove('dirty');
}
function syncDb(k,v){
  setFieldVal(k,v);
  const row=$('row_'+k);if(row)row.classList.add('dirty');
  setDirty(true);
}
function suggestDb(){
  const dR=Math.abs(lastRc[0]-1500),dP=Math.abs(lastRc[1]-1500),dY=Math.abs(lastRc[3]-1500);
  const sRp=Math.min(100,Math.max(8,Math.max(dR,dP)+6)),sY=Math.min(100,Math.max(10,dY+6));
  syncDb('rc_db',sRp);syncDb('y_db',sY);
  toast(`Gợi ý theo cần nghỉ: R/P=${sRp}µs, Yaw=${sY}µs`);
}
async function applyDb(saveNvs){
  const p=new URLSearchParams({rc_db:$('db_rp').value,y_db:$('db_yaw').value});
  if(saveNvs)p.set('save','1');
  try{
    const r=await fetch('/api/cfg',{method:'POST',body:p});const j=await r.json();
    toast(j.ok?(saveNvs?'Đã lưu Deadband vào Flash NVS!':'Đã áp dụng Deadband vào RAM'):(j.msg||'Lỗi'),!j.ok);
    if(j.ok&&saveNvs)loadCfg(false);
  }catch(e){toast('Mất kết nối tới FC',true);}
}
function updTpaPreview(){
  const b=parseFloat($('tpa_b').value)||1350,r=parseFloat($('tpa_r').value)||0;
  const calc=th=>(th<=b||2000<=b)?100:Math.max(15,(1-r*Math.min(1,(th-b)/(2000-b)))*100);
  $('tpa_15').textContent=calc(1500).toFixed(0)+'%';
  $('tpa_18').textContent=calc(1800).toFixed(0)+'%';
  $('tpa_20').textContent=calc(2000).toFixed(0)+'%';
}
function buildBars(){
  const rcNames=['Roll (CH1)','Pitch (CH2)','Ga (CH3)','Yaw (CH4)','CH5 Mode','CH6 ARM'];
  $('rcbars').innerHTML=rcNames.map((n,i)=>`<div class="rxbar"><span>${n}</span><div class="rxtrk"><div class="rxmid"></div><div class="rxfill" id="rcf${i}"></div></div><span class="mono" id="rcv${i}">1500</span></div>`).join('');
  const escNames=['FL (CW)','FR (CCW)','BL (CCW)','BR (CW)'];
  $('escbars').innerHTML=escNames.map((n,i)=>`<div class="rxbar"><span>${n}</span><div class="rxtrk"><div class="rxfill m" id="escf${i}"></div></div><span class="mono" id="escv${i}">1000</span></div>`).join('');
  $('quadsvg').innerHTML=`<g stroke="var(--ln)" stroke-width="5" stroke-linecap="round"><line x1="110" y1="110" x2="48" y2="48"/><line x1="110" y1="110" x2="172" y2="48"/><line x1="110" y1="110" x2="48" y2="172"/><line x1="110" y1="110" x2="172" y2="172"/></g>
    <polygon points="110,16 102,32 118,32" fill="var(--ac)"/>
    <circle cx="48" cy="48" r="24" fill="var(--in)" stroke="var(--ok)" stroke-width="3"/><text x="48" y="45" text-anchor="middle" font-size="11" font-weight="700" fill="var(--ink)">FL CW</text><text id="q0" x="48" y="59" text-anchor="middle" font-size="11" class="mono" fill="var(--ink)">1000</text>
    <circle cx="172" cy="48" r="24" fill="var(--in)" stroke="var(--sky)" stroke-width="3"/><text x="172" y="45" text-anchor="middle" font-size="11" font-weight="700" fill="var(--ink)">FR CCW</text><text id="q1" x="172" y="59" text-anchor="middle" font-size="11" class="mono" fill="var(--ink)">1000</text>
    <circle cx="48" cy="172" r="24" fill="var(--in)" stroke="var(--sky)" stroke-width="3"/><text x="48" y="169" text-anchor="middle" font-size="11" font-weight="700" fill="var(--ink)">BL CCW</text><text id="q2" x="48" y="183" text-anchor="middle" font-size="11" class="mono" fill="var(--ink)">1000</text>
    <circle cx="172" cy="172" r="24" fill="var(--in)" stroke="var(--ok)" stroke-width="3"/><text x="172" y="169" text-anchor="middle" font-size="11" font-weight="700" fill="var(--ink)">BR CW</text><text id="q3" x="172" y="183" text-anchor="middle" font-size="11" class="mono" fill="var(--ink)">1000</text>`;
}
async function loadCfg(notify){
  try{
    const r=await fetch('/api/cfg',{cache:'no-store'});
    if(!r.ok)return;
    const c=await r.json();
    setFieldVal('ar_p',c.ang[0]);setFieldVal('ap_p',c.ang[1]);setFieldVal('m_ang',c.ang[2]);setFieldVal('m_rt',c.ang[3]);
    setFieldVal('rp_p',c.rp[0]);setFieldVal('rp_i',c.rp[1]);setFieldVal('rp_d',c.rp[2]);setFieldVal('rp_im',c.rp[3]);
    setFieldVal('ya_p',c.yaw[0]);setFieldVal('yr_p',c.yaw[1]);setFieldVal('yr_i',c.yaw[2]);setFieldVal('yr_d',c.yaw[3]);
    setFieldVal('m_yrt',c.yaw[4]);$('yHold').value=String(Math.round(c.yaw[5]));
    setFieldVal('g_lpf',c.flt[0]);setFieldVal('d_lpf',c.flt[1]);setFieldVal('c_tau',c.flt[2]);
    setFieldVal('rc_db',c.flt[3]);setFieldVal('y_db',c.flt[4]);setFieldVal('rc_ex',c.flt[5]);
    setFieldVal('tpa_b',c.tpa[0]);setFieldVal('tpa_r',c.tpa[1]);
    setFieldVal('m_dec',c.cal[14]);setFieldVal('m_bld',c.cal[15]);$('m_ori').value=String(c.cal[16]);
    if(c.pos){
      setFieldVal('pos_p',c.pos[0]);setFieldVal('pv_p',c.pos[1]);setFieldVal('pv_i',c.pos[2]);
      setFieldVal('pv_d',c.pos[3]);setFieldVal('pm_t',c.pos[4]);setFieldVal('gp_s',c.pos[5]);setFieldVal('gp_h',c.pos[6]);
    }
    $('rcMap').value=String(c.rx[0]);$('sbInv').value=String(c.rx[1]);
    $('is0').value=String(c.rx[2]);$('is1').value=String(c.rx[3]);$('is2').value=String(c.rx[4]);
    $('rs0').value=String(c.rx[5]);$('rs1').value=String(c.rx[6]);$('rs2').value=String(c.rx[7]);
    if(c.bbHz)$('bbHz').value=String(c.bbHz);

    $('nv_gy').textContent=c.cal[0]?'ĐÃ LƯU NVS':'CHƯA CALIB';
    $('nv_gy').style.color=c.cal[0]?'var(--ok)':'var(--ac2)';
    $('nv_gy_v').textContent=`Bias: ${c.cal[1].toFixed(2)}, ${c.cal[2].toFixed(2)}, ${c.cal[3].toFixed(2)} °/s`;

    $('nv_lv').textContent=c.cal[4]?'ĐÃ LƯU NVS':'CHƯA CALIB';
    $('nv_lv').style.color=c.cal[4]?'var(--ok)':'var(--ac2)';
    $('nv_lv_v').textContent=`Trim R: ${c.cal[5].toFixed(2)}° | P: ${c.cal[6].toFixed(2)}°`;

    $('nv_mg').textContent=c.cal[7]?'ĐÃ LƯU NVS':'CHƯA CALIB';
    $('nv_mg').style.color=c.cal[7]?'var(--ok)':'var(--ac2)';
    $('nv_mg_v').textContent=`Off: ${c.cal[8].toFixed(0)}, ${c.cal[9].toFixed(0)}, ${c.cal[10].toFixed(0)} | Sc: ${c.cal[11].toFixed(2)}, ${c.cal[12].toFixed(2)}, ${c.cal[13].toFixed(2)}`;

    setDirty(false);updTpaPreview();
    if(notify)toast('Đã đọc cấu hình từ FC');
  }catch(e){if(notify)toast('Lỗi đọc cấu hình',true);}
}
async function applyCfg(saveNvs){
  const p=new URLSearchParams();
  for(const grp of Object.values(FIELDS))for(const [k] of grp)p.set(k,$(k).value);
  p.set('y_hh',$('yHold').value);p.set('m_ori',$('m_ori').value);
  p.set('rcMap',$('rcMap').value);p.set('sbInv',$('sbInv').value);
  p.set('is0',$('is0').value);p.set('is1',$('is1').value);p.set('is2',$('is2').value);
  p.set('rs0',$('rs0').value);p.set('rs1',$('rs1').value);p.set('rs2',$('rs2').value);
  p.set('bb_hz',$('bbHz').value);
  if(saveNvs)p.set('save','1');
  try{
    const r=await fetch('/api/cfg',{method:'POST',body:p});
    const j=await r.json();
    if(j.ok){setDirty(false);toast(saveNvs?'Đã lưu tất cả vào Flash NVS!':'Đã áp dụng vào RAM');if(saveNvs)loadCfg(false);}
    else toast(j.msg||'Lỗi áp dụng',true);
  }catch(e){toast('Mất kết nối tới FC',true);}
}
async function saveOrientNvs(){
  const p=new URLSearchParams();
  p.set('m_ori',$('m_ori').value);p.set('save','1');
  try{
    const r=await fetch('/api/cfg',{method:'POST',body:p});
    const j=await r.json();
    toast(j.ok?'Đã lưu hướng La bàn vào NVS!':'Lỗi lưu hướng',!j.ok);
    loadCfg(false);
  }catch(e){toast('Mất kết nối tới FC',true);}
}
async function sendCmd(cmd,extra){
  const p=new URLSearchParams();p.set('cmd',cmd);
  if(extra)for(const [k,v] of Object.entries(extra))p.set(k,v);
  try{
    const r=await fetch('/api/cmd',{method:'POST',body:p});
    const j=await r.json();
    toast(j.msg||cmd,!j.ok);
    if(cmd==='reset_nvs'||cmd==='save_nvs')loadCfg(false);
  }catch(e){toast('Lỗi gửi lệnh tới FC',true);}
}
function updMotorUi(){
  const ok=$('m_safe').checked;
  [1,2,4,8,15].forEach(m=>$('mt'+m).disabled=!ok);
  ['ec_auto','ec_hi','ec_lo','ec_boot1'].forEach(id=>$(id).disabled=!ok);
  if(!ok)stopMotors();
}
function runMotor(mask){
  if(!$('m_safe').checked)return;
  const us=$('m_us').value;
  clearInterval(motorPing);
  sendCmd('motor_test',{mask:String(mask),us:String(us)});
  motorPing=setInterval(()=>fetch('/api/cmd',{method:'POST',body:new URLSearchParams({cmd:'motor_test',mask:String(mask),us:String(us)})}),1200);
}
function stopMotors(){
  clearInterval(motorPing);motorPing=null;
  fetch('/api/cmd',{method:'POST',body:new URLSearchParams({cmd:'stop_motors'})}).then(()=>toast('Đã dừng toàn bộ motor')).catch(()=>{});
}
async function scanI2c(){
  try{
    const r=await fetch('/api/i2c',{cache:'no-store'});
    const j=await r.json();
    $('i2cres').textContent=`I2C0 (GPIO1/2): [${j.i2c0.join(', ')||'Trống'}]  |  I2C1 OLED (GPIO9/8): [${j.i2c1.join(', ')||'Trống'}]`;
  }catch(e){toast('Lỗi quét I2C',true);}
}
function blkStr(m){
  if(!m)return '';
  const a=[];
  if(m&1)a.push('Mất RX');if(m&2)a.push('Lỗi IMU');if(m&4)a.push('Ga cao');
  if(m&8)a.push('Nghiêng >25°');if(m&16)a.push('Đang Calib/Test');if(m&32)a.push('Tắt CH6 trước');
  return a.join(' · ');
}
function chip(id,txt,cls){const e=$(id);e.textContent=txt;e.className='chip '+cls;}
function updTelem(d){
  lastTel=d;
  $('dot').className='dot on';$('cst').textContent=wtr('st_conn');
  chip('c_arm',d.arm?'ARMED':'DISARM',d.arm?'bad':'ok');
  if(d.mode){
    const mReq=d.mode[0],mAct=d.mode[1];
    chip('c_mode',mAct===1?'GPS HOLD':(mReq===1?'CHỜ GPS/MAG':'ANGLE'),mAct===1?'ok':(mReq===1?'warn':''));
  }
  chip('c_rx',d.ok[0]?'RX OK':'RX NO',d.ok[0]?'ok':'bad');
  chip('c_mpu',d.ok[1]?'MPU OK':'MPU ERR',d.ok[1]?'ok':'bad');
  chip('c_mag',d.ok[2]?'QMC OK':'QMC ERR',d.ok[2]?'ok':'bad');
  chip('c_bmp',d.ok[3]?'BMP OK':'BMP NO',d.ok[3]?'ok':'warn');
  chip('c_gps',d.ok[5]?`GPS ${d.gps[0]}`:(d.ok[4]?'GPS WAIT':'GPS NO'),d.ok[5]?'ok':(d.ok[4]?'warn':'bad'));
  const nvCnt=d.nv[0]+d.nv[1]+d.nv[2];
  chip('c_nvs',`NVS ${nvCnt}/3`,nvCnt===3?'ok':'warn');
  if(d.bb){
    chip('c_bb',d.bb[0]?`REC ${d.bb[1]}`:(d.bb[3]?'SAVING...':`LOG ${d.bb[2]}`),d.bb[0]?'bad':(d.bb[3]?'warn':'ok'));
  }
  chip('c_hz',`${d.hz.toFixed(0)} Hz`,d.hz>=350?'ok':'warn');

  const bn=$('banner');
  if(d.fs===1){bn.textContent='FAILSAFE: Mất tín hiệu RX — Đang hạ ga khẩn cấp!';bn.className='banner bad';}
  else if(d.arm){bn.textContent='ĐANG ARMED — CẨN THẬN MOTOR ĐANG HOẠT ĐỘNG';bn.className='banner bad';}
  else if(d.ec&&d.ec[0]){bn.textContent='ĐANG CALIB ESC ('+(d.ec[0]===1||d.ec[0]===3?'2000 µs MAX':'1000 µs MIN')+')';bn.className='banner bad';}
  else if(d.mt){bn.textContent='ĐANG TEST MOTOR TRÊN BÀN (Tự tắt sau 3s)';bn.className='banner warn';}
  else if(d.blk){bn.textContent='ĐANG KHÓA ARM: '+blkStr(d.blk);bn.className='banner warn';}
  else{bn.textContent='DISARMED · SẴN SÀNG ARM (Gạt CH6 > 1700 µs)';bn.className='banner';}

  $('hzg').setAttribute('transform',`rotate(${(-d.att[0]).toFixed(1)}) translate(0,${(d.att[1]*2.2).toFixed(1)})`);
  $('vr').textContent=d.att[0].toFixed(1);$('vp').textContent=d.att[1].toFixed(1);$('vy').textContent=d.att[2].toFixed(1);
  $('vtgt').textContent=`${d.tgt[0].toFixed(1)} / ${d.tgt[1].toFixed(1)}`;
  $('vpid').textContent=`${d.pid[0].toFixed(0)} / ${d.pid[1].toFixed(0)} / ${d.pid[2].toFixed(0)}`;

  const hdg=((d.mag[0]%360)+360)%360;
  $('rose').setAttribute('transform',`rotate(${(-hdg).toFixed(1)},100,100)`);
  $('mhdg').textContent=hdg.toFixed(0)+'°';
  $('mdir').textContent=DIRS[Math.round(hdg/45)&7];
  const mnorm=Math.hypot(d.mag[1],d.mag[2],d.mag[3]);
  $('mut').textContent=mnorm.toFixed(1);

  lastRc=d.rc.slice();
  for(let i=0;i<6;++i){
    const v=d.rc[i];
    $('rcv'+i).textContent=v;
    $('rcf'+i).style.width=Math.max(0,Math.min(100,(v-1000)/10)).toFixed(1)+'%';
  }
  const dR=d.rc[0]-1500,dP=d.rc[1]-1500,dY=d.rc[3]-1500;
  const sg=v=>(v>=0?'+':'')+v;
  const sugRp=Math.min(100,Math.max(8,Math.max(Math.abs(dR),Math.abs(dP))+6));
  const sugY=Math.min(100,Math.max(10,Math.abs(dY)+6));
  if($('rc_off'))$('rc_off').textContent=`Lệch 1500µs: R:${sg(dR)} · P:${sg(dP)} · Y:${sg(dY)} (Gợi ý DB: R/P≥${sugRp}, Y≥${sugY})`;
  const norm=(v)=>Math.max(-1,Math.min(1,(v-1500)/500));
  $('sL').setAttribute('cx',(55+norm(d.rc[3])*44).toFixed(1));
  $('sL').setAttribute('cy',(108-Math.max(0,Math.min(1,(d.rc[2]-1000)/1000))*96).toFixed(1));
  $('sR').setAttribute('cx',(195+norm(d.rc[0])*44).toFixed(1));
  $('sR').setAttribute('cy',(58-norm(d.rc[1])*44).toFixed(1));

  for(let i=0;i<4;++i){
    const v=d.esc[i];
    $('escv'+i).textContent=v;$('q'+i).textContent=v;
    $('escf'+i).style.width=Math.max(0,Math.min(100,(v-1000)/10)).toFixed(1)+'%';
  }
  $('vtpa').textContent=d.tpa.toFixed(2);$('vhz').textContent=d.hz.toFixed(1);$('vovr').textContent=d.ovr;

  $('gx').textContent=d.gyro[0].toFixed(1);$('gy').textContent=d.gyro[1].toFixed(1);$('gz').textContent=d.gyro[2].toFixed(1);
  $('balt').textContent=d.baro[0].toFixed(2);
  $('btmp').textContent=`${d.baro[2].toFixed(1)}hPa / ${d.baro[3].toFixed(1)}°C`;
  $('gsat').textContent=`${d.gps[0]}/${d.gps[1]} · H:${d.gps[2].toFixed(1)}`;
  $('gpos').textContent=d.ok[5]?`${d.gps[3].toFixed(6)}, ${d.gps[4].toFixed(6)}`:'Chưa có GPS Fix';
  $('gspd').textContent=d.gps[6].toFixed(1);
  if(d.pos){
    $('gerr').textContent=`${d.pos[0].toFixed(1)} / ${d.pos[1].toFixed(1)} (v:${Math.hypot(d.pos[2],d.pos[3]).toFixed(1)}m/s)`;
  }

  // Calib status
  const [seq,gyRun,gyPct,lvRun,lvPct,mgRun,mgPct,mgPts]=d.cal;
  const seqMsgs=['Sẵn sàng hiệu chuẩn','1/3: Đang cân Gyro (giữ yên)...','2/3: Cầm drone lên (chuẩn bị 3s)...','2/3: Xoay NGANG 360° (10s)','2/3: Chúc MŨI dọc 360° (10s)','2/3: Lật NGHIÊNG 360° (10s)','3/3: Đặt lên mặt phẳng (4s)...','3/3: Đang đo Mặt phẳng...','HOÀN TẤT & ĐÃ LƯU NVS!','THẤT BẠI — Kiểm tra cảm biến / giữ yên'];
  $('seq_banner').textContent=seqMsgs[seq]||'Đang chạy...';
  $('seq_banner').className='banner'+(seq===9?' bad':(seq>0&&seq<8?' warn':''));
  let sp=0;
  if(seq===1)sp=Math.round(gyPct*0.15);
  else if(seq>=2&&seq<=5)sp=15+Math.round(mgPct*0.7);
  else if(seq===6||seq===7)sp=85+Math.round(lvPct*0.15);
  else if(seq===8)sp=100;
  $('seq_bar').style.width=sp+'%';
  $('gylv_bar').style.width=(gyRun?gyPct:(lvRun?lvPct:0))+'%';
  $('mag_bar').style.width=(mgRun?mgPct:0)+'%';
  $('mag_pts').textContent=mgPts;
  $('mag_stat').textContent=mgRun?`Đang thu mẫu (${mgPct}%)`:'Chờ lệnh';

  if(d.ec){
    const [es,erem,eboot]=d.ec;
    const eb=$('ec_banner'),ebar=$('ec_bar');
    if(es===1){eb.textContent='THỦ CÔNG B1: Đang phát MAX 2000 µs — Cắm pin LiPo ngay, chờ beep rồi bấm B2!';eb.className='banner bad';ebar.style.width='100%';}
    else if(es===2){eb.textContent='THỦ CÔNG B2: Đã hạ MIN 1000 µs — Chờ ESC xác nhận beep rồi bấm Thoát';eb.className='banner warn';ebar.style.width='100%';}
    else if(es===3){eb.textContent=`AUTO ESC CAL: Đang phát MAX 2000 µs (còn ${(erem/1000).toFixed(1)}s) — Cắm pin LiPo ngay!`;eb.className='banner bad';ebar.style.width=Math.max(0,Math.min(100,100-(erem/80))).toFixed(0)+'%';}
    else if(es===4){eb.textContent=`AUTO ESC CAL: Đang giữ MIN 1000 µs (còn ${(erem/1000).toFixed(1)}s) — Đang lưu điểm thấp...`;eb.className='banner warn';ebar.style.width=Math.max(0,Math.min(100,100-(erem/35))).toFixed(0)+'%';}
    else{eb.textContent='ESC Calib đang tắt (4 ESC đang ở mức an toàn 1000 µs)';eb.className='banner';ebar.style.width='0%';}
    chip('ec_boot_st',eboot?'Boot Calib: ĐÃ HẸN 1 LẦN KHI CẮM PIN':'Boot Calib: Chưa hẹn',eboot?'warn':'');
  }

  if((lastSeq!==0&&seq===0)||(d.evId&&d.evId!==lastEvId)){
    if(d.evId&&d.evId!==lastEvId){
      if(d.ev)toast(d.ev,d.ev.includes('FAIL')||d.ev.includes('THAT BAI')||d.ev.includes('LOI'));
      lastEvId=d.evId;
    }
    loadCfg(false);
    loadLogs(false);
  }
  lastSeq=seq;
}
let bbParsed=null;
async function loadLogs(notify){
  try{
    const r=await fetch('/api/logs',{cache:'no-store'});
    if(!r.ok)return;
    const j=await r.json();
    $('bb_st').textContent=j.rec?'ĐANG GHI (ARMED)':(j.saving?'ĐANG LƯU FLASH...':'SẴN SÀNG');
    $('bb_ram').textContent=`${j.ramCnt} / ${j.ramCap} (${j.psram?'PSRAM':'RAM'} ${j.ramHz}Hz)`;
    $('bb_fs').textContent=j.fs?`${j.usedKb} / ${j.totKb} KB (${j.files.length} file)`:'Lỗi LittleFS';
    const tb=$('bb_tb');
    if(!j.files||j.files.length===0){
      tb.innerHTML='<tr><td colspan="7" class="hint">Chưa có file log nào lưu trong Flash. Hãy ARM rồi DISARM để tự động lưu.</td></tr>';
    }else{
      tb.innerHTML=j.files.map(f=>`<tr>
        <td class="mono">#${String(f.id).padStart(4,'0')}</td>
        <td class="mono">${f.hz} Hz</td>
        <td class="mono">${f.n}</td>
        <td class="mono">${(f.dur/1000).toFixed(1)} s</td>
        <td class="mono">${f.kb.toFixed(1)} KB</td>
        <td class="mono">${f.ap.toFixed(2)} / ${f.p.toFixed(2)}-${f.i.toFixed(2)}-${f.d.toFixed(3)}</td>
        <td><div class="acts" style="margin:0">
          <button onclick="previewLog(${f.id})">Xem đồ thị</button>
          <a href="/api/log.csv?id=${f.id}" style="text-decoration:none"><button class="pri" type="button">Tải CSV</button></a>
          <button class="dan" onclick="if(confirm('Xóa file #${f.id}?'))sendCmd('log_del',{id:String(${f.id})}).then(()=>loadLogs(false))">Xóa</button>
        </div></td>
      </tr>`).join('');
    }
    if(notify)toast('Đã cập nhật danh sách Blackbox');
  }catch(e){if(notify)toast('Lỗi đọc danh sách Blackbox',true);}
}
async function previewLog(id){
  try{
    toast('Đang tải log #'+id+' để vẽ đồ thị...');
    const r=await fetch('/api/log.csv?id='+id,{cache:'no-store'});
    if(!r.ok){toast('Không tải được CSV',true);return;}
    const txt=await r.text();
    const lines=txt.split(/\r?\n/).filter(l=>l&&!l.startsWith('#'));
    if(lines.length<2){toast('File log trống',true);return;}
    const hdr=lines[0].split(',');
    const rows=[];
    for(let i=1;i<lines.length;++i){
      const cols=lines[i].split(',').map(Number);
      if(cols.length>=hdr.length)rows.push(cols);
    }
    bbParsed={id,hdr,rows};
    $('bb_info').textContent=`Chuyến #${id} · ${rows.length} mẫu (${(rows[rows.length-1][0]/1000).toFixed(1)}s)`;
    drawBbChart();
  }catch(e){toast('Lỗi tải đồ thị',true);}
}
function drawBbChart(){
  if(!bbParsed||bbParsed.rows.length<2)return;
  const cv=$('bb_cv'),ctx=cv.getContext('2d');
  const W=cv.width,H=cv.height;
  ctx.clearRect(0,0,W,H);
  const g=$('bb_grp').value;
  const groups={
    att:[['roll_deg','#38bdf8'],['pitch_deg','#f59e0b'],['tgt_roll_deg','#a78bfa'],['tgt_pitch_deg','#34d399']],
    gyro:[['gx_dps','#ef4444'],['gy_dps','#22c55e'],['gz_dps','#3b82f6']],
    acc:[['ax_g','#ef4444'],['ay_g','#22c55e'],['az_g','#3b82f6']],
    pid:[['pid_r','#ef4444'],['pid_p','#22c55e'],['pid_y','#3b82f6']],
    esc:[['esc_fl','#ef4444'],['esc_fr','#22c55e'],['esc_bl','#3b82f6'],['esc_br','#f59e0b']],
    alt:[['baro_alt_m','#38bdf8'],['baro_vel_ms','#f59e0b']]
  };
  const series=groups[g]||groups.att;
  const idxMap={};bbParsed.hdr.forEach((h,i)=>idxMap[h.trim()]=i);
  let mn=1e9,mx=-1e9;
  for(const [col] of series){
    const ci=idxMap[col];if(ci===undefined)continue;
    for(const r of bbParsed.rows){const v=r[ci];if(v<mn)mn=v;if(v>mx)mx=v;}
  }
  if(mn>=mx){mn-=1;mx+=1;}
  const pad=(mx-mn)*0.08;mn-=pad;mx+=pad;
  ctx.strokeStyle='rgba(128,128,128,0.22)';ctx.lineWidth=1;
  for(let k=1;k<5;++k){const y=H*k/5;ctx.beginPath();ctx.moveTo(46,y);ctx.lineTo(W-8,y);ctx.stroke();}
  ctx.fillStyle='#94a3b8';ctx.font='11px monospace';
  for(let k=0;k<=4;++k){
    const y=12+(H-22)*k/4;
    const val=mx-(mx-mn)*k/4;
    ctx.fillText(val.toFixed(1),4,y);
  }
  const N=bbParsed.rows.length;
  series.forEach(([col,clr],si)=>{
    const ci=idxMap[col];if(ci===undefined)return;
    ctx.strokeStyle=clr;ctx.lineWidth=1.7;ctx.beginPath();
    for(let i=0;i<N;++i){
      const x=48+(W-56)*i/(N-1);
      const y=(H-14)-(H-24)*(bbParsed.rows[i][ci]-mn)/(mx-mn);
      if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);
    }
    ctx.stroke();
    ctx.fillStyle=clr;ctx.fillText(col,60+si*115,14);
  });
}
$('nav').onclick=e=>{
  if(e.target.tagName!=='BUTTON')return;
  const idx=e.target.dataset.t;
  if(idx!=='3'&&motorPing)stopMotors();
  document.querySelectorAll('#nav button').forEach(b=>b.classList.toggle('on',b===e.target));
  document.querySelectorAll('.tab').forEach((t,i)=>t.classList.toggle('on',String(i)===idx));
};
window.addEventListener('beforeunload',()=>{if(motorPing)navigator.sendBeacon('/api/cmd',new URLSearchParams({cmd:'stop_motors'}));});
buildControls();buildBars();loadCfg(false);
try{const sl=localStorage.getItem('quadx_lang');if(sl==='en'||sl==='vi')setLang(sl);else setLang('vi');}catch(e){setLang('vi');}
async function pollLoop(){
  try{
    const r=await fetch('/api/t',{cache:'no-store'});
    if(r.ok)updTelem(await r.json());
  }catch(e){
    $('dot').className='dot';$('cst').textContent=wtr('st_lost');
  }
  setTimeout(pollLoop,85);
}
pollLoop();
</script>
</body>
</html>
)quadx_webui";
