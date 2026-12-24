#include "wifi_logger.h"
#include "config.h"
#include <WiFi.h>
#include <WebServer.h>

namespace {
    WebServer g_server(80);
    WifiLogger* g_instance = nullptr;

    const char* modeToString(DriveMode mode) {
        switch (mode) {
            case DriveMode::NORMAL_PID:  return "ACC PID";
            case DriveMode::SHORT_BRAKE: return "SHORT-BRAKE!";
            case DriveMode::COAST:
            default:                     return "COAST (DUNG)";
        }
    }

    const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>SmartCar ACC - PID &amp; Ghi Log Slide</title>
<style>
  body { font-family: 'Segoe UI', Arial, sans-serif; background: #121212; color: #eee; margin: 0; padding: 10px; text-align: center; }
  h2 { color: #00adb5; margin: 8px 0; font-size: 1.25em; }
  .card { background: #1e1e1e; border: 1px solid #333; border-radius: 10px; padding: 12px; margin: 10px auto; max-width: 460px; text-align: left; }
  .card h3 { margin: 0 0 8px 0; color: #00adb5; font-size: 1.0em; border-bottom: 1px solid #333; padding-bottom: 5px; }
  .badge { display: inline-block; padding: 5px 12px; border-radius: 20px; font-weight: bold; font-size: 0.9em; }
  .b-run { background: #2e7d32; color: #fff; }
  .b-stop { background: #555; color: #fff; }
  .b-err { background: #c62828; color: #fff; }
  .row { display: flex; justify-content: space-between; margin: 6px 0; font-size: 0.95em; }
  .val { font-weight: bold; color: #ff2e63; font-size: 1.1em; }
  .val2 { font-weight: bold; color: #f9ed69; }
  .btn { border: none; border-radius: 8px; padding: 12px 14px; font-size: 15px; font-weight: bold; color: #fff; cursor: pointer; width: 48%; margin: 4px 0; }
  .btn-start { background: #2e7d32; }
  .btn-stop { background: #d32f2f; }
  .btn-dl { background: #00adb5; color: #000; width: 100%; margin-top: 8px; }
  .btn-clear { background: #455a64; width: 100%; margin-top: 6px; padding: 8px; font-size: 13px; }
  .btn:active { transform: scale(0.98); }
  .flex-btn { display: flex; justify-content: space-between; gap: 8px; }
  .tune-grid { display: grid; grid-template-columns: 1fr 90px; gap: 6px; align-items: center; font-size: 0.9em; }
  input[type=number] { background: #2a2a2a; color: #fff; border: 1px solid #555; border-radius: 6px; padding: 6px; width: 76px; text-align: right; }
  .hint { font-size: 0.82em; color: #aaa; margin-top: 6px; line-height: 1.4; }
  table { width: 100%; border-collapse: collapse; font-size: 0.88em; margin-top: 6px; }
  td { border-bottom: 1px solid #2c2c2c; padding: 5px 2px; }
  td:last-child { text-align: right; font-weight: bold; color: #00e5ff; }
</style>
</head>
<body>
  <h2>🏎️ SMART CAR ACC — CASCADED PID</h2>

  <div class="card" style="text-align:center;">
    <div style="margin-bottom:8px;">
      <span id="runBadge" class="badge b-stop">ĐANG DỪNG (STANDBY)</span>
      <span id="tofBadge" class="badge b-stop" style="margin-left:6px;">VL53L1X: ...</span>
    </div>
    <div class="flex-btn">
      <button class="btn btn-start" onclick="cmd('/start')">▶ CHẠY ACC &amp; GHI LOG</button>
      <button class="btn btn-stop" onclick="cmd('/stop')">🛑 DỪNG &amp; CHỐT LOG</button>
    </div>
    <div class="hint">Bấm <b>CHẠY ACC</b> để bắt đầu ghi dữ liệu 50Hz từ t = 0s (tối đa 30s). Bấm <b>DỪNG</b> khi xong kịch bản rồi tải CSV.</div>
  </div>

  <div class="card">
    <h3>📡 THÔNG SỐ THỜI GIAN THỰC</h3>
    <div class="row"><span>Khoảng cách đo / đặt:</span><span class="val"><span id="dMeas">0.0</span> / <span id="dSet">25.0</span> cm</span></div>
    <div class="row"><span>Vận tốc đo / đặt:</span><span class="val2"><span id="vMeas">0.00</span> / <span id="vSet">0.00</span> m/s</span></div>
    <div class="row"><span>PWM / Chế độ:</span><span><b id="pwm">0.0</b>% &bull; <b id="mode" style="color:#00adb5;">COAST</b></span></div>
    <div class="row"><span>Tổng xung Encoder:</span><span id="pulses" style="color:#f9ed69; font-weight:bold;">0</span></div>
    <div class="row"><span>Bộ đệm Log RAM:</span><span><b id="samples">0</b> / 1500 mẫu (<span id="dur">0.0</span>s)</span></div>
  </div>

  <div class="card">
    <h3>📊 TÓM TẮT CHỈ SỐ ĐƯA VÀO SLIDE</h3>
    <table>
      <tr><td>Khoảng cách ban đầu (D₀)</td><td id="mD0">--</td></tr>
      <tr><td>Khoảng cách gần nhất (D_min)</td><td id="mDmin">--</td></tr>
      <tr><td>Khoảng cách cuối (D_end)</td><td id="mDend">--</td></tr>
      <tr><td>Sai số xác lập cuối (|D_end - D_set|)</td><td id="mEss">--</td></tr>
      <tr><td>Vận tốc cực đại (V_max)</td><td id="mVmax">--</td></tr>
      <tr><td>Thời gian xác lập (±2.5 cm)</td><td id="mTs">--</td></tr>
      <tr><td>Số lần kích hoạt Short-Brake</td><td id="mBrk">--</td></tr>
    </table>
    <button class="btn btn-dl" onclick="downloadCsv()">📥 TẢI FILE CSV (acc_log.csv)</button>
    <button class="btn btn-clear" onclick="cmd('/clear')">🗑️ Xóa bộ đệm Log</button>
  </div>

  <div class="card">
    <h3>🛠️ TINH CHỈNH NHANH TRÊN SÀN (KHÔNG CẦN NẠP LẠI)</h3>
    <div class="tune-grid">
      <label for="inKp">Vòng ngoài Kp (mặc định 1.5):</label>
      <input id="inKp" type="number" step="0.1" min="0.1" max="10" value="1.5">
      <label for="inPwm">Giới hạn PWM tối đa % (mặc định 58):</label>
      <input id="inPwm" type="number" step="2" min="20" max="100" value="58">
      <label for="inD0">Khoảng cách dừng d₀ (cm, mặc định 25):</label>
      <input id="inD0" type="number" step="1" min="15" max="100" value="25">
    </div>
    <div class="flex-btn" style="margin-top:8px;">
      <button class="btn btn-start" style="padding:8px; font-size:13px;" onclick="applyTune()">💾 Áp dụng</button>
      <button class="btn btn-clear" style="width:48%; margin:4px 0;" onclick="resetTune()">↩ Mặc định</button>
    </div>
  </div>

<script>
  let tuneLoaded = false;

  function cmd(url) {
    fetch(url).then(() => pollStatus());
  }

  function downloadCsv() {
    window.location.href = '/download.csv';
  }

  function applyTune() {
    const kp = document.getElementById('inKp').value;
    const pwm = document.getElementById('inPwm').value;
    const d0 = document.getElementById('inD0').value;
    fetch(`/tune?kp=${kp}&pwm=${pwm}&d0=${d0}`).then(() => pollStatus());
  }

  function resetTune() {
    document.getElementById('inKp').value = 1.5;
    document.getElementById('inPwm').value = 58;
    document.getElementById('inD0').value = 25;
    applyTune();
  }

  function pollStatus() {
    fetch('/status')
      .then(r => r.json())
      .then(d => {
        const rb = document.getElementById('runBadge');
        rb.innerText = d.running ? 'ĐANG CHẠY ACC & GHI LOG' : 'ĐANG DỪNG (STANDBY)';
        rb.className = 'badge ' + (d.running ? 'b-run' : 'b-stop');

        const tb = document.getElementById('tofBadge');
        tb.innerText = d.tofReady ? 'VL53L1X: OK' : '❌ LỖI VL53L1X';
        tb.className = 'badge ' + (d.tofReady ? 'b-run' : 'b-err');

        document.getElementById('dMeas').innerText = (d.dMeas * 100).toFixed(1);
        document.getElementById('dSet').innerText = (d.dSet * 100).toFixed(1);
        document.getElementById('vMeas').innerText = d.vMeas.toFixed(2);
        document.getElementById('vSet').innerText = d.vSet.toFixed(2);
        document.getElementById('pwm').innerText = d.pwm.toFixed(1);
        document.getElementById('mode').innerText = d.mode;
        document.getElementById('pulses').innerText = d.pulses;
        document.getElementById('samples').innerText = d.samples;
        document.getElementById('dur').innerText = d.duration.toFixed(1);

        if (d.samples > 0) {
          document.getElementById('mD0').innerText = (d.d0 * 100).toFixed(1) + ' cm';
          document.getElementById('mDmin').innerText = (d.dMin * 100).toFixed(1) + ' cm';
          document.getElementById('mDend').innerText = (d.dEnd * 100).toFixed(1) + ' cm';
          document.getElementById('mEss').innerText = (d.ess * 100).toFixed(2) + ' cm';
          document.getElementById('mVmax').innerText = d.vMax.toFixed(2) + ' m/s';
          document.getElementById('mTs').innerText = d.ts >= 0 ? d.ts.toFixed(2) + ' s' : 'Chưa ổn định';
          document.getElementById('mBrk').innerText = d.brakeEvents + ' lần (' + d.brakeMs + ' ms)';
        } else {
          ['mD0','mDmin','mDend','mEss','mVmax','mTs','mBrk'].forEach(id => document.getElementById(id).innerText = '--');
        }

        if (!tuneLoaded) {
          document.getElementById('inKp').value = d.kp.toFixed(1);
          document.getElementById('inPwm').value = Math.round(d.maxPwm);
          document.getElementById('inD0').value = Math.round(d.dStandstill * 100);
          tuneLoaded = true;
        }
      })
      .catch(() => {});
  }

  pollStatus();
  setInterval(pollStatus, 500);
</script>
</body>
</html>
)rawliteral";
}

void WifiLogger::begin() {
    g_instance = this;
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);

    g_server.on("/", []() { if (g_instance) g_instance->handleRoot(); });
    g_server.on("/status", []() { if (g_instance) g_instance->handleStatus(); });
    g_server.on("/start", []() { if (g_instance) g_instance->handleStart(); });
    g_server.on("/stop", []() { if (g_instance) g_instance->handleStop(); });
    g_server.on("/clear", []() { if (g_instance) g_instance->handleClear(); });
    g_server.on("/tune", []() { if (g_instance) g_instance->handleTune(); });
    g_server.on("/download.csv", []() { if (g_instance) g_instance->handleDownloadCsv(); });

    g_server.begin();
}

void WifiLogger::handleClient() {
    g_server.handleClient();
}

void WifiLogger::clearLog() {
    _sampleCount = 0;
}

void WifiLogger::addSample(uint32_t relTimeMs, float dSet, float dMeas, float vSet, float vMeas, float pwmPct, uint8_t brake) {
    if (_sampleCount >= _maxSamples) return;
    LogSample& s = _buffer[_sampleCount++];
    s.timeMs = relTimeMs;
    s.dSet   = dSet;
    s.dMeas  = dMeas;
    s.vSet   = vSet;
    s.vMeas  = vMeas;
    s.pwmPct = pwmPct;
    s.brake  = brake;
}

void WifiLogger::updateLive(const LiveTelemetry& live) {
    _live = live;
}

bool WifiLogger::consumeStartRequest() {
    if (_startReq) {
        _startReq = false;
        return true;
    }
    return false;
}

bool WifiLogger::consumeStopRequest() {
    if (_stopReq) {
        _stopReq = false;
        return true;
    }
    return false;
}

bool WifiLogger::consumeTuneRequest(TuneParams& outParams) {
    if (_tuneReq) {
        _tuneReq = false;
        outParams = _tunings;
        return true;
    }
    return false;
}

void WifiLogger::setCurrentTunings(const TuneParams& params) {
    _tunings = params;
}

void WifiLogger::handleRoot() {
    g_server.send(200, "text/html; charset=utf-8", HTML_PAGE);
}

void WifiLogger::handleStart() {
    _startReq = true;
    g_server.send(200, "text/plain", "OK");
}

void WifiLogger::handleStop() {
    _stopReq = true;
    g_server.send(200, "text/plain", "OK");
}

void WifiLogger::handleClear() {
    if (!_live.accRunning) {
        clearLog();
    }
    g_server.send(200, "text/plain", "OK");
}

void WifiLogger::handleTune() {
    if (g_server.hasArg("kp"))  _tunings.outerKp      = constrain(g_server.arg("kp").toFloat(), 0.1f, 10.0f);
    if (g_server.hasArg("pwm")) _tunings.maxPwmPct    = constrain(g_server.arg("pwm").toFloat(), 20.0f, 100.0f);
    if (g_server.hasArg("d0"))  _tunings.dStandstillM = constrain(g_server.arg("d0").toFloat() / 100.0f, 0.15f, 1.00f);
    _tuneReq = true;
    g_server.send(200, "text/plain", "OK");
}

void WifiLogger::handleStatus() {
    float d0 = 0.0f, dMin = 0.0f, dEnd = 0.0f, ess = 0.0f, vMax = 0.0f, ts = -1.0f, duration = 0.0f;
    uint16_t brakeEvents = 0;
    uint32_t brakeMs = 0;

    if (_sampleCount > 0) {
        d0   = _buffer[0].dMeas;
        dMin = _buffer[0].dMeas;
        dEnd = _buffer[_sampleCount - 1].dMeas;
        ess  = fabs(_buffer[_sampleCount - 1].dMeas - _buffer[_sampleCount - 1].dSet);
        duration = (_buffer[_sampleCount - 1].timeMs - _buffer[0].timeMs) / 1000.0f;

        uint8_t prevBrake = 0;
        int32_t lastOutOfBandIdx = -1;
        for (uint16_t i = 0; i < _sampleCount; i++) {
            const LogSample& s = _buffer[i];
            if (s.dMeas < dMin) dMin = s.dMeas;
            if (fabs(s.vMeas) > vMax) vMax = fabs(s.vMeas);
            if (s.brake) {
                if (!prevBrake) brakeEvents++;
                if (i > 0) brakeMs += (s.timeMs - _buffer[i - 1].timeMs);
            }
            prevBrake = s.brake;
            if (fabs(s.dMeas - s.dSet) > 0.025f) {
                lastOutOfBandIdx = i;
            }
        }
        // Thời gian xác lập: thời điểm sau khi mẫu cuối cùng vượt ngưỡng ±2.5 cm
        if (lastOutOfBandIdx < static_cast<int32_t>(_sampleCount) - 5) {
            uint16_t settleIdx = (lastOutOfBandIdx < 0) ? 0 : static_cast<uint16_t>(lastOutOfBandIdx + 1);
            ts = (_buffer[settleIdx].timeMs - _buffer[0].timeMs) / 1000.0f;
        }
    }

    char json[512];
    snprintf(json, sizeof(json),
             "{\"running\":%s,\"tofReady\":%s,\"dMeas\":%.3f,\"dSet\":%.3f,"
             "\"vMeas\":%.3f,\"vSet\":%.3f,\"pwm\":%.1f,\"mode\":\"%s\","
             "\"pulses\":%lu,\"samples\":%u,\"duration\":%.2f,"
             "\"d0\":%.3f,\"dMin\":%.3f,\"dEnd\":%.3f,\"ess\":%.3f,"
             "\"vMax\":%.3f,\"ts\":%.2f,\"brakeEvents\":%u,\"brakeMs\":%lu,"
             "\"kp\":%.2f,\"maxPwm\":%.1f,\"dStandstill\":%.3f}",
             _live.accRunning ? "true" : "false",
             _live.tofReady ? "true" : "false",
             _live.dMeas, _live.dSet,
             _live.vMeas, _live.vSet, _live.pwmPct, modeToString(_live.mode),
             static_cast<unsigned long>(_live.totalPulses),
             _sampleCount, duration,
             d0, dMin, dEnd, ess, vMax, ts,
             brakeEvents, static_cast<unsigned long>(brakeMs),
             _tunings.outerKp, _tunings.maxPwmPct, _tunings.dStandstillM);

    g_server.send(200, "application/json", json);
}

void WifiLogger::handleDownloadCsv() {
    // An toàn: nếu xe đang chạy mà người dùng bấm tải CSV thì yêu cầu dừng xe ngay
    if (_live.accRunning) {
        _stopReq = true;
    }

    g_server.sendHeader("Content-Disposition", "attachment; filename=\"acc_log.csv\"");
    g_server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    g_server.send(200, "text/csv", "");

    g_server.sendContent("Time_ms,D_set_m,D_meas_m,V_set_ms,V_meas_ms,PWM_pct,Brake\n");

    String chunk;
    chunk.reserve(1024);
    char line[96];

    for (uint16_t i = 0; i < _sampleCount; i++) {
        const LogSample& s = _buffer[i];
        snprintf(line, sizeof(line), "%lu,%.3f,%.3f,%.3f,%.3f,%.1f,%u\n",
                 static_cast<unsigned long>(s.timeMs),
                 s.dSet, s.dMeas, s.vSet, s.vMeas, s.pwmPct, s.brake);
        chunk += line;

        if (chunk.length() >= 800) {
            g_server.sendContent(chunk);
            chunk = "";
        }
    }
    if (chunk.length() > 0) {
        g_server.sendContent(chunk);
    }
    g_server.sendContent("");
}

