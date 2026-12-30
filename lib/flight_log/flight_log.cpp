#include "flight_log.h"
#include "variables.h"
#include <LittleFS.h>
#include <WiFi.h>
#include <WebServer.h>

namespace {
constexpr const char* LOG_PATH = "/flight_log.csv";
constexpr unsigned long LOG_PERIODE_MS = 50; // 20 Hz (lebih aman untuk flash daripada 100 Hz)
constexpr size_t FLUSH_PER_BARIS = 20;

WebServer server(80);
File logFile;
bool loggingAktif = false;
unsigned long lastLogMs = 0;
size_t barisSejakFlush = 0;

void tulisHeaderJikaKosong() {
    File f = LittleFS.open(LOG_PATH, FILE_READ);
    bool kosong = (!f || f.size() == 0);
    if (f) f.close();

    if (kosong) {
        File w = LittleFS.open(LOG_PATH, FILE_WRITE);
        if (w) {
            w.println("ms,state,key_pid1,accel_dyn,alt_m,vz_ms,roll_deg,pitch_deg,yaw_deg,flap_l,flap_r");
            w.close();
        }
    }
}

void tutupLogFile() {
    if (logFile) {
        logFile.flush();
        logFile.close();
    }
    barisSejakFlush = 0;
}

const char* stateToStr(FlightState s) {
    switch (s) {
        case PRE_LAUNCH: return "PRE_LAUNCH";
        case ASCENT:     return "ASCENT";
        case APOGEE:     return "APOGEE";
        case DESCENT:    return "DESCENT";
        case LANDED:     return "LANDED";
        default:         return "UNKNOWN";
    }
}

const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html>
<head>
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>UAV Flight Log</title>
  <style>
    body{font-family:system-ui,sans-serif;max-width:640px;margin:24px auto;padding:0 16px}
    button,a.btn{display:inline-block;padding:10px 14px;margin:4px 6px 4px 0;text-decoration:none;border:1px solid #333;border-radius:6px;background:#f4f4f4;color:#111;cursor:pointer}
    .card{padding:12px;border:1px solid #ddd;border-radius:8px;margin-top:12px}
  </style>
</head>
<body>
  <h2>UAV Flight Log (CSV)</h2>
  <div>
    <button onclick="aksi('/log/start')">Start Log</button>
    <button onclick="aksi('/log/stop')">Stop Log</button>
    <button onclick="aksi('/log/clear')">Clear CSV</button>
    <a class="btn" href="/log.csv" download="flight_log.csv">Download CSV</a>
  </div>
  <div class="card" id="status">Memuat status...</div>
  <script>
    async function refreshStatus(){
      const r = await fetch('/log/status');
      const d = await r.json();
      document.getElementById('status').innerHTML =
        `Status: <b>${d.recording ? 'RECORDING' : 'STOPPED'}</b><br>` +
        `Ukuran file: <b>${d.size_bytes} bytes</b><br>` +
        `State sekarang: <b>${d.state}</b> | Key_PID1: <b>${d.key_pid1}</b>`;
    }
    async function aksi(url){
      await fetch(url, {method:'POST'});
      refreshStatus();
    }
    refreshStatus();
    setInterval(refreshStatus, 1000);
  </script>
</body>
</html>
)HTML";
} // namespace

void init_Flight_Log() {
    if (!LittleFS.begin(true)) {
        Serial.println("LittleFS mount gagal!");
        return;
    }
    tulisHeaderJikaKosong();

    // AP mode lokal buat ambil log di lapangan tanpa butuh router
    WiFi.mode(WIFI_AP);
    WiFi.softAP("UAV-FlightLog", "12345678");
    handle_Web_Log_Routes();
    server.begin();
}

void set_Logging_Aktif(bool aktif) {
    if (aktif == loggingAktif) return;
    if (aktif) {
        tulisHeaderJikaKosong();
        logFile = LittleFS.open(LOG_PATH, FILE_APPEND);
        if (logFile) {
            loggingAktif = true;
            barisSejakFlush = 0;
        }
    } else {
        loggingAktif = false;
        tutupLogFile();
    }
}

bool is_Logging_Aktif() {
    return loggingAktif;
}

void clear_Flight_Log() {
    bool wasRecording = loggingAktif;
    set_Logging_Aktif(false);
    LittleFS.remove(LOG_PATH);
    tulisHeaderJikaKosong();
    if (wasRecording) {
        set_Logging_Aktif(true);
    }
}

void update_Flight_Log() {
    if (!loggingAktif || !logFile) return;

    unsigned long now = millis();
    if (now - lastLogMs < LOG_PERIODE_MS) return;
    lastLogMs = now;

    logFile.printf(
        "%lu,%s,%d,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
        now,
        stateToStr(state_sekarang),
        Key_PID1 ? 1 : 0,
        Accel_Dinamis,
        Ketinggian,
        Kecepatan_Vertikal,
        Roll_UAV,
        Pitch_UAV,
        Yaw_UAV,
        Flap_Kiri,
        Flap_Kanan
    );

    barisSejakFlush++;
    if (barisSejakFlush >= FLUSH_PER_BARIS) {
        logFile.flush();
        barisSejakFlush = 0;
    }
}

void handle_Web_Log_Routes() {
    server.on("/", HTTP_GET, []() {
        server.send_P(200, "text/html", INDEX_HTML);
    });

    server.on("/log/status", HTTP_GET, []() {
        size_t sz = 0;
        if (!loggingAktif && LittleFS.exists(LOG_PATH)) {
            File f = LittleFS.open(LOG_PATH, FILE_READ);
            if (f) { sz = f.size(); f.close(); }
        } else if (logFile) {
            sz = logFile.size();
        }
        String json = "{\"recording\":" + String(loggingAktif ? "true" : "false") +
                      ",\"size_bytes\":" + String(sz) +
                      ",\"state\":\"" + String(stateToStr(state_sekarang)) + "\"" +
                      ",\"key_pid1\":" + String(Key_PID1 ? 1 : 0) + "}";
        server.send(200, "application/json", json);
    });

    server.on("/log/start", HTTP_POST, []() {
        set_Logging_Aktif(true);
        server.send(200, "text/plain", "OK");
    });

    server.on("/log/stop", HTTP_POST, []() {
        set_Logging_Aktif(false);
        server.send(200, "text/plain", "OK");
    });

    server.on("/log/clear", HTTP_POST, []() {
        clear_Flight_Log();
        server.send(200, "text/plain", "CLEARED");
    });

    server.on("/log.csv", HTTP_GET, []() {
        if (loggingAktif) {
            logFile.flush();
        }
        if (!LittleFS.exists(LOG_PATH)) {
            server.send(404, "text/plain", "Log kosong");
            return;
        }
        File f = LittleFS.open(LOG_PATH, FILE_READ);
        if (!f) {
            server.send(500, "text/plain", "Gagal buka file");
            return;
        }
        server.sendHeader("Content-Disposition", "attachment; filename=\"flight_log.csv\"");
        server.streamFile(f, "text/csv");
        f.close();
    });
}

void loop_Web_Log() {
    server.handleClient();
}
