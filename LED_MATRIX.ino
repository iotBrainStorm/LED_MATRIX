#include "esp_sntp.h"       // Non-blocking SNTP event callbacks
#include "time.h"           // Time & NTP management
#include <Adafruit_AHT10.h> // AHT10 Temperature & Humidity sensor
#include <Arduino.h>
#include <ArduinoJson.h>       // JSON parsing and serialization
#include <BH1750.h>            // BH1750 Light Sensor
#include <ESPAsyncWebServer.h> // Non-blocking async web server
#include <ESPmDNS.h>           // Local domain name resolution (.local)
#include <HTTPClient.h>        // HTTP client utility
#include <HardwareSerial.h>    // Hardware Serial
#include <MD_MAX72xx.h>        // LED Matrix MAX72XX hardware driver
#include <MD_Parola.h>         // LED Matrix Parola library
#include <Preferences.h>       // To save Online/Offline state permanently
#include <SPI.h>               // SPI communication for LED matrix
#include <SPIFFS.h>            // Flash File System
#include <Ticker.h>
#include <WiFi.h>
#include <WiFiManager.h> // Config portal for WiFi credentials
#include <Wire.h>        // I2C communication for sensors
#include <arduinoFFT.h>  // Audio FFT frequency analysis
#include <driver/i2s.h>  // ESP32 I2S driver for INMP441
#include <math.h>
#include <new> // Safe non-throwing allocation for /upload JSON body

// ==========================================
// HARDWARE DEFINITION & PIN ASSIGNMENTS
// ==========================================
MD_MAX72XX::moduleType_t HARDWARE_TYPE = MD_MAX72XX::FC16_HW;
char hardwareTypeStr[20] = "FC16_HW";

MD_MAX72XX::moduleType_t parseHardwareType(const char *str) {
  if (strcmp(str, "GENERIC_HW") == 0)
    return MD_MAX72XX::GENERIC_HW;
  if (strcmp(str, "PAROLA_HW") == 0)
    return MD_MAX72XX::PAROLA_HW;
  if (strcmp(str, "ICSTATION_HW") == 0)
    return MD_MAX72XX::ICSTATION_HW;
  return MD_MAX72XX::FC16_HW; // Default
}

// Memory limits strictly set for standard ESP32 Dev Kit
#define MAX_SUPPORTED_DEVICES 32
#define MAX_SUPPORTED_FFT 256

int ABSOLUTE_MAX_DEVICES = 32; // Now a configurable variable
uint8_t MAX_DEVICES = 4;
#define CLK_PIN 18
#define DATA_PIN 23
#define CS_PIN 5

BH1750 lightMeter;
bool bh1750Found = false;
unsigned long lastLightCheck = 0 - 2000;
const unsigned long LIGHT_POLL_INTERVAL = 2000; // 2 seconds
int currentAutoLuxBrightness = 7;               // Mapped brightness (0-15)

// INMP441 I2S MEMS Microphone Pins. L/R pin should be connected with GND for left chanel only
#define I2S_SCK 14
#define I2S_WS 15
#define I2S_SD 32
#define I2S_PORT I2S_NUM_0

#define MAX_ZONES 20
#define MAX_SCENES 100
#define MAX_PLAYLISTS 30
#define CONFIG_FILE "/config.json"
const char *BUILD_ETAG = "\"" __DATE__ "-" __TIME__ "\"";

// ==========================================
// GLOBAL OBJECTS & STATE
// ==========================================
MD_Parola *P_ptr = nullptr;
#define P (*P_ptr)
Adafruit_AHT10 aht;
AsyncWebServer server(80);
AsyncWebSocket wsTerminal("/ws/terminal"); // <-- NEW: WebSocket for Terminal
char mdnsHostname[32];

const char *ntpServer1 = "pool.ntp.org";
const char *ntpServer2 = "time.google.com";
const long gmtOffset_sec = 19800; // IST (UTC+5:30)
const int daylightOffset_sec = 0;

bool ahtFound = false;
volatile bool configUpdated = false;
volatile bool ntpHasSynced = false;
volatile bool sysRestartReq = false;
volatile bool sysForgetWifiReq = false;
volatile bool sysFactoryResetReq = false;

// ==========================================
// /upload WIRELESS FLASH UPLOADER STATE
// (Fixed Auth: esp / 456456, Max 3 Attempts)
// ==========================================
bool spiffsMounted = false;
SemaphoreHandle_t fsMutex = nullptr;
SemaphoreHandle_t uploadAuthMutex = nullptr;

static constexpr size_t MAX_SMALL_JSON_BYTES = 1024;
static constexpr uint32_t MIN_FREE_HEAP_FOR_UPLOAD = 16000;
static constexpr uint8_t UPLOAD_AUTH_MAX_ATTEMPTS = 3;
static constexpr unsigned long UPLOAD_SESSION_TTL_MS = 900000UL; // 15 min inactivity timeout

const char *UPLOAD_ADMIN_ID = "esp";
const char *UPLOAD_ADMIN_PASS = "456456";

uint8_t uploadAuthFailedAttempts = 0;
bool uploadAuthLocked = false;         // Resets ONLY on fresh hardware restart
char uploadSessionToken[65] = "";      // 256-bit random hex token (64 chars + NUL)
IPAddress uploadSessionIp(0, 0, 0, 0); // Token bound to client IP
unsigned long uploadSessionLastSeenMs = 0;

struct FsFileUploadSession {
  bool active = false;
  AsyncWebServerRequest *owner = nullptr;
  File file;
  char path[36] = "";
  size_t bytesWritten = 0;
  bool fileOpened = false;
  bool ok = false;
  bool completed = false;
  char errorMsg[64] = "";
};
FsFileUploadSession fsUploadSession;

struct ConfigUploadSession {
  bool active = false;
  AsyncWebServerRequest *owner = nullptr;
  File file;
  bool ok = false;
};
ConfigUploadSession cfgUploadSession;

struct SmallJsonBody {
  char data[MAX_SMALL_JSON_BYTES + 1];
  size_t len = 0;
  bool overflow = false;
};

// Forward declarations used by /upload handlers
void triggerConfigBeep();
void updateSpiffsStatsCache();
void checkHourlyChimeStatus();

static const char UPLOAD_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>LED Studio Flash Uploader</title>
<style>
  :root{--bg:#0d1117;--card:#161b22;--bd:#30363d;--tx:#e6edf3;--mut:#8b949e;--acc:#2f81f7;--ok:#3fb950;--warn:#d29922;--err:#f85149}
  *{box-sizing:border-box;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
  body{margin:0;background:var(--bg);color:var(--tx);padding:20px}
  .wrap{max-width:720px;margin:0 auto}
  .card{background:var(--card);border:1px solid var(--bd);border-radius:12px;padding:18px;margin-bottom:16px}
  .hidden{display:none!important}
  h1{margin:0 0 6px;font-size:20px;display:flex;justify-content:space-between;align-items:center;gap:10px;flex-wrap:wrap}
  .sub{color:var(--mut);font-size:13px;margin:0 0 14px}
  .field{margin-bottom:12px}
  .field label{display:block;font-size:12px;color:var(--mut);margin-bottom:5px;font-weight:600}
  .field input{width:100%;background:#0d1117;border:1px solid var(--bd);border-radius:8px;padding:10px 12px;color:var(--tx);font-size:14px;outline:none}
  .field input:focus{border-color:var(--acc)}
  .alert{padding:10px 12px;border-radius:8px;font-size:13px;margin-bottom:12px;border:1px solid var(--bd);background:#0d1117}
  .alert.err{border-color:rgba(248,81,73,.5);background:rgba(248,81,73,.1);color:#ffa198}
  .alert.ok{border-color:rgba(63,185,80,.5);background:rgba(63,185,80,.1);color:#7ee787}
  .alert.warn{border-color:rgba(210,153,34,.5);background:rgba(210,153,34,.1);color:#f2cc60}
  .stats{display:grid;grid-template-columns:repeat(auto-fit,minmax(140px,1fr));gap:10px;margin-bottom:12px}
  .stat{background:#0d1117;border:1px solid var(--bd);border-radius:8px;padding:10px}
  .stat b{display:block;font-size:15px;margin-top:2px}
  .stat span{font-size:11px;color:var(--mut);text-transform:uppercase}
  .bar{height:8px;background:#21262d;border-radius:99px;overflow:hidden}
  .bar>div{height:100%;background:var(--acc);width:0%;transition:width .18s}
  .drop{border:2px dashed var(--bd);border-radius:10px;padding:24px 16px;text-align:center;cursor:pointer;transition:.15s}
  .drop.over{border-color:var(--acc);background:rgba(47,129,247,.08)}
  .drop.has-files{border-color:var(--ok);background:rgba(63,185,80,.04);text-align:left;padding:16px}
  .dz-head{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px;gap:8px;flex-wrap:wrap}
  .dz-list{display:flex;flex-direction:column;gap:6px;max-height:220px;overflow:auto}
  .dz-item{display:flex;align-items:center;justify-content:space-between;gap:10px;background:#0d1117;border:1px solid var(--bd);border-radius:8px;padding:7px 10px;font-size:13px}
  .dz-name{font-family:ui-monospace,Consolas,monospace;word-break:break-all}
  .dz-meta{display:flex;align-items:center;gap:8px;flex-shrink:0}
  .dz-sz{font-family:ui-monospace,Consolas,monospace;font-size:12px;color:var(--mut)}
  .dz-rm{background:transparent;border:1px solid rgba(248,81,73,.4);color:var(--err);border-radius:6px;padding:2px 7px;font-size:12px;cursor:pointer}
  .row{display:flex;gap:10px;flex-wrap:wrap;margin-top:12px;align-items:center}
  button,a.btn{background:var(--acc);color:#fff;border:0;border-radius:8px;padding:9px 14px;font-size:14px;font-weight:600;cursor:pointer;text-decoration:none;display:inline-flex;align-items:center;gap:6px}
  button.sec,a.sec{background:#21262d;border:1px solid var(--bd);color:var(--tx)}
  button.del{background:transparent;border:1px solid rgba(248,81,73,.4);color:var(--err);padding:4px 9px;font-size:12px}
  button:disabled{opacity:.5;cursor:not-allowed}
  #log{margin-top:12px;font-family:ui-monospace,Consolas,monospace;font-size:12px;background:#0d1117;border:1px solid var(--bd);border-radius:8px;padding:10px;max-height:160px;overflow:auto;white-space:pre-wrap;display:none}
  table{width:100%;border-collapse:collapse;font-size:13px}
  th,td{text-align:left;padding:8px 6px;border-bottom:1px solid var(--bd)}
  th{color:var(--mut);font-weight:600;font-size:12px}
  td.sz{font-family:ui-monospace,Consolas,monospace;color:var(--mut);white-space:nowrap}
  td.act{text-align:right;white-space:nowrap}
</style>
</head>
<body>
<div class="wrap">
  <div class="card" id="authCard" style="max-width:440px;margin:32px auto">
    <h1><span>Protected Flash Uploader</span></h1>
    <p class="sub">Sign in with Admin credentials. Maximum 3 failed attempts before a fresh hardware restart is required.</p>
    <div id="authMsg" class="alert hidden"></div>
    <form id="loginForm" onsubmit="doLogin(event)">
      <div class="field">
        <label for="uName">Admin Username</label>
        <input id="uName" type="text" autocomplete="username" required>
      </div>
      <div class="field">
        <label for="uPass">Password</label>
        <input id="uPass" type="password" autocomplete="current-password" required>
      </div>
      <div class="row">
        <button id="loginBtn" type="submit">Unlock</button>
      </div>
    </form>
  </div>

  <div id="uploaderApp" class="hidden">
    <div class="card">
      <h1>
        <span>Flash Storage Uploader</span>
        <span style="display:flex;gap:8px;flex-wrap:wrap">
          <a class="btn sec" href="/">Open Home</a>
          <button class="sec" onclick="rebootDevice()">Reboot</button>
          <button class="del" onclick="doLogout()">Logout</button>
        </span>
      </h1>
      <p class="sub">Drop all <b>.gz</b> / web files from your <code>data/</code> folder here to upload directly into SPIFFS flash.</p>
      <div class="stats">
        <div class="stat"><span>Board / FS</span><b id="stBoard">-</b></div>
        <div class="stat"><span>Storage Used</span><b id="stUsed">-</b></div>
        <div class="stat"><span>Storage Free</span><b id="stFree">-</b></div>
        <div class="stat"><span>Free Heap</span><b id="stHeap">-</b></div>
      </div>
      <div class="bar"><div id="stBar"></div></div>
    </div>

    <div class="card">
      <div class="drop" id="dropZone" onclick="fileInput.click()">
        <div id="dzEmpty">
          <div style="font-size:15px;font-weight:600">Drag &amp; drop the files here</div>
          <div style="font-size:12px;color:var(--mut);margin-top:4px">Supports multiple files (index.html.gz, icon.svg, config.json)</div>
        </div>
        <div id="dzFilled" class="hidden">
          <div class="dz-head">
            <span style="font-size:13px;font-weight:600;color:var(--ok)" id="dzSummary">0 files ready to upload</span>
            <span style="font-size:12px;color:var(--mut)">Click or drop more files to add</span>
          </div>
          <div id="dropFileList" class="dz-list"></div>
        </div>
        <input id="fileInput" type="file" multiple style="display:none">
      </div>
      <div class="row">
        <button id="upBtn" onclick="uploadQueued()" disabled>Upload (0)</button>
        <button id="clrBtn" class="sec" onclick="clearQueue()" disabled>Clear Queue</button>
        <button class="sec" onclick="loadList()">Refresh List</button>
        <span id="upStatus" style="font-size:13px;color:var(--mut)"></span>
      </div>
      <div class="bar" style="margin-top:10px"><div id="upBar"></div></div>
      <div id="log"></div>
    </div>

    <div class="card">
      <h1 style="font-size:16px;margin-bottom:10px"><span>Files in Flash (<span id="fCount">0</span>)</span></h1>
      <table>
        <thead><tr><th>Path</th><th>Size</th><th style="text-align:right">Action</th></tr></thead>
        <tbody id="fBody"><tr><td colspan="3" style="color:var(--mut)">Loading...</td></tr></tbody>
      </table>
    </div>
  </div>
</div>
<script>
let authToken = '';
let queued = [];

const authCard = document.getElementById('authCard');
const authMsg = document.getElementById('authMsg');
const loginBtn = document.getElementById('loginBtn');
const uploaderApp = document.getElementById('uploaderApp');

const dropZone = document.getElementById('dropZone');
const dzEmpty = document.getElementById('dzEmpty');
const dzFilled = document.getElementById('dzFilled');
const dzSummary = document.getElementById('dzSummary');
const dropFileList = document.getElementById('dropFileList');
const fileInput = document.getElementById('fileInput');
const upBtn = document.getElementById('upBtn');
const clrBtn = document.getElementById('clrBtn');
const upStatus = document.getElementById('upStatus');
const upBar = document.getElementById('upBar');
const logEl = document.getElementById('log');

function escHtml(s){
  return String(s).replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
}
function fmtBytes(b){
  if(b >= 1048576) return (b/1048576).toFixed(2)+' MB';
  if(b >= 1024) return (b/1024).toFixed(1)+' KB';
  return b+' B';
}
function showAuthAlert(type, msg){
  authMsg.className = 'alert ' + type;
  authMsg.textContent = msg;
  authMsg.classList.remove('hidden');
}
function authHeaders(){
  return authToken ? { 'X-Upload-Token': authToken } : {};
}
function lockUiToAuth(msg){
  authToken = '';
  uploaderApp.classList.add('hidden');
  authCard.classList.remove('hidden');
  if(msg) showAuthAlert('err', msg);
}
function addLog(msg){
  logEl.style.display='block';
  logEl.textContent += msg + '\n';
  logEl.scrollTop = logEl.scrollHeight;
}

function renderDropZone(){
  upBtn.textContent = 'Upload (' + queued.length + ')';
  upBtn.disabled = queued.length === 0;
  clrBtn.disabled = queued.length === 0;
  if(!queued.length){
    dropZone.classList.remove('has-files');
    dzEmpty.classList.remove('hidden');
    dzFilled.classList.add('hidden');
    dropFileList.innerHTML = '';
    return;
  }
  const totalBytes = queued.reduce((s, f) => s + f.size, 0);
  dropZone.classList.add('has-files');
  dzEmpty.classList.add('hidden');
  dzFilled.classList.remove('hidden');
  dzSummary.textContent = queued.length + ' file' + (queued.length > 1 ? 's' : '') + ' ready (' + fmtBytes(totalBytes) + ')';
  dropFileList.innerHTML = queued.map((f, idx) =>
    '<div class="dz-item" onclick="event.stopPropagation()">' +
      '<span class="dz-name">' + escHtml(f.name) + '</span>' +
      '<span class="dz-meta"><span class="dz-sz">' + fmtBytes(f.size) + '</span>' +
      '<button type="button" class="dz-rm" title="Remove" onclick="removeQueued(' + idx + ',event)">&times;</button></span>' +
    '</div>'
  ).join('');
}
function addFilesToQueue(fileList){
  const incoming = Array.from(fileList || []);
  for(const f of incoming){
    const existingIdx = queued.findIndex(x => x.name === f.name);
    if(existingIdx >= 0) queued[existingIdx] = f;
    else queued.push(f);
  }
  fileInput.value = '';
  renderDropZone();
}
function removeQueued(idx, ev){
  if(ev) ev.stopPropagation();
  queued.splice(idx, 1);
  renderDropZone();
}
function clearQueue(){
  queued = [];
  fileInput.value = '';
  renderDropZone();
}

fileInput.addEventListener('change', e => addFilesToQueue(e.target.files));
dropZone.addEventListener('dragover', e => { e.preventDefault(); dropZone.classList.add('over'); });
dropZone.addEventListener('dragleave', () => dropZone.classList.remove('over'));
dropZone.addEventListener('drop', e => {
  e.preventDefault();
  dropZone.classList.remove('over');
  addFilesToQueue(e.dataTransfer.files);
});

async function checkAuthStatus(){
  try{
    const r = await fetch('/api/upload-auth/status', { cache:'no-store' });
    const d = await r.json();
    if(d.locked){
      loginBtn.disabled = true;
      showAuthAlert('err', 'LOCKED: Maximum 3 failed attempts reached. A fresh hardware restart of the ESP32 is required.');
    } else {
      loginBtn.disabled = false;
      if(d.failedAttempts > 0){
        showAuthAlert('warn', 'Failed attempts: ' + d.failedAttempts + '/3. Remaining: ' + d.remainingAttempts);
      }
    }
  }catch(e){}
}

async function doLogin(ev){
  ev.preventDefault();
  const username = document.getElementById('uName').value.trim();
  const password = document.getElementById('uPass').value;
  loginBtn.disabled = true;
  try{
    const r = await fetch('/api/upload-auth/login', {
      method:'POST',
      headers:{'Content-Type':'application/json'},
      body: JSON.stringify({ username, password })
    });
    const d = await r.json();
    if(r.ok && d.ok && d.token){
      authToken = d.token;
      document.getElementById('uPass').value = '';
      authMsg.classList.add('hidden');
      authCard.classList.add('hidden');
      uploaderApp.classList.remove('hidden');
      await loadList();
      return;
    }
    if(d.locked){
      loginBtn.disabled = true;
      showAuthAlert('err', d.error || 'LOCKED after 3 failed attempts. Fresh hardware restart required.');
    } else {
      loginBtn.disabled = false;
      showAuthAlert('err', (d.error || 'Invalid credentials') + ' (' + d.remainingAttempts + ' attempt(s) left)');
    }
  }catch(e){
    loginBtn.disabled = false;
    showAuthAlert('err', 'Connection error: ' + e.message);
  }
}

async function doLogout(){
  try{ await fetch('/api/upload-auth/logout', { method:'POST', headers: authHeaders() }); }catch(e){}
  clearQueue();
  lockUiToAuth('');
  showAuthAlert('ok', 'Logged out securely.');
}

async function uploadQueued(){
  if(!queued.length || !authToken) return;
  upBtn.disabled = true;
  clrBtn.disabled = true;
  logEl.textContent = '';
  let okCount = 0;
  for(let i=0;i<queued.length;i++){
    const f = queued[i];
    upStatus.textContent = 'Uploading ' + (i+1) + '/' + queued.length + ': ' + f.name;
    upBar.style.width = Math.round((i / queued.length) * 100) + '%';
    const fd = new FormData();
    fd.append('file', f, f.name);
    try{
      const r = await fetch('/api/fs/upload', { method:'POST', headers: authHeaders(), body:fd });
      if(r.status === 401){ lockUiToAuth('Session expired. Please login again.'); return; }
      const j = await r.json();
      if(r.ok && j.ok){
        okCount++;
        addLog('[OK] ' + j.path + ' (' + fmtBytes(j.bytes) + ')');
      } else {
        addLog('[ERR] ' + f.name + ': ' + (j.error || r.status));
      }
    }catch(err){
      addLog('[ERR] ' + f.name + ': ' + err.message);
    }
  }
  upBar.style.width = '100%';
  upStatus.textContent = 'Done: ' + okCount + '/' + queued.length + ' uploaded.';
  clearQueue();
  await loadList();
}

async function delFile(path){
  if(!confirm('Delete ' + path + '?')) return;
  const r = await fetch('/api/fs/delete?path=' + encodeURIComponent(path), { method:'POST', headers: authHeaders() });
  if(r.status === 401){ lockUiToAuth('Session expired. Please login again.'); return; }
  if(r.ok) await loadList();
}

async function rebootDevice(){
  if(!confirm('Reboot device now?')) return;
  const r = await fetch('/api/fs/reboot', { method:'POST', headers: authHeaders() });
  if(r.status === 401){ lockUiToAuth('Session expired. Please login again.'); return; }
  upStatus.textContent = 'Rebooting...';
}

async function loadList(){
  try{
    const r = await fetch('/api/fs/list', { cache:'no-store', headers: authHeaders() });
    if(r.status === 401){ lockUiToAuth('Session expired. Please login again.'); return; }
    const d = await r.json();
    document.getElementById('stBoard').textContent = d.board + ' / ' + d.fsType;
    document.getElementById('stUsed').textContent = fmtBytes(d.usedBytes) + ' / ' + fmtBytes(d.totalBytes);
    document.getElementById('stFree').textContent = fmtBytes(d.freeBytes);
    document.getElementById('stHeap').textContent = fmtBytes(d.freeHeap);
    const pct = d.totalBytes ? Math.min(100, (d.usedBytes / d.totalBytes) * 100) : 0;
    document.getElementById('stBar').style.width = pct.toFixed(1) + '%';
    document.getElementById('fCount').textContent = d.files.length;
    const tb = document.getElementById('fBody');
    if(!d.files.length){
      tb.innerHTML = '<tr><td colspan="3" style="color:var(--mut)">No files in flash yet. Upload your data/ files above.</td></tr>';
      return;
    }
    d.files.sort((a,b)=>a.name.localeCompare(b.name));
    tb.innerHTML = d.files.map(f =>
      '<tr><td>' + escHtml(f.name) + '</td><td class="sz">' + fmtBytes(f.size) +
      '</td><td class="act"><button class="del" onclick="delFile(\'' + f.name.replace(/\\/g,'\\\\').replace(/'/g,"\\'") + '\')">Delete</button></td></tr>'
    ).join('');
  }catch(e){
    document.getElementById('fBody').innerHTML = '<tr><td colspan="3" style="color:var(--err)">Failed to read flash list</td></tr>';
  }
}

checkAuthStatus();
</script>
</body>
</html>)rawliteral";

void WebLog(const String &msg) {
  String cleanMsg = msg;
  cleanMsg.trim();
  if (cleanMsg.length() == 0)
    return;

  cleanMsg += "\n";
  Serial.print(cleanMsg);

  // SAFETY GUARD: Check Free Heap, Max Contiguous Block, AND WebSocket Queue space!
  if (xPortGetCoreID() == 1 &&
      wsTerminal.count() > 0 &&
      ESP.getFreeHeap() > 25000 &&
      ESP.getMaxAllocHeap() > 15000 &&
      wsTerminal.availableForWriteAll()) {
    wsTerminal.textAll(cleanMsg);
  }
}

void WebLogf(const char *format, ...) {
  char loc_buf[256];
  char *temp = loc_buf;
  va_list arg;
  va_list copy;
  va_start(arg, format);
  va_copy(copy, arg);
  int len = vsnprintf(temp, sizeof(loc_buf), format, copy);
  va_end(copy);

  if (len < 0) {
    va_end(arg);
    return;
  }
  if (len >= sizeof(loc_buf)) {
    temp = (char *)malloc(len + 1);
    if (temp == NULL) {
      va_end(arg);
      return;
    }
    vsnprintf(temp, len + 1, format, arg);
  }
  va_end(arg);

  // 4. Pass the formatted string directly to our new WebLog
  // so it gets automatically cleaned of spaces/newlines!
  WebLog(String(temp));

  if (temp != loc_buf) {
    free(temp);
  }
}

// ==========================================
// STATUS LED TICKER (NON-BLOCKING)
// ==========================================
#define STATUS_LED_PIN 2

Ticker blinkTicker;
volatile int blinkCounter = 0;
volatile bool currentLedState = false;
volatile bool detachBlinkReq = false;

void IRAM_ATTR ledToggleISR() {
  if (blinkCounter == 0) {
    return; // Waiting for loop() to detach safely
  }

  currentLedState = !currentLedState;
  digitalWrite(STATUS_LED_PIN, currentLedState);

  if (blinkCounter > 0) {
    blinkCounter--;
    if (blinkCounter == 0) {
      currentLedState = false;
      digitalWrite(STATUS_LED_PIN, LOW);
      detachBlinkReq = true; // Signal loop() to detach
    }
  }
}

void triggerStatusBlink(int blinks, float intervalSec) {
  blinkTicker.detach();
  detachBlinkReq = false;
  if (blinks > 0) {
    blinkCounter = blinks * 2;
  } else {
    blinkCounter = -1;
  }

  currentLedState = true;
  digitalWrite(STATUS_LED_PIN, HIGH);
  if (blinkCounter > 0)
    blinkCounter--;

  blinkTicker.attach(intervalSec, ledToggleISR);
}

void stopStatusBlink() {
  blinkTicker.detach();
  detachBlinkReq = false;
  currentLedState = false;
  digitalWrite(STATUS_LED_PIN, LOW);
  blinkCounter = 0;
}

// ==========================================
// BUZZER CONFIG & VARIABLES
// ==========================================
#define BUZZER_PIN 26 // Connect Active Buzzer + to GPIO 26

bool hourlyChimeEnabled = false;
unsigned long buzzerStartTime = 0;
bool isBuzzerOn = false;

// Double beep variables for config saving
bool doubleBeeping = false;
uint8_t beepCount = 0;
unsigned long lastBeepToggle = 0;

// ==========================================
// MODE TOGGLE & BOOT BUTTON
// ==========================================
#define BOOT_BUTTON_PIN 0 // Default BOOT button on ESP32
Preferences preferences;
bool isOfflineMode = false;
bool bootButtonPressed = false;
unsigned long bootButtonPressTime = 0;

// ==========================================
// MUSIC SYNC CONFIGURATION & FFT STATE
// ==========================================
struct MusicSyncConfig {
  bool enabled = false;
  char zone[32] = "Zone 1";
  int startCol = 0;
  int endCol = 39;
  char animation[32] = "VU Spectrum Bar";
  int sensitivity = 20;
  char peakDecay[16] = "Smooth";
  uint8_t brightness = 7;
  bool autoBrightness = true;
  int fftSamples = 256;
  int samplingFreq = 16000;
  int startFreq = 500;
  int endFreq = 7000;
};

MusicSyncConfig musicSync;
bool isMusicSyncActive = false;

float vReal[MAX_SUPPORTED_FFT];
float vImag[MAX_SUPPORTED_FFT];
ArduinoFFT<float> *FFT = nullptr;

float smoothVol = 0.0f;
float peakPos = 0.0f;
unsigned long lastPeakDropTime = 0;
float bouncePos = 0.0f;
float bounceVel = 0.0f;
float waveHistory[MAX_SUPPORTED_DEVICES * 8] = {0};
float bandPeaks[MAX_SUPPORTED_DEVICES * 8] = {0};
unsigned long lastBandDropTime = 0;

// ==========================================
// SPRITE DATA (PACMAN ANIMATION)
// ==========================================
const uint8_t W_PMAN1 = 8;
const uint8_t F_PMAN1 = 6;
const uint8_t PROGMEM pacman1[F_PMAN1 * W_PMAN1] = // Entry (Facing Right)
    {
        0x00, 0x81, 0xc3, 0xe7, 0xff, 0x7e, 0x7e, 0x3c,
        0x00, 0x42, 0xe7, 0xe7, 0xff, 0xff, 0x7e, 0x3c,
        0x24, 0x66, 0xe7, 0xff, 0xff, 0xff, 0x7e, 0x3c,
        0x3c, 0x7e, 0xff, 0xff, 0xff, 0xff, 0x7e, 0x3c,
        0x24, 0x66, 0xe7, 0xff, 0xff, 0xff, 0x7e, 0x3c,
        0x00, 0x42, 0xe7, 0xe7, 0xff, 0xff, 0x7e, 0x3c};

const uint8_t W_PMAN2 = 8;
const uint8_t F_PMAN2 = 6;
const uint8_t PROGMEM pacman2[F_PMAN2 * W_PMAN2] = // Exit (Facing Left)
    {
        0x3c, 0x7e, 0x7e, 0xff, 0xe7, 0xc3, 0x81, 0x00,
        0x3c, 0x7e, 0xff, 0xff, 0xe7, 0xe7, 0x42, 0x00,
        0x3c, 0x7e, 0xff, 0xff, 0xff, 0xe7, 0x66, 0x24,
        0x3c, 0x7e, 0xff, 0xff, 0xff, 0xff, 0x7e, 0x3c,
        0x3c, 0x7e, 0xff, 0xff, 0xff, 0xe7, 0x66, 0x24,
        0x3c, 0x7e, 0xff, 0xff, 0xe7, 0xe7, 0x42, 0x00};

// ==========================================
// 8x6 BOLD BITMAP FONT TABLE (ASCII 32-126)
// ==========================================
const uint8_t PROGMEM FONT_8x6_RAW[95][8] = {
    /* 32   */ {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
    /* 33 ! */ {0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x00, 0x18},
    /* 34 " */ {0x6c, 0x6c, 0x24, 0x00, 0x00, 0x00, 0x00, 0x00},
    /* 35 # */ {0x24, 0x24, 0x7e, 0x24, 0x24, 0x7e, 0x24, 0x24},
    /* 36 $ */ {0x18, 0x3c, 0x7a, 0x3c, 0x5e, 0x7c, 0x38, 0x18},
    /* 37 % */ {0x00, 0x62, 0x66, 0x0c, 0x18, 0x30, 0x66, 0x06},
    /* 38 & */ {0x18, 0x24, 0x24, 0x18, 0x30, 0x6a, 0x64, 0x3a},
    /* 39 ' */ {0x18, 0x18, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00},
    /* 40 ( */ {0x0c, 0x18, 0x30, 0x30, 0x30, 0x30, 0x18, 0x0c},
    /* 41 ) */ {0x30, 0x18, 0x0c, 0x0c, 0x0c, 0x0c, 0x18, 0x30},
    /* 42 * */ {0x00, 0x18, 0x5a, 0x3c, 0x3c, 0x5a, 0x18, 0x00},
    /* 43 + */ {0x00, 0x18, 0x18, 0x7e, 0x7e, 0x18, 0x18, 0x00},
    /* 44 , */ {0x00, 0x00, 0x00, 0x00, 0x60, 0x60, 0x20, 0x40},
    /* 45 - */ {0x00, 0x00, 0x00, 0x3C, 0x3C, 0x00, 0x00, 0x00},
    /* 46 . */ {0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x00},
    /* 47 / */ {0x00, 0x02, 0x06, 0x0c, 0x18, 0x30, 0x60, 0x00},
    /* 48 0 */ {0x3c, 0x66, 0x66, 0x6e, 0x76, 0x66, 0x66, 0x3c},
    /* 49 1 */ {0x18, 0x38, 0x18, 0x18, 0x18, 0x18, 0x18, 0x3c},
    /* 50 2 */ {0x3c, 0x66, 0x46, 0x0c, 0x18, 0x30, 0x60, 0x7e},
    /* 51 3 */ {0x3c, 0x46, 0x06, 0x1c, 0x06, 0x06, 0x46, 0x3c},
    /* 52 4 */ {0x0c, 0x18, 0x30, 0x62, 0x66, 0x7e, 0x06, 0x06},
    /* 53 5 */ {0x7e, 0x60, 0x60, 0x7c, 0x06, 0x06, 0x46, 0x3c},
    /* 54 6 */ {0x3c, 0x60, 0x60, 0x7c, 0x66, 0x66, 0x66, 0x3c},
    /* 55 7 */ {0x7e, 0x06, 0x06, 0x0c, 0x18, 0x30, 0x30, 0x30},
    /* 56 8 */ {0x3c, 0x66, 0x66, 0x3c, 0x66, 0x66, 0x66, 0x3c},
    /* 57 9 */ {0x3c, 0x66, 0x66, 0x66, 0x3e, 0x06, 0x06, 0x3c},
    /* 58 : */ {0x00, 0x18, 0x18, 0x00, 0x00, 0x18, 0x18, 0x00},
    /* 59 ; */ {0x00, 0x18, 0x18, 0x00, 0x18, 0x18, 0x08, 0x10},
    /* 60 < */ {0x00, 0x18, 0x30, 0x60, 0x60, 0x30, 0x18, 0x00},
    /* 61 = */ {0x00, 0x00, 0x7e, 0x7e, 0x00, 0x7e, 0x7e, 0x00},
    /* 62 > */ {0x00, 0x18, 0x0c, 0x06, 0x06, 0x0c, 0x18, 0x00},
    /* 63 ? */ {0x3c, 0x66, 0x66, 0x06, 0x0c, 0x18, 0x00, 0x18},
    /* 64 @ */ {0x1c, 0x3e, 0x22, 0x02, 0x3a, 0x2a, 0x3e, 0x1c},
    /* 65 A */ {0x3c, 0x66, 0x66, 0x66, 0x7e, 0x66, 0x66, 0x66},
    /* 66 B */ {0x7c, 0x66, 0x66, 0x7c, 0x66, 0x66, 0x66, 0x7c},
    /* 67 C */ {0x3c, 0x66, 0x60, 0x60, 0x60, 0x60, 0x66, 0x3c},
    /* 68 D */ {0x7c, 0x66, 0x66, 0x66, 0x66, 0x66, 0x66, 0x7c},
    /* 69 E */ {0x7e, 0x60, 0x60, 0x7c, 0x60, 0x60, 0x60, 0x7e},
    /* 70 F */ {0x7e, 0x60, 0x60, 0x7c, 0x60, 0x60, 0x60, 0x60},
    /* 71 G */ {0x3e, 0x66, 0x60, 0x60, 0x6e, 0x66, 0x66, 0x3e},
    /* 72 H */ {0x66, 0x66, 0x66, 0x7e, 0x66, 0x66, 0x66, 0x66},
    /* 73 I */ {0x3c, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x3c},
    /* 74 J */ {0x1e, 0x0c, 0x0c, 0x0c, 0x0c, 0x0c, 0x6c, 0x38},
    /* 75 K */ {0x66, 0x66, 0x6c, 0x78, 0x78, 0x6c, 0x66, 0x66},
    /* 76 L */ {0x60, 0x60, 0x60, 0x60, 0x60, 0x60, 0x7e, 0x7e},
    /* 77 M */ {0x42, 0x66, 0x7e, 0x66, 0x66, 0x66, 0x66, 0x66},
    /* 78 N */ {0x66, 0x66, 0x76, 0x76, 0x6e, 0x6e, 0x66, 0x66},
    /* 79 O */ {0x3c, 0x66, 0x66, 0x66, 0x66, 0x66, 0x66, 0x3c},
    /* 80 P */ {0x7c, 0x66, 0x66, 0x66, 0x7c, 0x60, 0x60, 0x60},
    /* 81 Q */ {0x3c, 0x66, 0x66, 0x66, 0x66, 0x6a, 0x64, 0x3a},
    /* 82 R */ {0x7c, 0x66, 0x66, 0x66, 0x7c, 0x6c, 0x66, 0x66},
    /* 83 S */ {0x3c, 0x66, 0x60, 0x7c, 0x3e, 0x06, 0x66, 0x3c},
    /* 84 T */ {0x7e, 0x7e, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18},
    /* 85 U */ {0x66, 0x66, 0x66, 0x66, 0x66, 0x66, 0x66, 0x3c},
    /* 86 V */ {0x66, 0x66, 0x66, 0x66, 0x66, 0x66, 0x3c, 0x18},
    /* 87 W */ {0x66, 0x66, 0x66, 0x66, 0x66, 0x7e, 0x66, 0x42},
    /* 88 X */ {0x66, 0x66, 0x3c, 0x18, 0x18, 0x3c, 0x66, 0x66},
    /* 89 Y */ {0x66, 0x66, 0x66, 0x66, 0x3c, 0x18, 0x18, 0x18},
    /* 90 Z */ {0x7e, 0x7e, 0x06, 0x0c, 0x18, 0x30, 0x7e, 0x7e},
    /* 91 [ */ {0x38, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x38},
    /* 92 \ */ {0x00, 0x40, 0x60, 0x30, 0x18, 0x0c, 0x06, 0x00},
    /* 93 ] */ {0x38, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x38},
    /* 94 ^ */ {0x18, 0x24, 0x66, 0x00, 0x00, 0x00, 0x00, 0x00},
    /* 95 _ */ {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7e, 0x7e},
    /* 96 ` */ {0x60, 0x30, 0x18, 0x00, 0x00, 0x00, 0x00, 0x00},
    /* 97 a */ {0x00, 0x00, 0x3c, 0x06, 0x3e, 0x66, 0x66, 0x3e},
    /* 98 b */ {0x60, 0x60, 0x7c, 0x66, 0x66, 0x66, 0x66, 0x7c},
    /* 99 c */ {0x00, 0x00, 0x3e, 0x60, 0x60, 0x60, 0x60, 0x3e},
    /* 100 d */ {0x06, 0x06, 0x3e, 0x66, 0x66, 0x66, 0x66, 0x3e},
    /* 101 e */ {0x00, 0x00, 0x3c, 0x66, 0x7e, 0x60, 0x60, 0x3c},
    /* 102 f */ {0x0c, 0x18, 0x18, 0x18, 0x3c, 0x18, 0x18, 0x18},
    /* 103 g */ {0x00, 0x00, 0x3e, 0x66, 0x66, 0x3e, 0x06, 0x3c},
    /* 104 h */ {0x60, 0x60, 0x78, 0x6c, 0x6c, 0x6c, 0x6c, 0x6c},
    /* 105 i */ {0x18, 0x00, 0x3c, 0x18, 0x18, 0x18, 0x18, 0x3c},
    /* 106 j */ {0x0c, 0x00, 0x0c, 0x0c, 0x0c, 0x0c, 0x6c, 0x38},
    /* 107 k */ {0x60, 0x60, 0x66, 0x6e, 0x78, 0x6c, 0x66, 0x66},
    /* 108 l */ {0x38, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x3C},
    /* 109 m */ {0x00, 0x00, 0x74, 0x6a, 0x6a, 0x6a, 0x6a, 0x6a},
    /* 110 n */ {0x00, 0x00, 0x78, 0x6c, 0x6c, 0x6c, 0x6c, 0x6c},
    /* 111 o */ {0x00, 0x00, 0x3c, 0x66, 0x66, 0x66, 0x66, 0x3c},
    /* 112 p */ {0x00, 0x00, 0x7c, 0x66, 0x66, 0x7c, 0x60, 0x60},
    /* 113 q */ {0x00, 0x00, 0x3e, 0x66, 0x66, 0x3e, 0x06, 0x06},
    /* 114 r */ {0x00, 0x00, 0x66, 0x6e, 0x70, 0x60, 0x60, 0x60},
    /* 115 s */ {0x00, 0x00, 0x3c, 0x60, 0x7c, 0x3e, 0x06, 0x7c},
    /* 116 t */ {0x18, 0x18, 0x3c, 0x18, 0x18, 0x18, 0x18, 0x0c},
    /* 117 u */ {0x00, 0x00, 0x66, 0x66, 0x66, 0x66, 0x66, 0x3c},
    /* 118 v */ {0x00, 0x00, 0x6c, 0x6c, 0x6c, 0x6c, 0x38, 0x10},
    /* 119 w */ {0x00, 0x00, 0x62, 0x62, 0x6a, 0x6a, 0x6a, 0x34},
    /* 120 x */ {0x00, 0x00, 0x66, 0x3c, 0x18, 0x18, 0x3c, 0x66},
    /* 121 y */ {0x00, 0x00, 0x66, 0x66, 0x66, 0x3e, 0x06, 0x3c},
    /* 122 z */ {0x00, 0x00, 0x7e, 0x64, 0x08, 0x10, 0x26, 0x7e},
    /* 123 { */ {0x0c, 0x18, 0x18, 0x30, 0x18, 0x18, 0x0c, 0x00},
    /* 124 | */ {0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18},
    /* 125 } */ {0x30, 0x18, 0x18, 0x0c, 0x18, 0x18, 0x30, 0x00},
    /* 126 ~ */ {0x00, 0x00, 0x00, 0x32, 0x7e, 0x4c, 0x00, 0x00}};

uint8_t customBoldFont[32 + (96 * 7)];

void buildCustomBoldFont() {
  uint16_t ptr = 0;
  for (uint8_t i = 0; i < 32; i++) {
    customBoldFont[ptr++] = 0;
  }
  for (uint8_t i = 0; i < 95; i++) {
    uint8_t cols[6];
    for (uint8_t col = 0; col < 6; col++) {
      cols[col] = 0;
      for (uint8_t row = 0; row < 8; row++) {
        uint8_t rowByte = pgm_read_byte(&FONT_8x6_RAW[i][row]);
        if ((rowByte >> (6 - col)) & 1) {
          cols[col] |= (1 << row);
        }
      }
    }
    int firstCol = 0;
    while (firstCol < 6 && cols[firstCol] == 0)
      firstCol++;
    int lastCol = 5;
    while (lastCol >= 0 && cols[lastCol] == 0)
      lastCol--;

    if (firstCol > lastCol) {
      customBoldFont[ptr++] = 4;
      customBoldFont[ptr++] = 0x00;
      customBoldFont[ptr++] = 0x00;
      customBoldFont[ptr++] = 0x00;
      customBoldFont[ptr++] = 0x00;
    } else {
      uint8_t width = lastCol - firstCol + 1;
      customBoldFont[ptr++] = width;
      for (int c = firstCol; c <= lastCol; c++) {
        customBoldFont[ptr++] = cols[c];
      }
    }
  }
  customBoldFont[ptr++] = 4;
  customBoldFont[ptr++] = 0x06;
  customBoldFont[ptr++] = 0x09;
  customBoldFont[ptr++] = 0x09;
  customBoldFont[ptr++] = 0x06;
}

// ==========================================
// CUSTOM 5x7 THIN FONT TABLE (ASCII 0-127)
// ==========================================
const uint8_t PROGMEM customThinFont[] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    3, 0x00, 0x00, 0x00,             // 32  ' '
    1, 0x5f,                         // 33  !
    3, 0x03, 0x00, 0x03,             // 34  "
    5, 0x14, 0x7f, 0x14, 0x7f, 0x14, // 35  #
    5, 0x24, 0x2a, 0x7f, 0x2a, 0x12, // 36  $
    5, 0x23, 0x13, 0x08, 0x64, 0x62, // 37  %
    5, 0x36, 0x49, 0x55, 0x22, 0x50, // 38  &
    1, 0x03,                         // 39  '
    2, 0x3e, 0x41,                   // 40  (
    2, 0x41, 0x3e,                   // 41  )
    5, 0x14, 0x08, 0x3e, 0x08, 0x14, // 42  *
    5, 0x08, 0x08, 0x3e, 0x08, 0x08, // 43  +
    2, 0x50, 0x30,                   // 44  ,
    5, 0x08, 0x08, 0x08, 0x08, 0x08, // 45  -
    1, 0x60,                         // 46  .
    5, 0x20, 0x10, 0x08, 0x04, 0x02, // 47  /
    5, 0x3e, 0x51, 0x49, 0x45, 0x3e, // 48  0
    3, 0x42, 0x7f, 0x40,             // 49  1
    5, 0x42, 0x61, 0x51, 0x49, 0x46, // 50  2
    5, 0x21, 0x41, 0x45, 0x4b, 0x31, // 51  3
    5, 0x18, 0x14, 0x12, 0x7f, 0x10, // 52  4
    5, 0x27, 0x45, 0x45, 0x45, 0x39, // 53  5
    5, 0x3c, 0x4a, 0x49, 0x49, 0x30, // 54  6
    5, 0x01, 0x71, 0x09, 0x05, 0x03, // 55  7
    5, 0x36, 0x49, 0x49, 0x49, 0x36, // 56  8
    5, 0x06, 0x49, 0x49, 0x29, 0x1e, // 57  9
    1, 0x36,                         // 58  :
    1, 0x56,                         // 59  ;
    4, 0x08, 0x14, 0x22, 0x41,       // 60  <
    5, 0x14, 0x14, 0x14, 0x14, 0x14, // 61  =
    4, 0x41, 0x22, 0x14, 0x08,       // 62  >
    5, 0x02, 0x01, 0x51, 0x09, 0x06, // 63  ?
    5, 0x32, 0x49, 0x79, 0x41, 0x3e, // 64  @
    5, 0x7e, 0x11, 0x11, 0x11, 0x7e, // 65  A
    5, 0x7f, 0x49, 0x49, 0x49, 0x36, // 66  B
    5, 0x3e, 0x41, 0x41, 0x41, 0x22, // 67  C
    5, 0x7f, 0x41, 0x41, 0x22, 0x1c, // 68  D
    5, 0x7f, 0x49, 0x49, 0x49, 0x41, // 69  E
    5, 0x7f, 0x09, 0x09, 0x09, 0x01, // 70  F
    5, 0x3e, 0x41, 0x49, 0x49, 0x7a, // 71  G
    5, 0x7f, 0x08, 0x08, 0x08, 0x7f, // 72  H
    3, 0x41, 0x7f, 0x41,             // 73  I
    5, 0x20, 0x40, 0x41, 0x3f, 0x01, // 74  J
    5, 0x7f, 0x08, 0x14, 0x22, 0x41, // 75  K
    5, 0x7f, 0x40, 0x40, 0x40, 0x40, // 76  L
    5, 0x7f, 0x02, 0x0c, 0x02, 0x7f, // 77  M
    5, 0x7f, 0x04, 0x08, 0x10, 0x7f, // 78  N
    5, 0x3e, 0x41, 0x41, 0x41, 0x3e, // 79  O
    5, 0x7f, 0x09, 0x09, 0x09, 0x06, // 80  P
    5, 0x3e, 0x41, 0x51, 0x21, 0x5e, // 81  Q
    5, 0x7f, 0x09, 0x19, 0x29, 0x46, // 82  R
    5, 0x26, 0x49, 0x49, 0x49, 0x32, // 83  S
    5, 0x03, 0x01, 0x7f, 0x01, 0x03, // 84  T
    5, 0x3f, 0x40, 0x40, 0x40, 0x3f, // 85  U
    5, 0x1f, 0x20, 0x40, 0x20, 0x1f, // 86  V
    5, 0x7f, 0x20, 0x18, 0x20, 0x7f, // 87  W
    5, 0x63, 0x14, 0x08, 0x14, 0x63, // 88  X
    5, 0x07, 0x08, 0x70, 0x08, 0x07, // 89  Y
    5, 0x61, 0x51, 0x49, 0x45, 0x43, // 90  Z
    3, 0x7f, 0x41, 0x41,             // 91  [
    5, 0x02, 0x04, 0x08, 0x10, 0x20, // 92  '\\'
    3, 0x41, 0x41, 0x7f,             // 93  ]
    5, 0x04, 0x02, 0x01, 0x02, 0x04, // 94  ^
    5, 0x40, 0x40, 0x40, 0x40, 0x40, // 95  _
    2, 0x01, 0x02,                   // 96  `
    5, 0x20, 0x54, 0x54, 0x54, 0x78, // 97  a
    5, 0x7f, 0x48, 0x44, 0x44, 0x38, // 98  b
    4, 0x38, 0x44, 0x44, 0x44,       // 99  c
    5, 0x38, 0x44, 0x44, 0x48, 0x7f, // 100 d
    5, 0x38, 0x54, 0x54, 0x54, 0x18, // 101 e
    4, 0x08, 0x7e, 0x09, 0x01,       // 102 f
    5, 0x18, 0xa4, 0xa4, 0xa4, 0x7c, // 103 g
    5, 0x7f, 0x08, 0x04, 0x04, 0x78, // 104 h
    3, 0x44, 0x7d, 0x40,             // 105 i
    4, 0x20, 0x40, 0x44, 0x3d,       // 106 j
    4, 0x7f, 0x10, 0x28, 0x44,       // 107 k
    3, 0x41, 0x7f, 0x40,             // 108 l
    5, 0x7c, 0x04, 0x18, 0x04, 0x78, // 109 m
    5, 0x7c, 0x08, 0x04, 0x04, 0x78, // 110 n
    5, 0x38, 0x44, 0x44, 0x44, 0x38, // 111 o
    5, 0xfc, 0x24, 0x24, 0x24, 0x18, // 112 p
    5, 0x18, 0x24, 0x24, 0x24, 0xfc, // 113 q
    5, 0x7c, 0x08, 0x04, 0x04, 0x08, // 114 r
    5, 0x48, 0x54, 0x54, 0x54, 0x20, // 115 s
    4, 0x04, 0x3f, 0x44, 0x40,       // 116 t
    5, 0x3c, 0x40, 0x40, 0x20, 0x7c, // 117 u
    5, 0x1c, 0x20, 0x40, 0x20, 0x1c, // 118 v
    5, 0x3c, 0x40, 0x30, 0x40, 0x3c, // 119 w
    5, 0x44, 0x28, 0x10, 0x28, 0x44, // 120 x
    5, 0x0c, 0x50, 0x50, 0x50, 0x3c, // 121 y
    5, 0x44, 0x64, 0x54, 0x4c, 0x44, // 122 z
    3, 0x08, 0x36, 0x41,             // 123 {
    1, 0x7f,                         // 124 |
    3, 0x41, 0x36, 0x08,             // 125 }
    5, 0x08, 0x04, 0x08, 0x10, 0x08, // 126 ~
    4, 0x06, 0x09, 0x09, 0x06        // 127 °
};

// ==========================================
// SCENE & ZONE CONFIGURATION STRUCTURES
// ==========================================
struct SceneConfig {
  char name[32] = "";
  char zoneName[32] = "";
  int startCol = 0;
  int endCol = 39;
  String rawMessage = "";
  String activeMessage = "";
  bool isCustom = false;
  bool isBold = false;
  textPosition_t align = PA_CENTER;
  textEffect_t inEffect = PA_SCROLL_LEFT;
  textEffect_t outEffect = PA_SCROLL_LEFT;
  uint16_t speed = 35;
  uint16_t pause = 0;      // endDelayMs
  uint16_t startDelay = 0; // startDelayMs
  uint8_t brightness = 7;
  bool autoBrightness = true;
  int repeat = -1;
};

enum ZoneAnimState {
  ZSTATE_START_DELAY,
  ZSTATE_PLAYING,
  ZSTATE_FINISHED
};

struct ZoneConfig {
  bool inUse = false;
  char name[32] = "";
  char playlistName[32] = "";
  uint8_t startDev = 0;
  uint8_t endDev = 0;

  uint8_t sceneList[MAX_SCENES];
  uint8_t sceneCount = 0;
  uint8_t currentSceneIdx = 0; // Index in sceneList

  int activePlaylistIdx = -1; // <-- NEW: tracks currently running scheduled playlist
  int playlistRepeat = 1;
  int playlistLoopCounter = 0;

  int loopCounter = 0;
  ZoneAnimState state = ZSTATE_PLAYING;
  unsigned long stateStartTime = 0;
};

struct PlaylistSchedule {
  bool enabled = false;
  uint8_t dateMode = 0;  // 0=everyday, 1=before, 2=after, 3=range
  int32_t startDate = 0; // YYYYMMDD
  int32_t endDate = 0;   // YYYYMMDD
  bool useTime = false;
  int16_t startMin = 0; // 0..1439
  int16_t endMin = 0;   // 0..1439
};

struct PlaylistConfig {
  bool enabled = false;
  char name[32] = "";
  char zoneName[32] = "";
  int repeat = -1;
  uint8_t sceneList[MAX_SCENES];
  uint8_t sceneCount = 0;
  PlaylistSchedule schedule;
};

// Changed to pointers to save ~65KB of static DRAM!
SceneConfig *scenes = nullptr;
uint8_t totalScenes = 0;

ZoneConfig *zones = nullptr;
uint8_t activeZoneCount = 0;

PlaylistConfig *playlists = nullptr;
uint8_t totalPlaylists = 0;

// ==========================================
// STRING & TEMPLATE PARSING UTILITIES
// ==========================================
textEffect_t parseEffect(const char *str) {
  if (strcmp(str, "PA_NO_EFFECT") == 0)
    return PA_NO_EFFECT;
  if (strcmp(str, "PA_PRINT") == 0)
    return PA_PRINT;
  if (strcmp(str, "PA_SCROLL_LEFT") == 0)
    return PA_SCROLL_LEFT;
  if (strcmp(str, "PA_SCROLL_RIGHT") == 0)
    return PA_SCROLL_RIGHT;
  if (strcmp(str, "PA_SCROLL_UP") == 0)
    return PA_SCROLL_UP;
  if (strcmp(str, "PA_SCROLL_DOWN") == 0)
    return PA_SCROLL_DOWN;
  if (strcmp(str, "PA_SCROLL_UP_LEFT") == 0)
    return PA_SCROLL_UP_LEFT;
  if (strcmp(str, "PA_SCROLL_UP_RIGHT") == 0)
    return PA_SCROLL_UP_RIGHT;
  if (strcmp(str, "PA_SCROLL_DOWN_LEFT") == 0)
    return PA_SCROLL_DOWN_LEFT;
  if (strcmp(str, "PA_SCROLL_DOWN_RIGHT") == 0)
    return PA_SCROLL_DOWN_RIGHT;
  if (strcmp(str, "PA_SPRITE") == 0)
    return PA_SPRITE;
  if (strcmp(str, "PA_SLICE") == 0)
    return PA_SLICE;
  if (strcmp(str, "PA_MESH") == 0)
    return PA_MESH;
  if (strcmp(str, "PA_FADE") == 0)
    return PA_FADE;
  if (strcmp(str, "PA_DISSOLVE") == 0)
    return PA_DISSOLVE;
  if (strcmp(str, "PA_BLINDS") == 0)
    return PA_BLINDS;
  if (strcmp(str, "PA_RANDOM") == 0)
    return PA_RANDOM;
  if (strcmp(str, "PA_WIPE") == 0)
    return PA_WIPE;
  if (strcmp(str, "PA_WIPE_CURSOR") == 0)
    return PA_WIPE_CURSOR;
  if (strcmp(str, "PA_OPENING") == 0)
    return PA_OPENING;
  if (strcmp(str, "PA_OPENING_CURSOR") == 0)
    return PA_OPENING_CURSOR;
  if (strcmp(str, "PA_CLOSING") == 0)
    return PA_CLOSING;
  if (strcmp(str, "PA_CLOSING_CURSOR") == 0)
    return PA_CLOSING_CURSOR;
  if (strcmp(str, "PA_SCAN_HORIZ") == 0)
    return PA_SCAN_HORIZ;
  if (strcmp(str, "PA_SCAN_HORIZX") == 0)
    return PA_SCAN_HORIZX;
  if (strcmp(str, "PA_SCAN_VERT") == 0)
    return PA_SCAN_VERT;
  if (strcmp(str, "PA_SCAN_VERTX") == 0)
    return PA_SCAN_VERTX;
  if (strcmp(str, "PA_GROW_UP") == 0)
    return PA_GROW_UP;
  if (strcmp(str, "PA_GROW_DOWN") == 0)
    return PA_GROW_DOWN;
  return PA_SCROLL_LEFT;
}

const char *effectToStr(textEffect_t effect) {
  switch (effect) {
  case PA_NO_EFFECT:
    return "PA_NO_EFFECT";
  case PA_PRINT:
    return "PA_PRINT";
  case PA_SCROLL_LEFT:
    return "PA_SCROLL_LEFT";
  case PA_SCROLL_RIGHT:
    return "PA_SCROLL_RIGHT";
  case PA_SCROLL_UP:
    return "PA_SCROLL_UP";
  case PA_SCROLL_DOWN:
    return "PA_SCROLL_DOWN";
  case PA_SCROLL_UP_LEFT:
    return "PA_SCROLL_UP_LEFT";
  case PA_SCROLL_UP_RIGHT:
    return "PA_SCROLL_UP_RIGHT";
  case PA_SCROLL_DOWN_LEFT:
    return "PA_SCROLL_DOWN_LEFT";
  case PA_SCROLL_DOWN_RIGHT:
    return "PA_SCROLL_DOWN_RIGHT";
  case PA_SPRITE:
    return "PA_SPRITE";
  case PA_SLICE:
    return "PA_SLICE";
  case PA_MESH:
    return "PA_MESH";
  case PA_FADE:
    return "PA_FADE";
  case PA_DISSOLVE:
    return "PA_DISSOLVE";
  case PA_BLINDS:
    return "PA_BLINDS";
  case PA_RANDOM:
    return "PA_RANDOM";
  case PA_WIPE:
    return "PA_WIPE";
  case PA_WIPE_CURSOR:
    return "PA_WIPE_CURSOR";
  case PA_OPENING:
    return "PA_OPENING";
  case PA_OPENING_CURSOR:
    return "PA_OPENING_CURSOR";
  case PA_CLOSING:
    return "PA_CLOSING";
  case PA_CLOSING_CURSOR:
    return "PA_CLOSING_CURSOR";
  case PA_SCAN_HORIZ:
    return "PA_SCAN_HORIZ";
  case PA_SCAN_HORIZX:
    return "PA_SCAN_HORIZX";
  case PA_SCAN_VERT:
    return "PA_SCAN_VERT";
  case PA_SCAN_VERTX:
    return "PA_SCAN_VERTX";
  case PA_GROW_UP:
    return "PA_GROW_UP";
  case PA_GROW_DOWN:
    return "PA_GROW_DOWN";
  default:
    return "UNKNOWN";
  }
}

textPosition_t parseAlign(const char *str) {
  if (strcmp(str, "left") == 0)
    return PA_LEFT;
  if (strcmp(str, "right") == 0)
    return PA_RIGHT;
  return PA_CENTER;
}

String processTemplate(const String &tmpl) {
  time_t now = time(nullptr);
  struct tm t;
  localtime_r(&now, &t);

  static float cachedTemp = 26.0f;
  static float cachedHum = 62.0f;
  static unsigned long lastSensorPoll = 0;

  if (ahtFound && (millis() - lastSensorPoll >= 30000 || lastSensorPoll == 0)) {
    sensors_event_t hEvent, tEvent;
    aht.getEvent(&hEvent, &tEvent);
    cachedTemp = tEvent.temperature;
    cachedHum = hEvent.relative_humidity;
    lastSensorPoll = millis();
  }

  // FIX: Pre-reserve 350 bytes so the 26 .replace() calls below never fragment the heap
  String out;
  out.reserve(350);
  out = tmpl;

  // Silently remove the {HBEEP} tag so it doesn't show on the matrix
  out.replace("{HBEEP}", "");

  char sensorBuf[16];

  // Temperature tags: 2 decimals, 1 decimal, integer ({TEM} & {TEMP})
  snprintf(sensorBuf, sizeof(sensorBuf), "%.2f", cachedTemp);
  out.replace("{TEM2}", sensorBuf);
  snprintf(sensorBuf, sizeof(sensorBuf), "%.1f", cachedTemp);
  out.replace("{TEM1}", sensorBuf);
  snprintf(sensorBuf, sizeof(sensorBuf), "%.0f", cachedTemp);
  out.replace("{TEM}", sensorBuf);
  out.replace("{TEMP}", sensorBuf); // Keeps backward compatibility

  // Humidity tags: 2 decimals, 1 decimal, integer
  snprintf(sensorBuf, sizeof(sensorBuf), "%.2f", cachedHum);
  out.replace("{HUM2}", sensorBuf);
  snprintf(sensorBuf, sizeof(sensorBuf), "%.1f", cachedHum);
  out.replace("{HUM1}", sensorBuf);
  snprintf(sensorBuf, sizeof(sensorBuf), "%.0f", cachedHum);
  out.replace("{HUM}", sensorBuf);

  out.replace("%", "%%");

  out.replace("{HH}", "%H");
  out.replace("{hh}", "%I");
  out.replace("{mm}", "%M");
  out.replace("{ss}", "%S");
  out.replace("{AMPM}", "%p");
  out.replace("{DD}", "%d");
  out.replace("{dd}", "%e");

  // Longest string tags must be replaced first
  out.replace("{MMMM}", "%B");
  out.replace("{MMM}", "%b");
  out.replace("{MM}", "%m");

  out.replace("{YYYY}", "%Y");
  out.replace("{YY}", "%y");

  // Longest string tags must be replaced first
  out.replace("{WWWW}", "%A");
  out.replace("{WWW}", "%a");

  char formatted[350];
  String res;
  res.reserve(350); // FIX: Pre-reserve buffer for final formatted string
  if (strftime(formatted, sizeof(formatted), out.c_str(), &t) > 0) {
    res = formatted;
  } else {
    res = out;
  }

  // Convert 2-byte UTF-8 degree symbol and {DEG} tag to font char 127
  res.replace("\xC2\xB0", "\x7F");
  res.replace("°", "\x7F");
  res.replace("{DEG}", "\x7F");

  return res;
}

// ==========================================
// I2S HARDWARE INITIALIZATION (INMP441)
// ==========================================
// Add a tracker variable above the function
bool i2sInitialized = false;

void initI2S() {
  // 1. Clean up existing driver if we are updating the config or turning it off
  if (i2sInitialized) {
    i2s_driver_uninstall(I2S_PORT);
    i2sInitialized = false;
  }

  // 2. Do not start I2S if music sync is disabled (stops I2C interference)
  if (!musicSync.enabled)
    return;

  const i2s_config_t i2s_config = {
      .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
      .sample_rate = (uint32_t)musicSync.samplingFreq,
      .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
      .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
      .communication_format = i2s_comm_format_t(I2S_COMM_FORMAT_STAND_I2S),
      .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
      .dma_buf_count = 8, // INCREASED from 4 to 8 to prevent audio dropouts
      .dma_buf_len = musicSync.fftSamples,
      .use_apll = false,
      .tx_desc_auto_clear = false,
      .fixed_mclk = 0};

  const i2s_pin_config_t pin_config = {
      .bck_io_num = I2S_SCK,
      .ws_io_num = I2S_WS,
      .data_out_num = I2S_PIN_NO_CHANGE,
      .data_in_num = I2S_SD};

  esp_err_t err = i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  if (err != ESP_OK) {
    WebLogf("[I2S] Driver install failed: 0x%x\n", err);
    return;
  }

  err = i2s_set_pin(I2S_PORT, &pin_config);
  if (err != ESP_OK) {
    WebLogf("[I2S] Pin configuration failed: 0x%x\n", err);
    return;
  }

  i2s_start(I2S_PORT);
  i2sInitialized = true;
  WebLog("[I2S] INMP441 MEMS microphone initialized successfully.\n");
}

inline void setVUMatrixPoint(MD_MAX72XX *mx, int r, int c, bool state) {
  if (c >= 0 && c < MAX_DEVICES * 8 && r >= 0 && r < 8) {
    int physC = (MAX_DEVICES * 8 - 1) - c;
    mx->setPoint(7 - r, physC, state);
  }
}

void clearVUZone(MD_MAX72XX *mx, int startCol, int endCol) {
  for (int c = startCol; c <= endCol; c++) {
    for (int r = 0; r < 8; r++) {
      setVUMatrixPoint(mx, r, c, false);
    }
  }
}

// ==========================================
// REAL-TIME AUDIO SAMPLING & VU DRAWING
// ==========================================
void runMusicSyncFrame() {
  if (!i2sInitialized)
    return;
  static unsigned long lastVUDraw = 0;
  if (millis() - lastVUDraw < 15)
    return;
  lastVUDraw = millis();

  MD_MAX72XX *mx = P.getGraphicObject();
  if (!mx)
    return;

  int zStart = constrain(musicSync.startCol, 0, (MAX_DEVICES * 8) - 1);
  int zEnd = constrain(musicSync.endCol, zStart, (MAX_DEVICES * 8) - 1);
  int zWidth = zEnd - zStart + 1;

  int32_t i2sRawBuffer[MAX_SUPPORTED_FFT];
  size_t bytesRead = 0;
  size_t totalBytesRead = 0;
  size_t bytesToRead = musicSync.fftSamples * sizeof(int32_t);

  // Drain DMA queue to grab the newest audio frame without losing the byte count
  while (i2s_read(I2S_PORT, i2sRawBuffer, bytesToRead, &bytesRead, 0) == ESP_OK && bytesRead > 0) {
    totalBytesRead = bytesRead;
  }
  // Only wait briefly if no buffer was ready at all
  if (totalBytesRead == 0) {
    i2s_read(I2S_PORT, i2sRawBuffer, bytesToRead, &totalBytesRead, 5 / portTICK_PERIOD_MS);
  }
  if (totalBytesRead == 0)
    return;

  int64_t sum = 0;
  int sampleCount = totalBytesRead / sizeof(int32_t);

  if (sampleCount <= 0)
    return;
  if (sampleCount > MAX_SUPPORTED_FFT)
    sampleCount = MAX_SUPPORTED_FFT;

  for (int i = 0; i < sampleCount; i++) {
    int32_t sample = i2sRawBuffer[i] >> 14;
    sum += sample;
  }
  int32_t dcOffset = sum / sampleCount;

  float sumSquares = 0.0f;
  for (int i = 0; i < sampleCount; i++) {
    int32_t acSample = (i2sRawBuffer[i] >> 14) - dcOffset;
    vReal[i] = (float)acSample;
    vImag[i] = 0.0f;
    sumSquares += (float)acSample * acSample;
  }

  float rms = sqrtf(sumSquares / sampleCount);

  // --- 1. FREQUENCY RATIO FILTER (CROPS NOISE FOR ALL EFFECTS) ---
  if (FFT) {
    FFT->windowing(FFTWindow::Hamming, FFTDirection::Forward);
    FFT->compute(FFTDirection::Forward);
    FFT->complexToMagnitude();

    float binRes = (float)musicSync.samplingFreq / (float)musicSync.fftSamples;
    int sBin = max(1, (int)(musicSync.startFreq / binRes));
    int eBin = min((musicSync.fftSamples / 2) - 1, (int)(musicSync.endFreq / binRes));

    float validEnergy = 0.0f;
    float totalEnergy = 0.0f;

    for (int i = 1; i < (musicSync.fftSamples / 2); i++) {
      totalEnergy += vReal[i];
      if (i >= sBin && i <= eBin)
        validEnergy += vReal[i];
    }

    if (totalEnergy > 0.1f) {
      float ratio = validEnergy / totalEnergy;
      rms *= ratio; // Mute the volume if the sound is outside your frequency range!
    } else {
      rms = 0.0f;
    }
  }
  // ---------------------------------------------------------------

  const float noiseFloor = 30.0f;
  if (rms < noiseFloor)
    rms = 0.0f;
  else
    rms -= noiseFloor;

  float gain = (float)musicSync.sensitivity / 50.0f;
  float rawVol = (rms * gain) / 2800.0f;
  rawVol = constrain(rawVol, 0.0f, 1.0f);
  rawVol = powf(rawVol, 0.85f);

  unsigned long decayInterval = 60;
  float releaseSpeed = 0.45f;

  if (strcmp(musicSync.peakDecay, "Fast") == 0) {
    decayInterval = 30;
    releaseSpeed = 0.20f; // Drops much faster
  } else if (strcmp(musicSync.peakDecay, "Smooth") == 0) {
    decayInterval = 120;
    releaseSpeed = 0.75f; // Glides smoothly
  }

  if (rawVol > smoothVol) {
    smoothVol = rawVol; // Instant punch attack
  } else {
    smoothVol = (smoothVol * releaseSpeed) + (rawVol * (1.0f - releaseSpeed));
  }

  mx->control(MD_MAX72XX::UPDATE, MD_MAX72XX::OFF);
  clearVUZone(mx, zStart, zEnd);

  if (strcmp(musicSync.animation, "VU Bar") == 0) {
    float level = constrain(smoothVol, 0.0f, 1.0f);
    int fillCols = (int)round(level * zWidth);
    for (int i = 0; i < zWidth; i++) {
      int c = zStart + i;
      bool on = (i < fillCols);
      for (int r = 0; r < 8; r++)
        setVUMatrixPoint(mx, r, c, on);
    }
  } else if (strcmp(musicSync.animation, "VU Peak") == 0) {
    float level = constrain(smoothVol, 0.0f, 1.0f);
    int fillCols = constrain((int)round(level * zWidth), 0, zWidth);

    if (fillCols > peakPos) {
      peakPos = fillCols;
      lastPeakDropTime = millis();
    } else if (millis() - lastPeakDropTime >= decayInterval) {
      if (peakPos > 0.0f)
        peakPos -= (strcmp(musicSync.peakDecay, "Fast") == 0) ? 1.5f : 1.0f;
      lastPeakDropTime = millis();
    }
    peakPos = constrain(peakPos, 0.0f, (float)zWidth);

    for (int i = 0; i < zWidth; i++) {
      int c = zStart + i;
      bool on = (i < fillCols);
      for (int r = 0; r < 8; r++)
        setVUMatrixPoint(mx, r, c, on);
    }

    if (peakPos > 0.0f) {
      int peakCol = (int)peakPos - 1;
      if (peakCol >= 0 && peakCol < zWidth) {
        int c = zStart + peakCol;
        for (int r = 0; r < 8; r++)
          setVUMatrixPoint(mx, r, c, true);
      }
    }
  } else if (strcmp(musicSync.animation, "VU Mirror") == 0) {
    float level = constrain(smoothVol, 0.0f, 1.0f);
    float maxHalfWidth = zWidth / 2.0f;
    float halfSpan = level * maxHalfWidth;
    float center = ((float)zWidth - 1.0f) / 2.0f;

    for (int i = 0; i < zWidth; i++) {
      float distance = fabsf((float)i - center);
      bool on = (distance <= halfSpan);
      int c = zStart + i;
      for (int r = 0; r < 8; r++)
        setVUMatrixPoint(mx, r, c, on);
    }
  } else if (strcmp(musicSync.animation, "VU Bounce") == 0) {
    // 1. Calculate target based on music volume
    float targetPos = smoothVol * (float)(zWidth - 2);
    float diff = targetPos - bouncePos;

    // 2. Beat-driven spring physics:
    if (diff > 0.0f) {
      bounceVel += (diff * 0.50f) + (smoothVol * 0.60f); // Stronger forward punch
    } else {
      bounceVel += diff * 0.35f; // Pulls back much faster
    }
    bounceVel *= 0.72f; // Tighter spring, less sluggish glide
    bouncePos += bounceVel;

    // 3. Elastic wall bounce on right edge
    float maxPos = (float)(zWidth - 2);
    if (bouncePos > maxPos) {
      bouncePos = maxPos;
      bounceVel = -fabsf(bounceVel) * 0.5f; // Rebound off the right wall
    }

    // 4. Elastic wall bounce on left edge
    if (bouncePos < 0.0f) {
      bouncePos = 0.0f;
      bounceVel = fabsf(bounceVel) * 0.35f; // Soft rebound off the left wall
    }

    // 5. Render the original clean 2-column block (rows 2 to 5)
    int bCol = zStart + (int)round(bouncePos);
    for (int r = 2; r < 6; r++) {
      setVUMatrixPoint(mx, r, bCol, true);
      if (bCol + 1 <= zEnd)
        setVUMatrixPoint(mx, r, bCol + 1, true);
    }
  } else if (strcmp(musicSync.animation, "VU Pulse") == 0) {
    int center = zStart + (zWidth / 2);
    int radius = (int)round(smoothVol * (zWidth / 2.0f));
    int vertHeight = (int)round(smoothVol * 4.0f);

    for (int d = 0; d <= radius; d++) {
      int c1 = center - d;
      int c2 = center + d;
      int h = constrain(vertHeight - (d / 2), 0, 4);

      for (int r = 3 - h; r <= 4 + h; r++) {
        if (c1 >= zStart)
          setVUMatrixPoint(mx, r, c1, true);
        if (c2 <= zEnd)
          setVUMatrixPoint(mx, r, c2, true);
      }
    }
  } else if (strcmp(musicSync.animation, "VU Wave") == 0) {
    // 1. Shift history buffer towards the right (Left-to-Right wave propagation)
    for (int i = zWidth - 1; i > 0; i--) {
      waveHistory[i] = waveHistory[i - 1];
    }

    // 2. Calculate current audio energy
    float gain = (float)musicSync.sensitivity / 50.0f;

    // Blend mostly raw volume for sharp attacks, with a little smooth for the tail
    float instantEnergy = (rawVol * 0.85f) + (smoothVol * 0.15f);
    float scaledEnergy = constrain(instantEnergy * gain * 1.5f, 0.0f, 1.0f);

    // Exaggerate peaks: Squaring the energy makes quiet parts stay quiet
    // and loud beats spike sharply. This gives it "punch".
    waveHistory[0] = scaledEnergy * scaledEnergy;

    // 3. Render the Solid Audio Waveform (SoundCloud Style)
    for (int i = 0; i < zWidth; i++) {
      int c = zStart + i;

      // Map the history value directly to an amplitude height (0 to 4)
      int h = (int)(waveHistory[i] * 4.2f);
      h = constrain(h, 0, 4);

      // Center axis on the matrix is between rows 3 and 4
      int topY = constrain(4 + h, 4, 7);
      int botY = constrain(3 - h, 0, 3);

      // Render the column
      if (h == 0) {
        // Absolute silence draws a crisp 1-pixel thin line through the center
        setVUMatrixPoint(mx, 4, c, true);
      } else {
        // Active audio fills symmetrically from bottom to top
        for (int r = botY; r <= topY; r++) {
          setVUMatrixPoint(mx, r, c, true);
        }
      }
    }
  } else if (strcmp(musicSync.animation, "VU Spectrum") == 0 ||
             strcmp(musicSync.animation, "VU Spectrum Bar") == 0 ||
             strcmp(musicSync.animation, "VU Spectrum Peak") == 0) {

    bool showBars = (strcmp(musicSync.animation, "VU Spectrum Peak") != 0);
    bool showPeaks = (strcmp(musicSync.animation, "VU Spectrum Bar") != 0);

    // ------------------------------------------------------------
    // Peak decay
    // ------------------------------------------------------------
    if (millis() - lastBandDropTime >= decayInterval) {

      for (int i = 0; i < zWidth; i++) {
        if (bandPeaks[i] > 0.0f) {
          bandPeaks[i] -= 0.5f;

          if (bandPeaks[i] < 0.0f)
            bandPeaks[i] = 0.0f;
        }
      }

      lastBandDropTime = millis();
    }

    // ------------------------------------------------------------
    // FFT frequency configuration (Using Web UI Frequencies)
    // ------------------------------------------------------------
    float binResolution = (float)musicSync.samplingFreq / (float)musicSync.fftSamples;
    int nyquistLimit = (musicSync.fftSamples / 2) - 1;

    // Convert UI Frequencies exactly into Matrix Column Bins
    int startBin = max(1, (int)(musicSync.startFreq / binResolution));
    int maxBin = min(nyquistLimit, (int)(musicSync.endFreq / binResolution));

    if (maxBin <= startBin)
      maxBin = startBin + 1; // Failsafe

    // Sensitivity
    float gain = (float)musicSync.sensitivity / 50.0f;

    // ------------------------------------------------------------
    // Draw spectrum
    // ------------------------------------------------------------
    for (int i = 0; i < zWidth; i++) {

      int c = zStart + i;

      // ----------------------------------------------------------
      // Column position 0.0 -> 1.0
      // ----------------------------------------------------------
      float colRatio =
          (float)i / (float)(zWidth > 1 ? zWidth - 1 : 1);

      // ----------------------------------------------------------
      // Logarithmic frequency distribution
      //
      // More columns are allocated to lower frequencies where
      // musical information is denser.
      // ----------------------------------------------------------
      float logRatio = powf(colRatio, 1.35f);

      float continuousBin =
          startBin +
          logRatio * (float)(maxBin - startBin);

      int bFloor =
          constrain(
              (int)continuousBin,
              startBin,
              maxBin - 1);

      float bFrac = continuousBin - (float)bFloor;

      // ----------------------------------------------------------
      // Interpolate between FFT bins
      // ----------------------------------------------------------
      float rawMag =
          (vReal[bFloor] * (1.0f - bFrac)) +
          (vReal[bFloor + 1] * bFrac);

      // ----------------------------------------------------------
      // Noise floor
      // ----------------------------------------------------------
      rawMag -= 250.0f;

      if (rawMag < 0.0f)
        rawMag = 0.0f;

      // ----------------------------------------------------------
      // Treble compensation
      //
      // Higher frequencies normally have lower FFT magnitude.
      // Gradually compensate toward the right side.
      // ----------------------------------------------------------
      float eqBoost =
          1.0f +
          powf(colRatio, 2.5f) * 8.0f;

      // ----------------------------------------------------------
      // Apply sensitivity + EQ
      // ----------------------------------------------------------
      float mag =
          rawMag *
          gain *
          eqBoost;

      // ----------------------------------------------------------
      // Convert magnitude to LED height
      // ----------------------------------------------------------
      int height = 0;

      if (mag > 0.0f) {

        float norm =
            (float)(mag / 22000.0f);

        norm = constrain(norm, 0.0f, 1.0f);

        // Gamma curve:
        // lower levels become more visible
        height =
            (int)round(
                powf(norm, 0.65f) * 8.0f);
      }

      height = constrain(height, 0, 8);

      // ----------------------------------------------------------
      // Peak hold
      // ----------------------------------------------------------
      if ((float)height > bandPeaks[i])
        bandPeaks[i] = (float)height;

      // ----------------------------------------------------------
      // Bar
      // ----------------------------------------------------------
      if (showBars) {

        for (int r = 0; r < height; r++) {
          setVUMatrixPoint(mx, r, c, true);
        }
      }

      // ----------------------------------------------------------
      // Peak dot
      // ----------------------------------------------------------
      if (showPeaks) {

        int peakRow =
            (int)bandPeaks[i] - 1;

        if (peakRow >= 0 &&
            peakRow < 8 &&
            (!showBars || peakRow >= height)) {

          setVUMatrixPoint(
              mx,
              peakRow,
              c,
              true);
        }
      }
    }
  }

  mx->control(MD_MAX72XX::UPDATE, MD_MAX72XX::ON);
}

// ==========================================
// UNIFIED BRIGHTNESS CONTROLLER
// ==========================================
void updateDisplayBrightness() {
  if (!P_ptr)
    return;
  MD_MAX72XX *mx = P.getGraphicObject();
  if (!mx || !zones || !scenes)
    return;

  if (isMusicSyncActive) {
    // 1. MUSIC SYNC MODE: Apply globally
    uint8_t target = musicSync.brightness;
    if (musicSync.autoBrightness && bh1750Found) {
      int adj = currentAutoLuxBrightness + (musicSync.brightness - 7);
      target = constrain(adj, 0, 15);
    }
    mx->control(MD_MAX72XX::INTENSITY, target);

  } else {
    // 2. TEXT MODE: Apply safely per-zone, bypassing Parola's internal cache
    for (uint8_t z = 0; z < MAX_ZONES; z++) {
      if (zones[z].inUse && zones[z].sceneCount > 0 && zones[z].state != ZSTATE_FINISHED) {
        if (zones[z].currentSceneIdx >= zones[z].sceneCount)
          continue;
        uint8_t sIdx = zones[z].sceneList[zones[z].currentSceneIdx];
        if (sIdx >= totalScenes)
          continue;

        uint8_t target = scenes[sIdx].brightness;

        if (scenes[sIdx].autoBrightness && bh1750Found) {
          int adj = currentAutoLuxBrightness + (scenes[sIdx].brightness - 7);
          target = constrain(adj, 0, 15);
        }

        P.setIntensity(z, target); // Keep Parola library happy
        for (uint8_t dev = zones[z].startDev; dev <= zones[z].endDev; dev++) {
          mx->control(dev, MD_MAX72XX::INTENSITY, target); // Force hardware instantly
        }
      }
    }
  }
}

// ==========================================
// SCENE PLAYLIST & TRANSITION MANAGEMENT
// ==========================================
void refreshCustomText(uint8_t z, uint8_t sIdx) {
  SceneConfig &sc = scenes[sIdx]; // Grab the struct inside the function instead
  if (!sc.isCustom)
    return;

  String resolved = processTemplate(sc.rawMessage);
  resolved.replace("\xC2\xB0", "\x7F");
  resolved.replace("°", "\x7F");
  resolved.replace("{DEG}", "\x7F");

  // Only re-bind to Parola if the text actually changed
  if (resolved != sc.activeMessage) {
    sc.activeMessage = resolved;
    P.displayZoneText(z, sc.activeMessage.c_str(), sc.align, sc.speed, sc.pause, sc.inEffect, sc.outEffect);
    P.displayReset(z);
  }
}

void launchSceneOnDisplay(uint8_t z, uint8_t sIdx) {
  SceneConfig &sc = scenes[sIdx];

  if (sc.isBold) {
    P.setFont(z, customBoldFont);
  } else {
    P.setFont(z, customThinFont);
  }

  updateDisplayBrightness();

  String resolved = sc.isCustom ? processTemplate(sc.rawMessage) : sc.rawMessage;

  resolved.replace("\xC2\xB0", "\x7F");
  resolved.replace("°", "\x7F");
  resolved.replace("{DEG}", "\x7F");
  sc.activeMessage = resolved;

  P.displayZoneText(
      z,
      sc.activeMessage.c_str(),
      sc.align,
      sc.speed,
      sc.pause,
      sc.inEffect,
      sc.outEffect);
  P.displayReset(z);
}

void startZoneScene(uint8_t z, uint8_t listIdx) {
  if (z >= activeZoneCount || zones[z].sceneCount == 0)
    return;

  // Fallback to "Default" if no playlist name is assigned
  const char *pName = (strlen(zones[z].playlistName) > 0) ? zones[z].playlistName : "Default";

  // Check if current playlist sequence has finished all its scenes
  if (listIdx >= zones[z].sceneCount) {
    if (zones[z].playlistRepeat == -1) {
      // Infinite playlist loop: Rewind immediately to scene 0!
      WebLogf("[%s] [%s]: Sequence completed. Restarting infinite loop...\n", pName, zones[z].name);
      listIdx = 0;
    } else {
      zones[z].playlistLoopCounter++;
      if (zones[z].playlistLoopCounter < zones[z].playlistRepeat) {
        // Run next playlist iteration
        WebLogf("[%s] [%s]: Sequence iteration %d of %d starting...\n",
                pName, zones[z].name, zones[z].playlistLoopCounter + 1, zones[z].playlistRepeat);
        listIdx = 0;
      } else {
        // All playlist cycles completed: cleanly stop the zone
        zones[z].state = ZSTATE_FINISHED;
        P.displayClear(z);
        WebLogf("[%s] [%s]: All playlist cycles finished. Zone stopped.\n", pName, zones[z].name);
        return;
      }
    }
  }

  zones[z].currentSceneIdx = listIdx;
  zones[z].loopCounter = 0;

  uint8_t sIdx = zones[z].sceneList[listIdx];
  SceneConfig &sc = scenes[sIdx];

  // --- NEW DETAILED LOGGING FORMAT ---
  char truncMsg[55] = {0};
  strncpy(truncMsg, sc.rawMessage.c_str(), 45); // Updated to use .c_str()
  if (sc.rawMessage.length() > 45) {            // Updated to use .length()
    strcat(truncMsg, "...");
  }

  char brightStr[8];
  if (sc.autoBrightness)
    strcpy(brightStr, "auto");
  else
    snprintf(brightStr, sizeof(brightStr), "%d", sc.brightness);

  WebLogf("[%s] [%s %d-%d] [scene %d] ['%s'] => %s \"%s\" %s %s %d %d %d %s\n",
          pName,
          zones[z].name, sc.startCol, sc.endCol,
          listIdx + 1, sc.name,
          sc.isCustom ? "dynamic" : "static",
          truncMsg,
          effectToStr(sc.inEffect), effectToStr(sc.outEffect),
          sc.speed, sc.startDelay, sc.pause, brightStr);
  // -----------------------------------

  if (sc.startDelay > 0) {
    zones[z].state = ZSTATE_START_DELAY;
    zones[z].stateStartTime = millis();
    P.displayClear(z);
    triggerStatusBlink(2, 0.1);
  } else {
    zones[z].state = ZSTATE_PLAYING;
    launchSceneOnDisplay(z, sIdx);
    triggerStatusBlink(2, 0.1);
  }
}

uint32_t cachedSpiffsTotal = 0;
uint32_t cachedSpiffsUsed = 0;

void updateSpiffsStatsCache() {
  cachedSpiffsTotal = SPIFFS.totalBytes();
  cachedSpiffsUsed = SPIFFS.usedBytes();
}

void saveDefaultConfiguration() {
  File file = SPIFFS.open(CONFIG_FILE, "w");
  if (!file) {
    WebLog("[Config] Failed to create default /config.json\n");
    return;
  }

#if ARDUINOJSON_VERSION_MAJOR >= 7
  JsonDocument doc;
#else
  DynamicJsonDocument doc(2048);
#endif

  doc["device"] = "ESP_LED_MATRIX_MD_PAROLA";
  doc["author_key"] = 128951;
  JsonObject matrix = doc["matrix"].to<JsonObject>();
  matrix["height"] = 8;
  matrix["width"] = 32;
  matrix["modules"] = 4;
  matrix["hardware_type"] = "FC16_HW";
  matrix["absolute_max_devices"] = 32;

  // ---> NEW MUSIC SETTINGS <---
  JsonObject ms = doc["music_sync"].to<JsonObject>();
  ms["enabled"] = false;
  ms["zone"] = "Music Zone";
  ms["start_col"] = 0;
  ms["end_col"] = 31;
  ms["animation"] = "VU Spectrum Bar";
  ms["sensitivity"] = 20;
  ms["peak_decay"] = "Smooth";
  ms["brightness"] = 7;
  ms["auto"] = true;
  ms["fft_samples"] = 256;
  ms["sampling_freq"] = 16000;
  ms["start_freq"] = 500;
  ms["end_freq"] = 7000;

  // ---> EXPLICITLY CREATE ZONES SO WEB UI DOESN'T LOSE THEM <---
  JsonArray zonesArr = doc["zones"].to<JsonArray>();

  JsonObject zText = zonesArr.add<JsonObject>();
  zText["id"] = "zone_txt_1";
  zText["name"] = "Zone 1";
  zText["start"] = 0;
  zText["end"] = 31;
  zText["isMusic"] = false;

  JsonObject zMusic = zonesArr.add<JsonObject>();
  zMusic["id"] = "zone_mus_1";
  zMusic["name"] = "Music Zone";
  zMusic["start"] = 0;
  zMusic["end"] = 31;
  zMusic["isMusic"] = true;

  // ---> DEFAULT SCENE <---
  JsonArray scenesArr = doc["scenes"].to<JsonArray>();
  JsonObject sc1 = scenesArr.add<JsonObject>();
  sc1["sceneName"] = "Welcome";

  JsonObject z1 = sc1["zone"].to<JsonObject>();
  z1["name"] = "Zone 1";
  z1["startCol"] = 0;
  z1["endCol"] = 31;

  JsonObject m1 = sc1["message"].to<JsonObject>();
  m1["type"] = "plain";
  m1["content"] = "Led Studio";
  m1["bold"] = true;
  m1["align"] = "center";

  JsonObject a1 = sc1["animation"].to<JsonObject>();
  a1["inEffect"] = "PA_SCROLL_LEFT";
  a1["outEffect"] = "PA_SCROLL_LEFT";
  a1["speedMs"] = 35;
  a1["startDelayMs"] = 0;
  a1["endDelayMs"] = 0;

  JsonObject d1 = sc1["display"].to<JsonObject>();
  d1["brightness"] = 7;
  d1["auto"] = true;
  d1["repeat"] = -1;

  // ---> DEFAULT PLAYLIST <---
  JsonArray plArr = doc["playlists"].to<JsonArray>();
  JsonObject pl1 = plArr.add<JsonObject>();
  pl1["name"] = "Default Playlist";
  pl1["zone"] = "Zone 1";
  pl1["repeat"] = -1;
  pl1["enabled"] = true;
  JsonArray pScenes1 = pl1["scenes"].to<JsonArray>();
  pScenes1.add("Welcome");

  serializeJson(doc, file);
  file.close();
  WebLog("[Config] Fresh default /config.json created in SPIFFS.\n");
}

bool matchScene(uint8_t sIdx, const char *target) {
  if (!target)
    return false;
  if (strlen(scenes[sIdx].name) > 0 && strcmp(scenes[sIdx].name, target) == 0)
    return true;
  if (scenes[sIdx].rawMessage.length() > 0 && scenes[sIdx].rawMessage.equals(target))
    return true;
  return false;
}

int32_t parseDateYYYYMMDD(const char *str) {
  if (!str || strlen(str) < 10)
    return 0;
  int a = 0, b = 0, c = 0;
  if (sscanf(str, "%d-%d-%d", &a, &b, &c) == 3) {
    return (int32_t)(a * 10000 + b * 100 + c); // YYYY-MM-DD
  }
  if (sscanf(str, "%d/%d/%d", &a, &b, &c) == 3) {
    return (int32_t)(c * 10000 + b * 100 + a); // DD/MM/YYYY fallback
  }
  return 0;
}

int16_t parseTimeMinutes(const char *str) {
  if (!str || strlen(str) < 4)
    return -1;
  int h = 0, m = 0;
  if (sscanf(str, "%d:%d", &h, &m) == 2) {
    if (h >= 0 && h <= 23 && m >= 0 && m <= 59) {
      return (int16_t)(h * 60 + m);
    }
  }
  return -1;
}

bool isDateAllowed(const PlaylistSchedule &sch, int32_t checkDate) {
  if (sch.dateMode == 1) // before (<= endDate)
    return (sch.endDate > 0) && (checkDate <= sch.endDate);
  if (sch.dateMode == 2) // after (>= startDate)
    return (sch.startDate > 0) && (checkDate >= sch.startDate);
  if (sch.dateMode == 3) // range (startDate..endDate)
    return (sch.startDate > 0 && sch.endDate > 0) &&
           (checkDate >= sch.startDate && checkDate <= sch.endDate);
  return true; // everyday
}

bool isScheduleActiveNow(const PlaylistSchedule &sch, const struct tm &t) {
  if (!sch.enabled)
    return true; // Always-on playlist

  if (!isOfflineMode && !ntpHasSynced)
    return false; // Wait for real NTP time at boot

  int32_t todayDate = (t.tm_year + 1900) * 10000 + (t.tm_mon + 1) * 100 + t.tm_mday;

  if (!sch.useTime) {
    return isDateAllowed(sch, todayDate);
  }

  // Fail closed if time is enabled but malformed
  if (sch.startMin < 0 || sch.endMin < 0 || sch.startMin == sch.endMin) {
    return false;
  }

  int16_t curMin = (int16_t)(t.tm_hour * 60 + t.tm_min);

  if (sch.startMin < sch.endMin) {
    // Daytime window on todayDate
    if (curMin < sch.startMin || curMin >= sch.endMin)
      return false;
    return isDateAllowed(sch, todayDate);
  } else {
    // Overnight window (e.g. 22:00..06:00)
    if (curMin >= sch.startMin) {
      // Evening portion belongs to today
      return isDateAllowed(sch, todayDate);
    }
    if (curMin < sch.endMin) {
      // Early-morning spill belongs to yesterday's shift
      struct tm yest = t;
      yest.tm_mday -= 1;
      mktime(&yest);
      int32_t yestDate = (yest.tm_year + 1900) * 10000 + (yest.tm_mon + 1) * 100 + yest.tm_mday;
      return isDateAllowed(sch, yestDate);
    }
    return false;
  }
}

void evaluateZoneSchedules(bool forceApply = false) {
  if (isMusicSyncActive || activeZoneCount == 0 || !zones || !playlists)
    return;

  time_t now = time(nullptr);
  struct tm t;
  if (!localtime_r(&now, &t))
    return;

  bool anyChanged = false;

  for (uint8_t z = 0; z < activeZoneCount; z++) {
    int matchedIdx = -1;

    for (uint8_t p = 0; p < totalPlaylists; p++) {
      if (!playlists[p].enabled || playlists[p].sceneCount == 0)
        continue;
      if (strcmp(playlists[p].zoneName, zones[z].name) != 0)
        continue;

      if (isScheduleActiveNow(playlists[p].schedule, t)) {
        matchedIdx = p;
        break;
      }
    }

    if (matchedIdx != zones[z].activePlaylistIdx || forceApply) {
      zones[z].activePlaylistIdx = matchedIdx;
      anyChanged = true;

      if (matchedIdx >= 0) {
        PlaylistConfig &pl = playlists[matchedIdx];
        zones[z].sceneCount = pl.sceneCount;
        zones[z].playlistRepeat = pl.repeat;
        zones[z].playlistLoopCounter = 0;
        strncpy(zones[z].playlistName, pl.name, sizeof(zones[z].playlistName) - 1);
        zones[z].playlistName[sizeof(zones[z].playlistName) - 1] = '\0';

        for (uint8_t i = 0; i < pl.sceneCount; i++) {
          zones[z].sceneList[i] = pl.sceneList[i];
        }

        WebLogf("[Schedule] Zone '%s' -> Active Playlist: '%s' (%u scenes)\n",
                zones[z].name, zones[z].playlistName, zones[z].sceneCount);
        startZoneScene(z, 0);
      } else {
        zones[z].sceneCount = 0;
        zones[z].playlistName[0] = '\0';
        zones[z].state = ZSTATE_FINISHED;
        P.displayClear(z);
        if (!forceApply) {
          WebLogf("[Schedule] Zone '%s' -> No scheduled playlist active. Cleared.\n", zones[z].name);
        }
      }
    }
  }

  if (anyChanged || forceApply) {
    checkHourlyChimeStatus();
  }
}

void loadConfiguration() {
  if (!scenes)
    scenes = new (std::nothrow) SceneConfig[MAX_SCENES];
  if (!zones)
    zones = new (std::nothrow) ZoneConfig[MAX_ZONES];
  if (!playlists)
    playlists = new (std::nothrow) PlaylistConfig[MAX_PLAYLISTS];
  if (!scenes || !zones || !playlists) {
    WebLog("[Config] CRITICAL: Out of memory for config arrays!\n");
    return;
  }

  // Stop animations & clear dangling pointers BEFORE resetting arrays
  P.displayClear();
  for (uint8_t z = 0; z < MAX_ZONES; z++) {
    P.displayZoneText(z, "", PA_CENTER, 0, 0, PA_PRINT, PA_NO_EFFECT);
  }

  activeZoneCount = 0;
  totalScenes = 0;
  totalPlaylists = 0;
  isMusicSyncActive = false;

  // Reset arrays in place (Zero heap fragmentation!)
  for (uint8_t i = 0; i < MAX_SCENES; i++)
    scenes[i] = SceneConfig();
  for (uint8_t i = 0; i < MAX_ZONES; i++)
    zones[i] = ZoneConfig();
  for (uint8_t i = 0; i < MAX_PLAYLISTS; i++)
    playlists[i] = PlaylistConfig();

#if ARDUINOJSON_VERSION_MAJOR >= 7
  JsonDocument doc;
#else
  DynamicJsonDocument doc(65536);
#endif

  DeserializationError err = DeserializationError::EmptyInput;

  if (fsMutex && xSemaphoreTake(fsMutex, pdMS_TO_TICKS(2000)) == pdTRUE) {
    if (!SPIFFS.exists(CONFIG_FILE)) {
      WebLog("[Config] No saved config found in flash. Generating defaults...\n");
      saveDefaultConfiguration();
    }
    updateSpiffsStatsCache();

    File file = SPIFFS.open(CONFIG_FILE, "r");
    if (file) {
      err = deserializeJson(doc, file);
      file.close();
    } else {
      WebLog("[Config] Failed to open /config.json\n");
    }
    xSemaphoreGive(fsMutex);
  }

  if (err) {
    WebLogf(" [Config] JSON Deserialization error: %s\n", err.c_str());
    return;
  }
  // =========================================================================
  // SAFE DEVELOPER CREDIT CHECK (NON-BLOCKING & BACKUP COMPATIBLE)
  // =========================================================================
  uint32_t authKey = doc["author_key"] | 128951;
  if (authKey != 128951) {
    WebLog("[SECURITY] UI Footer Credit Tampered! Rejecting configuration.\n");
    musicSync.enabled = false;
    initI2S(); // Cleanly uninstall I2S driver if it was running
    triggerStatusBlink(10, 0.1);
    return;
  }

  if (doc["matrix"].is<JsonObject>()) {
    ABSOLUTE_MAX_DEVICES = doc["matrix"]["absolute_max_devices"] | 32;
    if (ABSOLUTE_MAX_DEVICES > MAX_SUPPORTED_DEVICES)
      ABSOLUTE_MAX_DEVICES = MAX_SUPPORTED_DEVICES;

    uint8_t newMax = doc["matrix"]["modules"] | MAX_DEVICES;
    const char *newHw = doc["matrix"]["hardware_type"] | "FC16_HW";

    // Reboot to re-initialize the matrix if modules or hardware type changed
    if (newMax != MAX_DEVICES || strcmp(newHw, hardwareTypeStr) != 0) {
      WebLog("[Config] Matrix hardware/size changed! Rebooting ESP memory to apply safely...\n");

      // Force a fast beep right before the restart!
      digitalWrite(BUZZER_PIN, HIGH);
      delay(500);
      digitalWrite(BUZZER_PIN, LOW);

      delay(500);
      ESP.restart();
    }
  }

  if (doc["music_sync"].is<JsonObject>()) {
    musicSync.enabled = doc["music_sync"]["enabled"] | false;
    const char *zName = doc["music_sync"]["zone"] | "Zone 1";
    strlcpy(musicSync.zone, zName, sizeof(musicSync.zone));
    musicSync.startCol = doc["music_sync"]["start_col"] | 0;
    musicSync.endCol = doc["music_sync"]["end_col"] | 39;
    const char *anim = doc["music_sync"]["animation"] | "VU Spectrum Bar";
    strlcpy(musicSync.animation, anim, sizeof(musicSync.animation));
    musicSync.sensitivity = doc["music_sync"]["sensitivity"] | 20;
    const char *decay = doc["music_sync"]["peak_decay"] | "Smooth";
    strlcpy(musicSync.peakDecay, decay, sizeof(musicSync.peakDecay));
    musicSync.brightness = doc["music_sync"]["brightness"] | 7;
    musicSync.autoBrightness = doc["music_sync"]["auto"] | true;
    musicSync.fftSamples = doc["music_sync"]["fft_samples"] | 256;
    musicSync.samplingFreq = doc["music_sync"]["sampling_freq"] | 16000;
    musicSync.startFreq = doc["music_sync"]["start_freq"] | 500;
    musicSync.endFreq = doc["music_sync"]["end_freq"] | 7000;

    if (musicSync.fftSamples > MAX_SUPPORTED_FFT)
      musicSync.fftSamples = MAX_SUPPORTED_FFT;

    // Enforce valid power-of-2 FFT size and safe sample rate
    if (musicSync.fftSamples != 64 && musicSync.fftSamples != 128 && musicSync.fftSamples != 256) {
      musicSync.fftSamples = 256;
    }
    musicSync.samplingFreq = constrain(musicSync.samplingFreq, 8000, 44100);

    if (FFT != nullptr) {
      delete FFT;
      FFT = nullptr;
    }
    if (musicSync.enabled) {
      FFT = new (std::nothrow) ArduinoFFT<float>(vReal, vImag, musicSync.fftSamples, musicSync.samplingFreq);
    }

  } else {
    musicSync.enabled = false;
  }

  initI2S();

  if (musicSync.enabled) {
    isMusicSyncActive = true;
    P.displayClear();
    updateDisplayBrightness(); // Use the safe unified function

    WebLog("\n========================================\n");
    WebLog(" 🎵 STARTING MUSIC SYNC MODE\n");
    WebLog("========================================\n");
    WebLogf(" [Hardware]  Total Width: %d Columns (%s)\n", (MAX_DEVICES * 8), hardwareTypeStr);
    WebLogf(" [Hardware]  Max Config : %d Allowed\n", ABSOLUTE_MAX_DEVICES);
    WebLogf(" [Audio]     FFT Samples: %d Points\n", musicSync.fftSamples);
    WebLogf(" [Audio]     Sample Freq: %d Hz\n", musicSync.samplingFreq);
    WebLogf(" [Audio]     Freq Range : %d Hz to %d Hz\n", musicSync.startFreq, musicSync.endFreq);
    WebLog("----------------------------------------\n");
    WebLogf(" [Visuals]   Target Zone: '%s' (Cols %d to %d)\n", musicSync.zone, musicSync.startCol, musicSync.endCol);
    WebLogf(" [Visuals]   Animation  : %s\n", musicSync.animation);
    WebLogf(" [Visuals]   Options    : Gain %d%% | %s Decay\n", musicSync.sensitivity, musicSync.peakDecay);
    WebLogf(" [Visuals]   Brightness : %u / 15 %s\n", musicSync.brightness, musicSync.autoBrightness ? "(Auto)" : "");
    WebLog("========================================\n");
    return;
  }

  isMusicSyncActive = false;

  JsonArray scenesArr = doc["scenes"].as<JsonArray>();
  if (scenesArr.isNull() || scenesArr.size() == 0) {
    WebLog("[Config] 'scenes' array empty or invalid.\n");
    return;
  }

  // =========================================================================
  // GROUP SCENES INTO UNIQUE PHYSICAL PAROLA ZONES
  // =========================================================================
  totalScenes = 0;
  activeZoneCount = 0;

  for (uint8_t z = 0; z < MAX_ZONES; z++) {
    zones[z].inUse = false;
    zones[z].sceneCount = 0;
    zones[z].currentSceneIdx = 0;
    zones[z].loopCounter = 0;
    zones[z].state = ZSTATE_PLAYING;
  }

  int numScenes = min((int)scenesArr.size(), (int)MAX_SCENES);

  for (int s = 0; s < numScenes; s++) {
    JsonObject sc = scenesArr[s];
    SceneConfig &curScene = scenes[totalScenes];

    const char *sName = sc["sceneName"] | "";
    strncpy(curScene.name, sName, sizeof(curScene.name) - 1);
    curScene.name[sizeof(curScene.name) - 1] = '\0';

    const char *zName = "Zone 1";
    if (sc["zone"].is<JsonObject>()) {
      zName = sc["zone"]["name"] | sc["sceneName"] | "Zone 1";
    }
    strncpy(curScene.zoneName, zName, sizeof(curScene.zoneName) - 1);
    curScene.zoneName[sizeof(curScene.zoneName) - 1] = '\0';

    curScene.startCol = 0;
    if (sc["zone"].is<JsonObject>()) {
      if (sc["zone"]["startCol"].is<int>())
        curScene.startCol = sc["zone"]["startCol"].as<int>();
      else if (sc["zone"]["start"].is<int>())
        curScene.startCol = sc["zone"]["start"].as<int>();
    }

    curScene.endCol = (MAX_DEVICES * 8) - 1;
    if (sc["zone"].is<JsonObject>()) {
      if (sc["zone"]["endCol"].is<int>())
        curScene.endCol = sc["zone"]["endCol"].as<int>();
      else if (sc["zone"]["end"].is<int>())
        curScene.endCol = sc["zone"]["end"].as<int>();
    }

    int webStartDev = curScene.startCol / 8;
    int webEndDev = curScene.endCol / 8;
    int physStartDev = (MAX_DEVICES - 1) - webEndDev;
    int physEndDev = (MAX_DEVICES - 1) - webStartDev;
    uint8_t sDev = constrain(physStartDev, 0, MAX_DEVICES - 1);
    uint8_t eDev = constrain(physEndDev, sDev, MAX_DEVICES - 1);

    const char *mType = sc["message"]["type"] | "plain";
    curScene.isCustom = (strcmp(mType, "custom") == 0);

    const char *mContent = sc["message"]["content"] | "ESP";
    curScene.rawMessage = mContent;
    if (curScene.isCustom) {
      curScene.activeMessage.reserve(curScene.rawMessage.length() + 32);
    }

    curScene.isBold = sc["message"]["bold"] | false;
    curScene.align = parseAlign(sc["message"]["align"] | "center");
    curScene.inEffect = parseEffect(sc["animation"]["inEffect"] | "PA_SCROLL_LEFT");
    curScene.outEffect = parseEffect(sc["animation"]["outEffect"] | "PA_SCROLL_LEFT");
    if (curScene.outEffect == PA_GROW_UP) {
      curScene.outEffect = PA_GROW_DOWN;
    } else if (curScene.outEffect == PA_GROW_DOWN) {
      curScene.outEffect = PA_GROW_UP;
    }

    curScene.speed = sc["animation"]["speedMs"] | 35;
    curScene.startDelay = sc["animation"]["startDelayMs"] | 0;
    curScene.pause = sc["animation"]["endDelayMs"] | 0;

    curScene.brightness = sc["display"]["brightness"] | 7;
    curScene.autoBrightness = sc["display"]["auto"] | true;
    curScene.repeat = sc["display"]["repeat"] | -1;

    // Static print adjustments: speed must be 0, outEffect must be PA_NO_EFFECT
    bool isStatic = (curScene.inEffect == PA_PRINT &&
                     (curScene.outEffect == PA_NO_EFFECT || curScene.outEffect == PA_PRINT));
    if (isStatic) {
      curScene.outEffect = PA_NO_EFFECT;
      curScene.speed = 0;
      if (curScene.repeat != -1 && curScene.pause == 0) {
        curScene.pause = 1000; // Default finite static hold so it doesn't vanish in 0ms
      }
    }

    // Match with existing hardware zone or create a new one
    int targetZone = -1;
    for (uint8_t z = 0; z < activeZoneCount; z++) {
      if (strcmp(zones[z].name, curScene.zoneName) == 0 ||
          (zones[z].startDev == sDev && zones[z].endDev == eDev)) {
        targetZone = z;
        break;
      }
    }

    if (targetZone == -1) {
      if (activeZoneCount < MAX_ZONES) {
        targetZone = activeZoneCount;
        zones[targetZone].inUse = true;
        strlcpy(zones[targetZone].name, curScene.zoneName, sizeof(zones[targetZone].name));
        zones[targetZone].startDev = sDev;
        zones[targetZone].endDev = eDev;
        zones[targetZone].sceneCount = 0;
        zones[targetZone].currentSceneIdx = 0;
        zones[targetZone].loopCounter = 0;
        activeZoneCount++;
      } else {
        WebLogf("[Config] Max zones (%d) reached! Skipping scene %d\n", MAX_ZONES, s);
        continue;
      }
    }

    totalScenes++;
  }

  // =========================================================================
  // PARSE ENABLED PLAYLISTS & SCHEDULES INTO RAM
  // =========================================================================
  totalPlaylists = 0;
  if (doc["playlists"].is<JsonArray>()) {
    JsonArray plArr = doc["playlists"].as<JsonArray>();
    for (JsonObject pl : plArr) {
      if (totalPlaylists >= MAX_PLAYLISTS)
        break;
      bool isEnabled = pl["enabled"] | true;
      if (!isEnabled)
        continue;

      const char *plZone = pl["zone"] | "";
      JsonArray plScenes = pl["scenes"].as<JsonArray>();
      if (plScenes.isNull() || plScenes.size() == 0)
        continue;

      PlaylistConfig &dst = playlists[totalPlaylists];
      dst.enabled = true;
      dst.repeat = pl["repeat"] | -1;
      dst.sceneCount = 0;

      const char *pNameTemp = pl["name"] | "Playlist";
      strncpy(dst.name, pNameTemp, sizeof(dst.name) - 1);
      dst.name[sizeof(dst.name) - 1] = '\0';

      strncpy(dst.zoneName, plZone, sizeof(dst.zoneName) - 1);
      dst.zoneName[sizeof(dst.zoneName) - 1] = '\0';

      for (JsonVariant sVar : plScenes) {
        const char *targetName = sVar.as<const char *>();
        for (uint8_t s = 0; s < totalScenes; s++) {
          if (matchScene(s, targetName) && dst.sceneCount < MAX_SCENES) {
            dst.sceneList[dst.sceneCount++] = s;
            break;
          }
        }
      }

      if (dst.sceneCount == 0)
        continue;

      // Parse Schedule Object (optional, defaults to always-on)
      dst.schedule = PlaylistSchedule();
      if (pl["schedule"].is<JsonObject>()) {
        JsonObject sch = pl["schedule"];
        dst.schedule.enabled = sch["enabled"] | false;
        const char *dMode = sch["dateMode"] | "everyday";
        if (strcmp(dMode, "before") == 0)
          dst.schedule.dateMode = 1;
        else if (strcmp(dMode, "after") == 0)
          dst.schedule.dateMode = 2;
        else if (strcmp(dMode, "range") == 0)
          dst.schedule.dateMode = 3;
        else
          dst.schedule.dateMode = 0;

        dst.schedule.startDate = parseDateYYYYMMDD(sch["startDate"] | "");
        dst.schedule.endDate = parseDateYYYYMMDD(sch["endDate"] | "");
        dst.schedule.useTime = sch["useTime"] | false;
        dst.schedule.startMin = parseTimeMinutes(sch["startTime"] | "");
        dst.schedule.endMin = parseTimeMinutes(sch["endTime"] | "");
      }

      totalPlaylists++;
    }
  }

  // =========================================================================
  // INITIALIZE HARDWARE ZONES & EVALUATE SCHEDULES
  // =========================================================================
  P.displayClear();
  WebLog("\n========================================\n");
  WebLog(" 📝 STARTING TEXT & SCENE MODE\n");
  WebLog("========================================\n");
  WebLogf(" [Hardware]  Total Width: %d Columns (%s)\n", (MAX_DEVICES * 8), hardwareTypeStr);
  WebLogf(" [Hardware]  Max Config : %d Allowed\n", ABSOLUTE_MAX_DEVICES);
  WebLogf(" [Setup]     Formed %d Unique Physical Zones\n", activeZoneCount);
  WebLogf(" [Content]   %d Scenes | %d Enabled Playlists\n", totalScenes, totalPlaylists);
  WebLog("----------------------------------------\n");

  for (uint8_t z = 0; z < activeZoneCount; z++) {
    zones[z].activePlaylistIdx = -1;
    P.setZone(z, zones[z].startDev, zones[z].endDev);
    WebLogf("  -> Zone %u ('%s'): Modules [%u..%u]\n",
            z, zones[z].name, zones[z].startDev, zones[z].endDev);
  }

  WebLog("========================================\n\n");

  // Activate whichever playlists match current date/time
  evaluateZoneSchedules(true);
}

// ==========================================
// NON-BLOCKING NTP TIME INITIALIZATION
// ==========================================
volatile bool ntpSyncPendingLog = false;
volatile time_t lastNtpSyncTime = 0;

void timeSyncCallback(struct timeval *tv) {
  lastNtpSyncTime = tv->tv_sec;
  ntpHasSynced = true;
  ntpSyncPendingLog = true; // Hand off logging safely to loop() on Core 1
}

void initNTP() {
  sntp_set_time_sync_notification_cb(timeSyncCallback);
  configTime(gmtOffset_sec, daylightOffset_sec, ntpServer1, ntpServer2);

  struct tm tmFallback = {0};
  tmFallback.tm_year = 2026 - 1900;
  tmFallback.tm_mon = 0;
  tmFallback.tm_mday = 1;
  tmFallback.tm_hour = 12;
  time_t tFallback = mktime(&tmFallback);
  struct timeval tvFallback = {.tv_sec = tFallback, .tv_usec = 0};
  settimeofday(&tvFallback, nullptr);

  WebLog("[NTP] Background SNTP service started.\n");
}

// ==========================================
// WIFI SETUP
// ==========================================
bool connectToSavedWiFi() {
  WebLog("\n==============================\n");
  WebLog("WiFi Connection Started\n");
  WebLog("==============================\n");

  WiFiManager wm;
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin();

  int attempts = 0;
  const int MAX_ATTEMPTS = 30; // 9 seconds (30 * 300ms) for slower routers/DHCP

  while (attempts < MAX_ATTEMPTS) {
    if (WiFi.status() == WL_CONNECTED) {
      WebLog(" [SUCCESS] Connected to Saved WiFi\n");
      WebLogf(" [SSID]       : %s\n", WiFi.SSID().c_str());
      WebLogf(" [IP Address] : %s\n", WiFi.localIP().toString().c_str());
      WebLog("==============================\n\n");
      WiFi.setSleep(false);
      return true;
    }
    delay(300);
    attempts++;
  }

  WebLog("\n[WARNING] No saved WiFi found! Starting Portal...\n");
  wm.setConfigPortalTimeout(180);

  bool portalOpened = false;
  wm.setAPCallback([&portalOpened](WiFiManager *myWiFiManager) {
    portalOpened = true;
    WebLog("[WiFi] Entered AP Portal Mode!\n");
    triggerStatusBlink(-1, 0.2);
  });

  bool success = wm.autoConnect("LED STUDIO");
  stopStatusBlink();

  if (success) {
    WebLog("\n[SUCCESS] Connected via WiFiManager\n");
    WebLogf("[IP Address] : %s\n", WiFi.localIP().toString().c_str());
    WiFi.setSleep(false);
    // Only restart if the user actually configured new credentials via AP portal
    if (portalOpened) {
      delay(500);
      ESP.restart();
    }
    return true;
  }

  // Ensure AP is shut off and STA mode is restored after portal timeout
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WebLog("\n[INFO] Portal Timeout - Continuing in Offline Mode.\n");
  return false;
}

// ==========================================
// MDNS SERVER INIT
// ==========================================
void initMDNS() {
  MDNS.end();
  uint8_t mac[6];
  WiFi.macAddress(mac);
  snprintf(mdnsHostname, sizeof(mdnsHostname), "ledstudio-%02X%02X", mac[4], mac[5]);

  if (MDNS.begin(mdnsHostname)) {
    WebLogf("[mDNS] Responder started: http://%s.local\n", mdnsHostname);
    MDNS.addService("http", "tcp", 80);
  } else {
    WebLog("[mDNS] Error setting up MDNS responder!\n");
  }
}

// ==========================================
// /upload AUTH & SAFE SPIFFS HELPERS
// ==========================================
String sanitizeUploadPath(String raw) {
  raw.trim();
  int slash = raw.lastIndexOf('/');
  int bslash = raw.lastIndexOf('\\');
  int cut = (slash > bslash) ? slash : bslash;
  if (cut >= 0)
    raw = raw.substring(cut + 1);
  raw.trim();
  // SPIFFS max path length on ESP32 is 31 chars including leading '/'
  if (raw.isEmpty() || raw.indexOf("..") >= 0 || raw.length() > 30)
    return "";
  return String("/") + raw;
}

bool secureEquals(const char *a, const char *b) {
  if (!a || !b)
    return false;
  size_t la = strlen(a);
  size_t lb = strlen(b);
  size_t maxLen = (la > lb) ? la : lb;
  uint8_t diff = (uint8_t)(la ^ lb);
  for (size_t i = 0; i < maxLen; i++) {
    uint8_t ca = (i < la) ? (uint8_t)a[i] : 0;
    uint8_t cb = (i < lb) ? (uint8_t)b[i] : 0;
    diff |= (uint8_t)(ca ^ cb);
  }
  return diff == 0;
}

bool extractJsonString(const char *json, const char *key, String &out) {
  if (!json || !key)
    return false;
  char pattern[40];
  snprintf(pattern, sizeof(pattern), "\"%s\"", key);
  const char *p = strstr(json, pattern);
  if (!p)
    return false;
  p += strlen(pattern);
  while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')
    p++;
  if (*p != ':')
    return false;
  p++;
  while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')
    p++;
  if (*p != '"')
    return false;
  p++;
  out = "";
  while (*p && *p != '"') {
    if (*p == '\\' && *(p + 1))
      p++;
    out += *p++;
  }
  return (*p == '"');
}

bool verifyUploadCredentials(const String &user, const String &pass) {
  String cleanUser = user;
  cleanUser.trim();
  cleanUser.toLowerCase();
  String cleanPass = pass;
  cleanPass.trim();
  if (cleanUser.isEmpty() || cleanPass.isEmpty())
    return false;
  return secureEquals(cleanUser.c_str(), UPLOAD_ADMIN_ID) &&
         secureEquals(cleanPass.c_str(), UPLOAD_ADMIN_PASS);
}

void generateUploadSessionToken(IPAddress clientIp) {
  uint8_t raw[32];
  esp_fill_random(raw, sizeof(raw));
  static const char HEX_CHARS[] = "0123456789abcdef";
  for (int i = 0; i < 32; i++) {
    uploadSessionToken[i * 2] = HEX_CHARS[(raw[i] >> 4) & 0x0F];
    uploadSessionToken[i * 2 + 1] = HEX_CHARS[raw[i] & 0x0F];
  }
  uploadSessionToken[64] = '\0';
  uploadSessionIp = clientIp;
  uploadSessionLastSeenMs = millis();
}

void invalidateUploadSession() {
  memset(uploadSessionToken, 0, sizeof(uploadSessionToken));
  uploadSessionIp = IPAddress(0, 0, 0, 0);
  uploadSessionLastSeenMs = 0;
}

bool isUploadRequestAuthorized(AsyncWebServerRequest *req) {
  if (!req || !uploadAuthMutex)
    return false;
  if (!req->hasHeader("X-Upload-Token"))
    return false;
  String hdr = req->getHeader("X-Upload-Token")->value();
  if (hdr.length() != 64)
    return false;

  bool ok = false;
  if (xSemaphoreTake(uploadAuthMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    if (!uploadAuthLocked && uploadSessionToken[0] != '\0') {
      bool expired = (millis() - uploadSessionLastSeenMs) > UPLOAD_SESSION_TTL_MS;
      bool ipMatch = (req->client() && req->client()->remoteIP() == uploadSessionIp);
      if (!expired && ipMatch && secureEquals(uploadSessionToken, hdr.c_str())) {
        uploadSessionLastSeenMs = millis();
        ok = true;
      } else if (expired) {
        invalidateUploadSession();
      }
    }
    xSemaphoreGive(uploadAuthMutex);
  }
  return ok;
}

void handleSmallJsonBody(AsyncWebServerRequest *req, uint8_t *data, size_t len,
                         size_t index, size_t total) {
  if (index == 0) {
    SmallJsonBody *buf = new (std::nothrow) SmallJsonBody();
    req->_tempObject = buf;
    req->onDisconnect([req]() {
      if (req->_tempObject) {
        delete static_cast<SmallJsonBody *>(req->_tempObject);
        req->_tempObject = nullptr;
      }
    });
    if (buf && total > MAX_SMALL_JSON_BYTES) {
      buf->overflow = true;
    }
  }

  SmallJsonBody *buf = static_cast<SmallJsonBody *>(req->_tempObject);
  if (!buf || buf->overflow)
    return;

  if (buf->len + len > MAX_SMALL_JSON_BYTES) {
    buf->overflow = true;
    return;
  }

  memcpy(buf->data + buf->len, data, len);
  buf->len += len;
  buf->data[buf->len] = '\0';
}

void abortFsFileUploadIfOwner(AsyncWebServerRequest *req) {
  if (!fsMutex)
    return;
  if (xSemaphoreTake(fsMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
    if (fsUploadSession.active && fsUploadSession.owner == req) {
      if (fsUploadSession.file)
        fsUploadSession.file.close();
      if (spiffsMounted && fsUploadSession.fileOpened && !fsUploadSession.completed &&
          fsUploadSession.path[0] != '\0' && SPIFFS.exists(fsUploadSession.path)) {
        SPIFFS.remove(fsUploadSession.path);
      }
      fsUploadSession.active = false;
      fsUploadSession.owner = nullptr;
      fsUploadSession.fileOpened = false;
    }
    xSemaphoreGive(fsMutex);
  }
}

void handleFsFileUploadChunk(AsyncWebServerRequest *req, const String &filename,
                             size_t index, uint8_t *data, size_t len, bool final) {
  if (!fsMutex)
    return;

  if (index == 0) {
    if (!isUploadRequestAuthorized(req))
      return;
    if (xSemaphoreTake(fsMutex, pdMS_TO_TICKS(1000)) != pdTRUE)
      return;

    if (fsUploadSession.active) {
      xSemaphoreGive(fsMutex);
      return;
    }

    fsUploadSession.active = true;
    fsUploadSession.owner = req;
    fsUploadSession.bytesWritten = 0;
    fsUploadSession.fileOpened = false;
    fsUploadSession.ok = false;
    fsUploadSession.completed = false;
    fsUploadSession.path[0] = '\0';
    fsUploadSession.errorMsg[0] = '\0';

    req->onDisconnect([req]() {
      abortFsFileUploadIfOwner(req);
    });

    String cleanPath = sanitizeUploadPath(filename);
    if (!spiffsMounted) {
      strlcpy(fsUploadSession.errorMsg, "SPIFFS not mounted", sizeof(fsUploadSession.errorMsg));
    } else if (ESP.getFreeHeap() < MIN_FREE_HEAP_FOR_UPLOAD) {
      strlcpy(fsUploadSession.errorMsg, "Low memory - retry shortly", sizeof(fsUploadSession.errorMsg));
    } else if (cleanPath.isEmpty()) {
      strlcpy(fsUploadSession.errorMsg, "Invalid or too-long filename (max 30 chars)", sizeof(fsUploadSession.errorMsg));
    } else {
      strlcpy(fsUploadSession.path, cleanPath.c_str(), sizeof(fsUploadSession.path));
      if (SPIFFS.exists(fsUploadSession.path))
        SPIFFS.remove(fsUploadSession.path);
      fsUploadSession.file = SPIFFS.open(fsUploadSession.path, "w");
      if (!fsUploadSession.file) {
        strlcpy(fsUploadSession.errorMsg, "Failed to create file in SPIFFS", sizeof(fsUploadSession.errorMsg));
      } else {
        fsUploadSession.fileOpened = true;
        fsUploadSession.ok = true;
      }
    }
    xSemaphoreGive(fsMutex);
  }

  if (len > 0) {
    if (xSemaphoreTake(fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
      if (fsUploadSession.active && fsUploadSession.owner == req && fsUploadSession.ok && fsUploadSession.file) {
        size_t written = fsUploadSession.file.write(data, len);
        fsUploadSession.bytesWritten += written;
        if (written != len) {
          fsUploadSession.ok = false;
          strlcpy(fsUploadSession.errorMsg, "Flash write failed (SPIFFS full)", sizeof(fsUploadSession.errorMsg));
        }
      }
      xSemaphoreGive(fsMutex);
    }
  }

  if (final) {
    if (xSemaphoreTake(fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
      if (fsUploadSession.active && fsUploadSession.owner == req) {
        if (fsUploadSession.file) {
          fsUploadSession.file.flush();
          fsUploadSession.file.close();
          fsUploadSession.completed = fsUploadSession.ok;
        }
        if (!fsUploadSession.ok && fsUploadSession.fileOpened && fsUploadSession.path[0] != '\0' && SPIFFS.exists(fsUploadSession.path)) {
          SPIFFS.remove(fsUploadSession.path);
        }
        if (spiffsMounted) {
          updateSpiffsStatsCache();
        }
        WebLogf("[UPLOAD] %s -> %s (%u B)\n",
                fsUploadSession.ok ? "OK" : "FAIL",
                fsUploadSession.path,
                (unsigned)fsUploadSession.bytesWritten);
      }
      xSemaphoreGive(fsMutex);
    }
  }
}

// ==========================================
// ASYNC HTTP SERVER ROUTING
// ==========================================
void setupWebServer() {

  server.addHandler(&wsTerminal);

  auto handleIndex = [](AsyncWebServerRequest *request) {
    if (ESP.getFreeHeap() < 12000) {
      request->send(503, "text/plain", "Low memory");
      return;
    }

    bool clientAcceptsGzip = request->hasHeader("Accept-Encoding") &&
                             request->getHeader("Accept-Encoding")->value().indexOf("gzip") >= 0;

    if (spiffsMounted && clientAcceptsGzip && SPIFFS.exists("/index.html.gz")) {
      AsyncWebServerResponse *res = request->beginResponse(SPIFFS, "/index.html.gz", "text/html");
      res->addHeader("Content-Encoding", "gzip");
      res->addHeader("Cache-Control", "no-store");
      request->send(res);
      return;
    }

    if (spiffsMounted && SPIFFS.exists("/index.html")) {
      AsyncWebServerResponse *res = request->beginResponse(SPIFFS, "/index.html", "text/html");
      res->addHeader("Cache-Control", "no-store");
      request->send(res);
      return;
    }

    WebLog("[HTTP] /index.html missing -> redirecting to /upload\n");
    request->redirect("/upload");
  };

  server.on("/", WebRequestMethod::HTTP_GET, handleIndex);
  server.on("/index.html", WebRequestMethod::HTTP_GET, handleIndex);
  server.serveStatic("/icon.svg", SPIFFS, "/icon.svg").setCacheControl("max-age=604800");

  // --- Built-in Wireless Flash Uploader (/upload) ---
  server.on("/upload", WebRequestMethod::HTTP_GET, [](AsyncWebServerRequest *req) {
    size_t totalLen = sizeof(UPLOAD_HTML) - 1;
    AsyncWebServerResponse *res = req->beginChunkedResponse(
        "text/html",
        [totalLen](uint8_t *buffer, size_t maxLen, size_t index) -> size_t {
          if (index >= totalLen)
            return 0;
          size_t toCopy = totalLen - index;
          if (toCopy > maxLen)
            toCopy = maxLen;
          memcpy_P(buffer, UPLOAD_HTML + index, toCopy);
          return toCopy;
        });
    res->addHeader("Cache-Control", "no-store");
    req->send(res);
  });

  // --- GET /api/upload-auth/status ---
  server.on("/api/upload-auth/status", WebRequestMethod::HTTP_GET, [](AsyncWebServerRequest *req) {
    bool locked = false;
    uint8_t failed = 0;
    if (uploadAuthMutex && xSemaphoreTake(uploadAuthMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
      locked = uploadAuthLocked;
      failed = uploadAuthFailedAttempts;
      xSemaphoreGive(uploadAuthMutex);
    }
    uint8_t rem = (failed >= UPLOAD_AUTH_MAX_ATTEMPTS) ? 0 : (UPLOAD_AUTH_MAX_ATTEMPTS - failed);
    char json[128];
    snprintf(json, sizeof(json),
             "{\"locked\":%s,\"failedAttempts\":%u,\"remainingAttempts\":%u}",
             locked ? "true" : "false", failed, rem);
    AsyncWebServerResponse *res = req->beginResponse(200, "application/json", json);
    res->addHeader("Cache-Control", "no-store");
    req->send(res);
  });

  // --- POST /api/upload-auth/login ---
  server.on(
      "/api/upload-auth/login", WebRequestMethod::HTTP_POST,
      [](AsyncWebServerRequest *req) {
        SmallJsonBody *buf = static_cast<SmallJsonBody *>(req->_tempObject);
        String user, pass;
        if (buf && !buf->overflow && buf->len > 0) {
          extractJsonString(buf->data, "username", user);
          extractJsonString(buf->data, "password", pass);
        }
        if (buf) {
          delete buf;
          req->_tempObject = nullptr;
        }

        bool alreadyLocked = false;
        if (uploadAuthMutex && xSemaphoreTake(uploadAuthMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
          alreadyLocked = uploadAuthLocked;
          xSemaphoreGive(uploadAuthMutex);
        }
        if (alreadyLocked) {
          req->send(423, "application/json",
                    "{\"ok\":false,\"locked\":true,\"remainingAttempts\":0,"
                    "\"error\":\"Locked after 3 failed attempts. Fresh hardware restart required.\"}");
          return;
        }

        bool valid = verifyUploadCredentials(user, pass);
        int httpCode = 401;
        char json[220];
        json[0] = '\0';

        if (uploadAuthMutex && xSemaphoreTake(uploadAuthMutex, pdMS_TO_TICKS(300)) == pdTRUE) {
          if (valid) {
            uploadAuthFailedAttempts = 0;
            IPAddress ip = req->client() ? req->client()->remoteIP() : IPAddress(0, 0, 0, 0);
            generateUploadSessionToken(ip);
            snprintf(json, sizeof(json), "{\"ok\":true,\"token\":\"%s\"}", uploadSessionToken);
            httpCode = 200;
          } else {
            if (uploadAuthFailedAttempts < UPLOAD_AUTH_MAX_ATTEMPTS)
              uploadAuthFailedAttempts++;
            if (uploadAuthFailedAttempts >= UPLOAD_AUTH_MAX_ATTEMPTS) {
              uploadAuthLocked = true;
              invalidateUploadSession();
            }
            uint8_t rem = (uploadAuthFailedAttempts >= UPLOAD_AUTH_MAX_ATTEMPTS)
                              ? 0
                              : (UPLOAD_AUTH_MAX_ATTEMPTS - uploadAuthFailedAttempts);
            snprintf(json, sizeof(json),
                     "{\"ok\":false,\"locked\":%s,\"remainingAttempts\":%u,\"error\":\"%s\"}",
                     uploadAuthLocked ? "true" : "false", rem,
                     uploadAuthLocked ? "Maximum attempts reached. Fresh hardware restart required."
                                      : "Invalid admin username or password");
            httpCode = uploadAuthLocked ? 423 : 401;
          }
          xSemaphoreGive(uploadAuthMutex);
        }

        AsyncWebServerResponse *res = req->beginResponse(httpCode, "application/json", json);
        res->addHeader("Cache-Control", "no-store");
        req->send(res);
      },
      nullptr, handleSmallJsonBody);

  // --- POST /api/upload-auth/logout ---
  server.on("/api/upload-auth/logout", WebRequestMethod::HTTP_POST, [](AsyncWebServerRequest *req) {
    if (isUploadRequestAuthorized(req) && uploadAuthMutex && xSemaphoreTake(uploadAuthMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
      invalidateUploadSession();
      xSemaphoreGive(uploadAuthMutex);
    }
    req->send(200, "application/json", "{\"ok\":true}");
  });

  // --- POST /api/fs/reboot ---
  server.on("/api/fs/reboot", WebRequestMethod::HTTP_POST, [](AsyncWebServerRequest *req) {
    if (!isUploadRequestAuthorized(req)) {
      req->send(401, "application/json", "{\"ok\":false,\"error\":\"Unauthorized\"}");
      return;
    }
    req->send(200, "application/json", "{\"ok\":true,\"msg\":\"Restarting...\"}");
    sysRestartReq = true;
  });

  // --- GET /api/fs/list ---
  server.on("/api/fs/list", WebRequestMethod::HTTP_GET, [](AsyncWebServerRequest *req) {
    if (!isUploadRequestAuthorized(req)) {
      req->send(401, "application/json", "{\"ok\":false,\"error\":\"Unauthorized\"}");
      return;
    }
    uint32_t totalB = spiffsMounted ? SPIFFS.totalBytes() : 0;
    uint32_t usedB = spiffsMounted ? SPIFFS.usedBytes() : 0;
    uint32_t freeB = (totalB > usedB) ? (totalB - usedB) : 0;

    AsyncResponseStream *res = req->beginResponseStream("application/json");
    res->addHeader("Cache-Control", "no-store");
    res->printf("{\"board\":\"ESP32-Dev\",\"fsType\":\"%s\",\"usedBytes\":%lu,\"totalBytes\":%lu,\"freeBytes\":%lu,\"freeHeap\":%lu,\"files\":[",
                spiffsMounted ? "SPIFFS" : "UNMOUNTED",
                (unsigned long)usedB, (unsigned long)totalB,
                (unsigned long)freeB, (unsigned long)ESP.getFreeHeap());

    bool first = true;
    if (spiffsMounted && fsMutex && xSemaphoreTake(fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
      File root = SPIFFS.open("/");
      if (root) {
        for (File f = root.openNextFile(); f; f = root.openNextFile()) {
          if (f.isDirectory())
            continue;
          String name = String(f.name());
          if (!name.startsWith("/"))
            name = String("/") + name;
          name.replace("\\", "\\\\");
          name.replace("\"", "\\\"");
          if (!first)
            res->print(",");
          first = false;
          res->printf("{\"name\":\"%s\",\"size\":%lu}", name.c_str(), (unsigned long)f.size());
        }
        root.close();
      }
      xSemaphoreGive(fsMutex);
    }
    res->print("]}");
    req->send(res);
  });

  // --- POST /api/fs/upload ---
  server.on(
      "/api/fs/upload", WebRequestMethod::HTTP_POST,
      [](AsyncWebServerRequest *req) {
        if (!isUploadRequestAuthorized(req)) {
          req->send(401, "application/json", "{\"ok\":false,\"error\":\"Unauthorized\"}");
          return;
        }
        bool ok = false;
        size_t bytes = 0;
        char path[40] = "";
        char err[72] = "";

        if (fsMutex && xSemaphoreTake(fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
          if (fsUploadSession.active && fsUploadSession.owner == req) {
            if (fsUploadSession.file) {
              fsUploadSession.file.flush();
              fsUploadSession.file.close();
            }
            ok = fsUploadSession.ok;
            bytes = fsUploadSession.bytesWritten;
            strlcpy(path, fsUploadSession.path, sizeof(path));
            strlcpy(err, fsUploadSession.errorMsg, sizeof(err));
            fsUploadSession.active = false;
            fsUploadSession.owner = nullptr;
            fsUploadSession.fileOpened = false;
          } else {
            strlcpy(err, "No file received or uploader busy", sizeof(err));
          }
          xSemaphoreGive(fsMutex);
        } else {
          strlcpy(err, "Storage busy", sizeof(err));
        }

        char json[192];
        if (ok) {
          if (strcmp(path, CONFIG_FILE) == 0) {
            configUpdated = true; // Auto-reload LED Matrix if /config.json was uploaded
          } else {
            triggerStatusBlink(2, 0.1);
            triggerConfigBeep();
          }
          snprintf(json, sizeof(json), "{\"ok\":true,\"path\":\"%s\",\"bytes\":%lu}", path, (unsigned long)bytes);
        } else {
          snprintf(json, sizeof(json), "{\"ok\":false,\"error\":\"%s\"}", err[0] ? err : "Upload failed");
        }
        AsyncWebServerResponse *res = req->beginResponse(ok ? 200 : 500, "application/json", json);
        res->addHeader("Cache-Control", "no-store");
        req->send(res);
      },
      handleFsFileUploadChunk);

  // --- POST /api/fs/delete?path=/filename ---
  server.on("/api/fs/delete", WebRequestMethod::HTTP_POST, [](AsyncWebServerRequest *req) {
    if (!isUploadRequestAuthorized(req)) {
      req->send(401, "application/json", "{\"ok\":false,\"error\":\"Unauthorized\"}");
      return;
    }
    if (!spiffsMounted || !req->hasParam("path")) {
      req->send(400, "application/json", "{\"ok\":false,\"error\":\"Missing path\"}");
      return;
    }
    String p = sanitizeUploadPath(req->getParam("path")->value());
    if (p.isEmpty()) {
      req->send(400, "application/json", "{\"ok\":false,\"error\":\"Invalid path\"}");
      return;
    }

    bool removed = false;
    if (fsMutex && xSemaphoreTake(fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
      if (SPIFFS.exists(p.c_str())) {
        removed = SPIFFS.remove(p.c_str());
        updateSpiffsStatsCache();
      }
      xSemaphoreGive(fsMutex);
    }

    if (removed) {
      triggerStatusBlink(2, 0.1);
      triggerConfigBeep();
      req->send(200, "application/json", "{\"ok\":true}");
    } else {
      req->send(404, "application/json", "{\"ok\":false,\"error\":\"File not found\"}");
    }
  });

  server.on("/api/matrix/config", WebRequestMethod::HTTP_GET, [](AsyncWebServerRequest *request) {
    if (SPIFFS.exists(CONFIG_FILE)) {
      AsyncWebServerResponse *res = request->beginResponse(SPIFFS, CONFIG_FILE, "application/json");
      res->addHeader("Cache-Control", "no-cache, no-store, must-revalidate");
      request->send(res);
    } else {
      request->send(200, "application/json", "{\"scenes\":[]}");
    }
  });

  server.on(
      "/api/matrix/config",
      WebRequestMethod::HTTP_POST,
      [](AsyncWebServerRequest *request) {
        bool ok = false;
        if (fsMutex && xSemaphoreTake(fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
          if (cfgUploadSession.active && cfgUploadSession.owner == request) {
            ok = cfgUploadSession.ok;
            if (cfgUploadSession.file)
              cfgUploadSession.file.close();
            cfgUploadSession.active = false;
            cfgUploadSession.owner = nullptr;
          }
          xSemaphoreGive(fsMutex);
        }
        if (ok) {
          configUpdated = true;
          request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Saved to Flash\"}");
        } else {
          request->send(500, "application/json", "{\"status\":\"error\",\"message\":\"Flash write failed or busy\"}");
        }
      },
      nullptr,
      [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
        if (!fsMutex || !spiffsMounted)
          return;

        if (index == 0) {
          if (xSemaphoreTake(fsMutex, pdMS_TO_TICKS(1000)) != pdTRUE)
            return;
          if (cfgUploadSession.active || fsUploadSession.active) {
            xSemaphoreGive(fsMutex);
            return;
          }
          cfgUploadSession.active = true;
          cfgUploadSession.owner = request;
          cfgUploadSession.ok = false;

          request->onDisconnect([request]() {
            if (fsMutex && xSemaphoreTake(fsMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
              if (cfgUploadSession.active && cfgUploadSession.owner == request) {
                if (cfgUploadSession.file)
                  cfgUploadSession.file.close();
                if (!cfgUploadSession.ok && SPIFFS.exists("/config.tmp")) {
                  SPIFFS.remove("/config.tmp");
                }
                cfgUploadSession.active = false;
                cfgUploadSession.owner = nullptr;
              }
              xSemaphoreGive(fsMutex);
            }
          });

          if (SPIFFS.exists("/config.tmp"))
            SPIFFS.remove("/config.tmp");
          cfgUploadSession.file = SPIFFS.open("/config.tmp", "w");
          if (cfgUploadSession.file)
            cfgUploadSession.ok = true;
          xSemaphoreGive(fsMutex);
        }

        if (len > 0) {
          if (xSemaphoreTake(fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
            if (cfgUploadSession.active && cfgUploadSession.owner == request && cfgUploadSession.ok && cfgUploadSession.file) {
              if (cfgUploadSession.file.write(data, len) != len) {
                cfgUploadSession.ok = false;
              }
            }
            xSemaphoreGive(fsMutex);
          }
        }

        if (index + len >= total) {
          if (xSemaphoreTake(fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
            if (cfgUploadSession.active && cfgUploadSession.owner == request) {
              if (cfgUploadSession.file) {
                cfgUploadSession.file.flush();
                cfgUploadSession.file.close();
              }
              if (cfgUploadSession.ok) {
                if (SPIFFS.exists(CONFIG_FILE))
                  SPIFFS.remove(CONFIG_FILE);
                cfgUploadSession.ok = SPIFFS.rename("/config.tmp", CONFIG_FILE);
                updateSpiffsStatsCache();
                Serial.printf("\n[SPIFFS] Streamed %u bytes to %s\n", (unsigned)total, CONFIG_FILE);
              } else if (SPIFFS.exists("/config.tmp")) {
                SPIFFS.remove("/config.tmp");
              }
            }
            xSemaphoreGive(fsMutex);
          }
        }
      });

  // ==========================================
  // SYSTEM HEALTH & TELEMETRY REST ENDPOINT
  // ==========================================
  server.on("/api/system/status", WebRequestMethod::HTTP_GET, [](AsyncWebServerRequest *request) {
    // --- FIX 1: Protect ESP32 from crashing. If heap gets dangerously low, reject the request. ---
    if (ESP.getFreeHeap() < 15000) {
      request->send(503, "text/plain", "Low Memory - Dropping Request");
      return;
    }

#if ARDUINOJSON_VERSION_MAJOR >= 7
    JsonDocument doc;
#else
    DynamicJsonDocument doc(512);
#endif

    // 1. CPU Frequency & Core Temperature
    doc["cpu_mhz"] = ESP.getCpuFreqMHz();
    doc["cpu_temp"] = round(temperatureRead() * 10.0) / 10.0; // Built-in internal sensor (°C)

    // 2. RAM (Heap) in Bytes
    uint32_t totalRam = ESP.getHeapSize();
    uint32_t freeRam = ESP.getFreeHeap();
    doc["ram_total"] = totalRam;
    doc["ram_used"] = totalRam - freeRam;

    // 3. SPIFFS Storage in Bytes (Served instantly from RAM cache)
    doc["spiffs_total"] = cachedSpiffsTotal;
    doc["spiffs_used"] = cachedSpiffsUsed;

    // 4. WiFi Link Quality
    bool wifiConnected = (WiFi.status() == WL_CONNECTED);
    doc["wifi_ssid"] = wifiConnected ? WiFi.SSID() : "Disconnected";
    doc["wifi_rssi"] = wifiConnected ? WiFi.RSSI() : 0;

    String res;
    serializeJson(doc, res);

    // --- FIX 2: Explicitly set "Connection: close" so the browser doesn't hold TCP sockets open in the background ---
    AsyncWebServerResponse *response = request->beginResponse(200, "application/json", res);
    response->addHeader("Connection", "close");
    request->send(response);
  });

  // ==========================================
  // SYSTEM ACTIONS (RESTART & FORGET WIFI)
  // ==========================================
  server.on("/api/system/restart", WebRequestMethod::HTTP_POST, [](AsyncWebServerRequest *request) {
    if (uploadAuthLocked) {
      request->send(423, "application/json", "{\"status\":\"locked\",\"error\":\"Physical hardware restart required\"}");
      return;
    }
    request->send(200, "application/json", "{\"status\":\"ok\"}");
    sysRestartReq = true;
  });

  server.on("/api/system/forget-wifi", WebRequestMethod::HTTP_POST, [](AsyncWebServerRequest *request) {
    if (uploadAuthLocked) {
      request->send(423, "application/json", "{\"status\":\"locked\",\"error\":\"Physical hardware restart required\"}");
      return;
    }
    request->send(200, "application/json", "{\"status\":\"ok\"}");
    sysForgetWifiReq = true;
  });

  server.on("/api/system/factory-reset", WebRequestMethod::HTTP_POST, [](AsyncWebServerRequest *request) {
    if (uploadAuthLocked) {
      request->send(423, "application/json", "{\"status\":\"locked\",\"error\":\"Physical hardware restart required\"}");
      return;
    }
    request->send(200, "application/json", "{\"status\":\"ok\"}");
    sysFactoryResetReq = true;
  });

  server.begin();
  WebLog("[HTTP] AsyncWebServer online.\n");
}

// ==========================================
// RUNTIME WIFI SUPERVISOR
// ==========================================
void checkWiFiAndStartServer() {
  static unsigned long lastCheck = 0;
  static unsigned long lastReconnectAttempt = 0;
  static bool wasConnected = (WiFi.status() == WL_CONNECTED);

  if (millis() - lastCheck < 3000)
    return;
  lastCheck = millis();

  bool isConnected = (WiFi.status() == WL_CONNECTED);

  if (isConnected && !wasConnected) {
    WiFi.setSleep(false);
    WebLog("\n [WiFi] Reconnected!\n");
    WebLogf("[WiFi] IP: %s\n", WiFi.localIP().toString().c_str());
    initMDNS();
    sntp_restart();
    wasConnected = true;
  }

  if (!isConnected && wasConnected) {
    WebLog("\n[WiFi] Disconnected! Background reconnect active.\n");
    wasConnected = false;
    lastReconnectAttempt = millis(); // Start 15s grace timer before forcing hard reset
  }

  if (!isConnected) {
    if (millis() - lastReconnectAttempt > 15000) {
      lastReconnectAttempt = millis();
      WebLog("[WiFi] Reconnect trigger...\n");
      WiFi.disconnect();
      WiFi.begin();
    }
  }
}

// Helper to scroll a message across the full display and wait until finished
void scrollStartupText(const char *msg, uint16_t speed = 30) {
  static char textBuf[64];
  strncpy(textBuf, msg, sizeof(textBuf) - 1);
  textBuf[sizeof(textBuf) - 1] = '\0';

  P.setZone(0, 0, MAX_DEVICES - 1);
  P.setFont(0, customThinFont);
  // PA_SCROLL_LEFT scrolls text into the matrix from the right and exits to the left
  P.displayZoneText(0, textBuf, PA_LEFT, speed, 0, PA_SCROLL_LEFT, PA_SCROLL_LEFT);
  P.displayReset(0);

  while (!P.getZoneStatus(0)) {
    P.displayAnimate();
    delay(10);
  }
  P.displayClear(0);
}

// ==========================================
// BUZZER STATE MACHINE
// ==========================================
void triggerConfigBeep() {
  doubleBeeping = true;
  beepCount = 0;
  lastBeepToggle = millis();
  isBuzzerOn = true;
  digitalWrite(BUZZER_PIN, HIGH);
}

void checkHourlyChimeStatus() {
  hourlyChimeEnabled = false;
  for (uint8_t z = 0; z < activeZoneCount; z++) {
    if (!zones[z].inUse || zones[z].sceneCount == 0)
      continue;
    for (uint8_t i = 0; i < zones[z].sceneCount; i++) {
      uint8_t sIdx = zones[z].sceneList[i];
      if (scenes[sIdx].rawMessage.indexOf("{HBEEP}") >= 0) {
        hourlyChimeEnabled = true;
        WebLog("[Buzzer] Hourly Chime ENABLED by playlist.\n");
        return;
      }
    }
  }
  WebLog("[Buzzer] Hourly Chime Disabled (No {HBEEP} found).\n");
}

void handleBuzzer() {
  unsigned long currentMillis = millis();

  // 1. Handle Config Double-Beep (100ms on/off)
  if (doubleBeeping) {
    if (currentMillis - lastBeepToggle >= 100) {
      lastBeepToggle = currentMillis;
      isBuzzerOn = !isBuzzerOn;
      digitalWrite(BUZZER_PIN, isBuzzerOn ? HIGH : LOW);

      if (!isBuzzerOn) {
        beepCount++;
        if (beepCount >= 2)
          doubleBeeping = false; // Stop after 2 beeps
      }
    }
    return;
  }

  // 2. Handle Hourly Chime Shutoff (Rollover-safe)
  if (isBuzzerOn && (currentMillis - buzzerStartTime >= 2000)) {
    digitalWrite(BUZZER_PIN, LOW);
    isBuzzerOn = false;
  }

  // 3. Trigger Hourly Chime precisely at XX:00:00
  static int lastChimeHour = -1;
  if (hourlyChimeEnabled && !isBuzzerOn) {
    time_t now = time(nullptr);
    struct tm t;
    if (localtime_r(&now, &t)) {
      if (t.tm_min == 0 && t.tm_sec == 0 && t.tm_hour != lastChimeHour) {
        lastChimeHour = t.tm_hour;
        isBuzzerOn = true;
        digitalWrite(BUZZER_PIN, HIGH);
        buzzerStartTime = currentMillis; // Beep for 2 seconds
      }
    }
  }
}

// ==========================================
// SETUP
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(100);

  fsMutex = xSemaphoreCreateMutex();
  uploadAuthMutex = xSemaphoreCreateMutex();

  scenes = new SceneConfig[MAX_SCENES];
  zones = new ZoneConfig[MAX_ZONES];
  playlists = new PlaylistConfig[MAX_PLAYLISTS];

  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, LOW);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  WebLog("\n==============================\n");
  WebLog("ESP32 LED Matrix + Music Sync\n");
  WebLog("==============================\n");

  buildCustomBoldFont();

  spiffsMounted = SPIFFS.begin(true, "/spiffs", 10);
  if (!spiffsMounted) {
    WebLog("[FS] SPIFFS mount failed!\n");
  } else {
    updateSpiffsStatsCache();
    WebLog("[FS] SPIFFS mounted successfully.\n");
  }

  delay(250);

  Wire.begin(21, 22);
  Wire.setTimeOut(150); // Abort I2C operations if locked for more than 150ms

  // AHT10 Init...
  if (aht.begin()) {
    WebLog("[Sensor] AHT10 found & initialized.\n");
    ahtFound = true;
  } else {
    WebLog("[Sensor] AHT10 not found. Defaulting to virtual readings.\n");
  }

  // BH1750 Init
  if (lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE)) {
    WebLog("[Sensor] BH1750 found & initialized (Continuous Mode).\n");
    bh1750Found = true;
  } else {
    WebLog("[Sensor] BH1750 not found. Falling back to Manual Brightness.\n");
    bh1750Found = false;
  }

  if (SPIFFS.exists(CONFIG_FILE)) {
    File file = SPIFFS.open(CONFIG_FILE, "r");
    if (file) {
#if ARDUINOJSON_VERSION_MAJOR >= 7
      JsonDocument filter;
      JsonDocument tempDoc;
#else
      StaticJsonDocument<128> filter;
      DynamicJsonDocument tempDoc(1024);
#endif
      // Only parse the "matrix" object at boot (ignores huge scene lists)
      filter["matrix"]["modules"] = true;
      filter["matrix"]["hardware_type"] = true;

      if (!deserializeJson(tempDoc, file, DeserializationOption::Filter(filter))) {
        if (tempDoc["matrix"]["modules"]) {
          MAX_DEVICES = constrain(tempDoc["matrix"]["modules"].as<uint8_t>(), 1, MAX_SUPPORTED_DEVICES);
        }
        const char *hw = tempDoc["matrix"]["hardware_type"] | "FC16_HW";
        strlcpy(hardwareTypeStr, hw, sizeof(hardwareTypeStr));
        HARDWARE_TYPE = parseHardwareType(hardwareTypeStr);
      }
      file.close();
    }
  }

  P_ptr = new MD_Parola(HARDWARE_TYPE, CS_PIN, MAX_DEVICES);
  P.begin(MAX_ZONES);
  P.setFont(customThinFont);
  P.setIntensity(12);
  P.setSpriteData(pacman1, W_PMAN1, F_PMAN1, pacman2, W_PMAN2, F_PMAN2);
  P.displayClear();

  pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);

  // <-- NEW: Initialize Preferences and check mode -->
  preferences.begin("system", false);
  isOfflineMode = preferences.getBool("offline", false); // Default false = Online Mode

  if (isOfflineMode) {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    WebLog("\n[SYSTEM] Booting in OFFLINE MODE. Network disabled.\n");
    scrollStartupText("OFFLINE MODE");

    // Set a fallback time so text templates using {HH}:{mm} don't crash or show 1970
    struct tm tmFallback = {0};
    tmFallback.tm_year = 2026 - 1900;
    tmFallback.tm_mon = 0;
    tmFallback.tm_mday = 1;
    tmFallback.tm_hour = 12;
    time_t tFallback = mktime(&tmFallback);
    struct timeval tvFallback = {.tv_sec = tFallback, .tv_usec = 0};
    settimeofday(&tvFallback, nullptr);

  } else {
    WebLog("\n[SYSTEM] Booting in ONLINE MODE. Starting network...\n");
    if (connectToSavedWiFi()) {
      initMDNS();

      // 1. Scroll IP Address (Right-to-Left)
      String ipMsg = "IP: " + WiFi.localIP().toString();
      scrollStartupText(ipMsg.c_str());

      // 2. Scroll mDNS Address (Right-to-Left)
      String mdnsMsg = "http://" + String(mdnsHostname) + ".local";
      scrollStartupText(mdnsMsg.c_str());
    }

    initNTP();
    setupWebServer();

    if (WiFi.status() == WL_CONNECTED) {
      WebLogf("[UPLOAD] Flash Uploader: http://%s/upload\n", WiFi.localIP().toString().c_str());
    }
  }

  loadConfiguration(); // This runs for both modes!
}

// ==========================================
// MAIN LOOP
// ==========================================
void loop() {
  // ==========================================
  // BOOT BUTTON 10-SEC HOLD TO TOGGLE MODE
  // ==========================================
  if (digitalRead(BOOT_BUTTON_PIN) == LOW) {
    if (!bootButtonPressed) {
      bootButtonPressed = true;
      bootButtonPressTime = millis();
    } else if (millis() - bootButtonPressTime >= 10000) {
      // 10 seconds held! Toggle the mode
      isOfflineMode = !isOfflineMode;
      preferences.putBool("offline", isOfflineMode);

      WebLogf("\n[SYSTEM] Mode Switched to %s. Restarting...\n", isOfflineMode ? "OFFLINE" : "ONLINE");

      // 1. Stop any background LED blink timer so it cannot turn off the LED during delay(3000)
      stopStatusBlink();

      // 2. Feedback for 3 seconds:
      // Online -> Offline (isOfflineMode == true)  : Only Buzzer HIGH, LED LOW
      // Offline -> Online (isOfflineMode == false) : Both Buzzer HIGH and LED HIGH
      digitalWrite(BUZZER_PIN, HIGH);
      digitalWrite(STATUS_LED_PIN, isOfflineMode ? LOW : HIGH);

      delay(3000); // Hold both for the exact same 3 seconds

      digitalWrite(BUZZER_PIN, LOW);
      digitalWrite(STATUS_LED_PIN, LOW);

      ESP.restart(); // Reboot into the new mode
    }
  } else {
    bootButtonPressed = false; // Reset timer if button is released early
  }

  if (detachBlinkReq) {
    detachBlinkReq = false;
    blinkTicker.detach();
  }

  // ==========================================
  if (sysRestartReq) {
    WebLog("\n[SYSTEM] Restarting device via web request...\n");

    // 1 Long Beep (1000ms total) while HTTP response sends
    digitalWrite(BUZZER_PIN, HIGH);
    delay(1000);
    digitalWrite(BUZZER_PIN, LOW);

    MDNS.end();
    SPIFFS.end();
    delay(100);
    ESP.restart();
  }

  if (sysForgetWifiReq) {
    WebLog("\n[SYSTEM] Erasing WiFi credentials & restarting...\n");
    WiFiManager wm;
    wm.resetSettings();          // Erase WiFiManager NVS config
    WiFi.disconnect(true, true); // Erase core ESP32 WiFi credentials

    // 2 Fast Beeps (1000ms total to allow HTTP response)
    digitalWrite(BUZZER_PIN, HIGH);
    delay(150);
    digitalWrite(BUZZER_PIN, LOW);
    delay(150);
    digitalWrite(BUZZER_PIN, HIGH);
    delay(150);
    digitalWrite(BUZZER_PIN, LOW);
    delay(550);

    MDNS.end();
    SPIFFS.end();
    ESP.restart(); // Will reboot straight into the AP Portal Mode
  }

  if (sysFactoryResetReq) {
    WebLog("\n========================================\n");
    WebLog("[SYSTEM] CRITICAL: FACTORY RESET INITIATED\n");
    WebLog("========================================\n");

    // 1. Safely delete ONLY the configuration file, leaving HTML/UI intact
    WebLog("-> Erasing user settings (/config.json)...\n");
    if (fsMutex && xSemaphoreTake(fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
      if (SPIFFS.exists(CONFIG_FILE)) {
        SPIFFS.remove(CONFIG_FILE);
      }
      xSemaphoreGive(fsMutex);
    }

    // 2. Erase WiFi credentials
    WebLog("-> Erasing WiFi configurations...\n");
    WiFiManager wm;
    wm.resetSettings();
    WiFi.disconnect(true, true);

    WebLog("-> Wipe complete. Rebooting to factory defaults...\n");

    // 3 Fast Warning Beeps (1000ms total)
    for (int i = 0; i < 3; i++) {
      digitalWrite(BUZZER_PIN, HIGH);
      delay(100);
      digitalWrite(BUZZER_PIN, LOW);
      delay(100);
    }
    delay(400);

    MDNS.end();
    SPIFFS.end();
    ESP.restart();
  }

  // Maintain WebSocket connections cleanly (every 2s, max 2 clients)
  static unsigned long lastWsCleanup = 0;
  if (millis() - lastWsCleanup >= 2000) {
    lastWsCleanup = millis();
    wsTerminal.cleanupClients(2);
  }

  // 1. Asynchronous BH1750 Polling (Non-Blocking)
  if (bh1750Found && (millis() - lastLightCheck >= LIGHT_POLL_INTERVAL)) {
    lastLightCheck = millis();
    float lux = lightMeter.readLightLevel();

    if (lux < 0.0f) {
      // I2C bus glitched! Reset I2C peripheral to unstick SDA/SCL
      Wire.end();
      Wire.begin(21, 22);
      Wire.setTimeOut(150);
      lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE);
    } else {
      if (lux >= 0.0f) {
        // Map Lux (0-65535) to Brightness (0-15)
        if (lux < 2.0)
          currentAutoLuxBrightness = 0;
        else if (lux < 5.0)
          currentAutoLuxBrightness = 1;
        else if (lux < 10.0)
          currentAutoLuxBrightness = 2;
        else if (lux < 20.0)
          currentAutoLuxBrightness = 3;
        else if (lux < 35.0)
          currentAutoLuxBrightness = 4;
        else if (lux < 55.0)
          currentAutoLuxBrightness = 5;
        else if (lux < 80.0)
          currentAutoLuxBrightness = 6;
        else if (lux < 120.0)
          currentAutoLuxBrightness = 7;
        else if (lux < 170.0)
          currentAutoLuxBrightness = 8;
        else if (lux < 230.0)
          currentAutoLuxBrightness = 9;
        else if (lux < 300.0)
          currentAutoLuxBrightness = 10;
        else if (lux < 400.0)
          currentAutoLuxBrightness = 11;
        else if (lux < 520.0)
          currentAutoLuxBrightness = 12;
        else if (lux < 660.0)
          currentAutoLuxBrightness = 13;
        else if (lux < 850.0)
          currentAutoLuxBrightness = 14;
        else
          currentAutoLuxBrightness = 15;

        // Apply the new reading safely to whatever mode is running
        updateDisplayBrightness();
      }
    }
  }

  // 2. Live config update from browser
  if (configUpdated) {
    configUpdated = false;
    loadConfiguration();        // 1. Do all the heavy file reading and JSON parsing first
    triggerStatusBlink(3, 0.1); // 2. Flash the LED (Load Complete!)
    triggerConfigBeep();        // 3. Chirp the buzzer (Load Complete!)
  }

  // 3. Music Sync or Multi-Zone Scene Execution
  if (isMusicSyncActive) {
    runMusicSyncFrame();
  } else {
    P.displayAnimate();

    // Check dynamic templates (like clock seconds) at 1 Hz (every 1000 ms)
    static unsigned long lastCustomPoll = 0;
    bool pollCustomTemplates = (millis() - lastCustomPoll >= 1000);
    if (pollCustomTemplates) {
      lastCustomPoll = millis();
      evaluateZoneSchedules(false);
    }

    for (uint8_t z = 0; z < activeZoneCount; z++) {
      // FIX: Skip zones that have 0 scenes (disabled playlists)
      if (!zones[z].inUse || zones[z].sceneCount == 0 || zones[z].state == ZSTATE_FINISHED)
        continue;

      // Handle non-blocking start delay for the current scene
      if (zones[z].state == ZSTATE_START_DELAY) {
        uint8_t sIdx = zones[z].sceneList[zones[z].currentSceneIdx];
        if (millis() - zones[z].stateStartTime >= scenes[sIdx].startDelay) {
          zones[z].state = ZSTATE_PLAYING;
          launchSceneOnDisplay(z, sIdx);
        }
        continue;
      }

      uint8_t sIdx = zones[z].sceneList[zones[z].currentSceneIdx];
      SceneConfig &sc = scenes[sIdx];

      bool isStatic = (sc.inEffect == PA_PRINT &&
                       (sc.outEffect == PA_NO_EFFECT || sc.outEffect == PA_PRINT));

      if (isStatic) {
        // =====================================================================
        // STATIC PRINT SCENE
        // =====================================================================
        if (sc.repeat == -1) {
          // INFINITE LOOP STATIC: Stays forever, never advances
          if (pollCustomTemplates) {
            refreshCustomText(z, sIdx); // <-- Updated
          }
        } else {
          // FINITE ITERATION STATIC: Holds for pause (endDelayMs) per iteration
          if (P.getZoneStatus(z)) {
            zones[z].loopCounter++;
            if (zones[z].loopCounter >= sc.repeat) {
              startZoneScene(z, zones[z].currentSceneIdx + 1);
            } else {
              refreshCustomText(z, sIdx); // <-- Updated
              P.displayReset(z);
            }
          }
        }
      } else {
        // =====================================================================
        // ANIMATED SCENE (Scroll, Wipe, Fade, etc.)
        // =====================================================================
        if (P.getZoneStatus(z)) {
          if (sc.repeat == -1) {
            // INFINITE LOOP ANIMATION
            refreshCustomText(z, sIdx); // <-- Updated
            P.displayReset(z);
          } else {
            // FINITE LOOP ANIMATION
            zones[z].loopCounter++;
            if (zones[z].loopCounter >= sc.repeat) {
              startZoneScene(z, zones[z].currentSceneIdx + 1);
            } else {
              refreshCustomText(z, sIdx); // <-- Updated
              P.displayReset(z);
            }
          }
        }
      }
    }
  }

  // 4. Non-blocking background network supervisor (ONLINE ONLY)
  if (!isOfflineMode) {
    if (ntpSyncPendingLog) {
      ntpSyncPendingLog = false;
      time_t now = lastNtpSyncTime;
      struct tm timeinfo;
      localtime_r(&now, &timeinfo);
      char buf[32];
      strftime(buf, sizeof(buf), "%d.%m.%Y %H:%M:%S", &timeinfo);
      WebLogf("\n [NTP Callback] Synchronized successfully: %s\n\n", buf);
      evaluateZoneSchedules(false); // Immediately switch playlists once real NTP time arrives
    }
    checkWiFiAndStartServer();
  }
  handleBuzzer(); // Handle non-blocking buzzer states
}