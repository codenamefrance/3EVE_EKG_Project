// ============================================================
//  ECG Monitor - MAX30003 + ESP32 + FreeRTOS + Web UI  (v2)
//  - taskECG : legge la FIFO del MAX30003 via SPI
//  - taskWeb : pagina web (porta 80) + flusso dati continuo SSE (porta 81)
//  Nessuna libreria esterna: solo SPI, WiFi e WebServer (core ESP32)
//  NB: la cartella dello sketch deve chiamarsi "ecg_web"
// ============================================================
#include <SPI.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_system.h>

// ---------------- Configurazione WiFi ----------------
const char* WIFI_SSID = "Immersed-WiFi";
const char* WIFI_PASS = "aaaabbbb";
const char* AP_SSID   = "ECG-Monitor";   // usato se il WiFi non si connette
const char* AP_PASS   = "12345678";

// ---------------- Pin ----------------
#define PIN_SCK   18
#define PIN_MISO  20
#define PIN_MOSI  19
#define PIN_CS    21

// ---------------- Registri MAX30003 ----------------
#define REG_STATUS    0x01
#define REG_SW_RST    0x08
#define REG_SYNCH     0x09
#define REG_FIFO_RST  0x0A
#define REG_INFO      0x0F
#define REG_CNFG_GEN  0x10
#define REG_CNFG_CAL  0x12
#define REG_CNFG_EMUX 0x14
#define REG_CNFG_ECG  0x15
#define REG_ECG_FIFO  0x21

// ---------------- Parametri ECG ----------------
#define ECG_FS        128
#define ECG_GAIN      20.0f
#define VREF_UV       1000000.0f
const float LSB_UV = VREF_UV / (131072.0f * ECG_GAIN);   // ~0.381 uV per LSB

// ---------------- Buffer circolare condiviso ----------------
#define BUF_SIZE   2048
#define MAX_CHUNK  256
int32_t ringBuf[BUF_SIZE];
volatile uint32_t totalSamples = 0;
SemaphoreHandle_t bufMutex;

// ---------------- Server ----------------
WebServer  server(80);
WiFiServer streamServer(81);
#define MAX_STREAMS 2
WiFiClient streamClients[MAX_STREAMS];
uint32_t   streamNext[MAX_STREAMS];
uint32_t   streamLastSend[MAX_STREAMS];

// ============================================================
//  SPI helper
// ============================================================
uint32_t spiLeggiRegistro(uint8_t indirizzo) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_CS, LOW);
  SPI.transfer((indirizzo << 1) | 1);
  uint8_t b1 = SPI.transfer(0x00);
  uint8_t b2 = SPI.transfer(0x00);
  uint8_t b3 = SPI.transfer(0x00);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
  return ((uint32_t)b1 << 16) | ((uint32_t)b2 << 8) | b3;
}

void spiScriviRegistro(uint8_t indirizzo, uint32_t valore) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_CS, LOW);
  SPI.transfer((indirizzo << 1) | 0);
  SPI.transfer((valore >> 16) & 0xFF);
  SPI.transfer((valore >> 8) & 0xFF);
  SPI.transfer(valore & 0xFF);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
}

// ============================================================
//  Inizializzazione MAX30003 (ingressi sugli ELETTRODI)
// ============================================================
bool maxInit() {
  spiScriviRegistro(REG_SW_RST, 0x000000);
  delay(100);

  bool ok = false;
  for (int i = 0; i < 10; i++) {
    if ((spiLeggiRegistro(REG_INFO) >> 20) == 0x5) { ok = true; break; }
    delay(100);
  }
  if (!ok) return false;

  // CNFG_GEN: EN_ECG (bit 19) + bias resistivo 100 MOhm su ECGP/ECGN (0x17)
  spiScriviRegistro(REG_CNFG_GEN,  0x080017);
  spiScriviRegistro(REG_CNFG_CAL,  0x000000);  // generatore di calibrazione OFF
  spiScriviRegistro(REG_CNFG_EMUX, 0x000000);  // ECGP/ECGN agli elettrodi
  spiScriviRegistro(REG_CNFG_ECG,  0x805000);  // 128 sps, gain 20, HPF 0.5 Hz, LPF 40 Hz
  spiScriviRegistro(REG_SYNCH,     0x000000);
  spiScriviRegistro(REG_FIFO_RST,  0x000000);
  return true;
}

// ============================================================
//  TASK 1: acquisizione ECG
// ============================================================
void pushSample(int32_t v) {
  xSemaphoreTake(bufMutex, portMAX_DELAY);
  ringBuf[totalSamples % BUF_SIZE] = v;
  totalSamples = totalSamples + 1;
  xSemaphoreGive(bufMutex);
}

void taskECG(void* pv) {
  for (;;) {
    uint32_t status = spiLeggiRegistro(REG_STATUS);

    if (status & 0x800000) {                 // EINT: campioni disponibili
      for (int n = 0; n < 32; n++) {
        uint32_t f = spiLeggiRegistro(REG_ECG_FIFO);
        uint8_t etag = (f >> 3) & 0x07;

        if (etag == 0x00 || etag == 0x02) {          // campione valido
          pushSample(((int32_t)(f << 8)) >> 14);     // 18 bit con segno
        } else if (etag == 0x07) {                   // overflow FIFO
          spiScriviRegistro(REG_FIFO_RST, 0x000000);
          break;
        } else if (etag == 0x06) {                   // FIFO vuota
          break;
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ============================================================
//  Pagina web (HTML/JS incorporato)
// ============================================================
const char INDEX_HTML[] = R"rawliteral(
<!doctype html>
<html lang="it">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ECG Monitor</title>
<style>
  :root{--bg:#0f1419;--card:#18202a;--fg:#e6edf3;--mut:#8b98a5;--ok:#3fb950;--bad:#f85149;--line:#39d98a}
  *{box-sizing:border-box}
  body{margin:0;background:var(--bg);color:var(--fg);font:15px system-ui,sans-serif}
  header{display:flex;flex-wrap:wrap;gap:12px;align-items:center;justify-content:space-between;padding:12px 16px}
  h1{font-size:18px;margin:0}
  .stats{display:flex;gap:12px;flex-wrap:wrap}
  .box{background:var(--card);border-radius:10px;padding:8px 14px;min-width:110px}
  .box small{display:block;color:var(--mut);font-size:11px;text-transform:uppercase;letter-spacing:.05em}
  .box b{font-size:22px}
  #wrap{padding:0 16px 16px}
  canvas{width:100%;height:55vh;min-height:280px;background:#0b1015;border-radius:10px;display:block}
  .bar{display:flex;gap:10px;align-items:center;padding:10px 16px;color:var(--mut);flex-wrap:wrap}
  button{background:var(--card);color:var(--fg);border:1px solid #2b3744;border-radius:8px;padding:7px 14px;cursor:pointer}
  button:hover{border-color:var(--line)}
  select{background:var(--card);color:var(--fg);border:1px solid #2b3744;border-radius:8px;padding:7px}
</style>
</head>
<body>
<header>
  <h1>ECG Monitor &middot; MAX30003</h1>
  <div class="stats">
    <div class="box"><small>BPM (stima)</small><b id="bpm">--</b></div>
    <div class="box"><small>Ampiezza p-p</small><b id="amp">--</b></div>
    <div class="box"><small>Stato</small><b id="state" style="font-size:15px">--</b></div>
  </div>
</header>
<div id="wrap"><canvas id="cv"></canvas></div>
<div class="bar">
  <button id="pause">Pausa</button>
  <label>Finestra
    <select id="win"><option value="3">3 s</option><option value="5" selected>5 s</option><option value="10">10 s</option></select>
  </label>
  <label>Scala
    <select id="scale"><option value="0" selected>Auto</option><option value="1">&plusmn;1 mV</option><option value="2">&plusmn;2 mV</option><option value="5">&plusmn;5 mV</option></select>
  </label>
  <span id="info"></span>
</div>
<script>
const FS = 128;
const cv = document.getElementById('cv'), ctx = cv.getContext('2d');
let buf = [], next = 0, lsb = 0.381, paused = false, lastOk = 0, saturated = false, reconnects = 0;

function resize(){
  const r = window.devicePixelRatio || 1;
  cv.width = cv.clientWidth * r; cv.height = cv.clientHeight * r;
  ctx.setTransform(r,0,0,r,0,0);
}
window.addEventListener('resize', resize); resize();

document.getElementById('pause').onclick = e => {
  paused = !paused; e.target.textContent = paused ? 'Riprendi' : 'Pausa';
};

// ---- flusso continuo (Server-Sent Events, porta 81) ----
function connect(){
  const es = new EventSource('http://' + location.hostname + ':81/');
  es.onmessage = ev => {
    let j; try { j = JSON.parse(ev.data); } catch(e){ return; }
    lsb = j.lsb;
    if (j.from !== next) buf = [];             // buco nei dati: riparti
    for (const v of j.s) buf.push(v);
    next = j.next;
    const maxKeep = 12 * FS;
    if (buf.length > maxKeep) buf.splice(0, buf.length - maxKeep);
    lastOk = Date.now();
  };
  es.onerror = () => {                         // se si chiude, ricrea la connessione
    reconnects++;
    if (es.readyState === 2){ setTimeout(connect, 1000); }
  };
}

function detectBPM(mv){
  const n = mv.length; if (n < FS * 3) return null;
  const mean = mv.reduce((a,b)=>a+b,0) / n;
  const x = mv.map(v => v - mean);
  let mx = 0; for (const v of x) mx = Math.max(mx, Math.abs(v));
  if (mx < 0.3) return null;
  const th = mx * 0.6, refr = Math.round(0.3 * FS);
  const peaks = []; let last = -refr;
  for (let i = 1; i < n - 1; i++){
    if (Math.abs(x[i]) > th && Math.abs(x[i]) >= Math.abs(x[i-1]) && Math.abs(x[i]) > Math.abs(x[i+1]) && i - last >= refr){
      peaks.push(i); last = i;
    }
  }
  if (peaks.length < 3) return null;
  const rr = []; for (let i = 1; i < peaks.length; i++) rr.push((peaks[i] - peaks[i-1]) / FS);
  const bpm = 60 / (rr.reduce((a,b)=>a+b,0) / rr.length);
  return (bpm > 30 && bpm < 220) ? Math.round(bpm) : null;
}

function draw(){
  const W = cv.clientWidth, H = cv.clientHeight;
  ctx.clearRect(0,0,W,H);
  const winS = +document.getElementById('win').value;
  const N = winS * FS;
  const data = buf.slice(-N).map(v => v * lsb / 1000);   // mV

  ctx.lineWidth = 1;
  for (let t = 0; t <= winS; t += 0.2){
    const x = t / winS * W;
    ctx.strokeStyle = (Math.abs(t - Math.round(t)) < 1e-6) ? '#223040' : '#151f2a';
    ctx.beginPath(); ctx.moveTo(x,0); ctx.lineTo(x,H); ctx.stroke();
  }

  let lo = -1, hi = 1;
  const sc = +document.getElementById('scale').value;
  if (data.length){
    let mn = Infinity, mx = -Infinity;
    for (const v of data){ if (v < mn) mn = v; if (v > mx) mx = v; }
    const mid = (mn + mx) / 2;
    if (sc === 0){ const half = Math.max((mx - mn) / 2 * 1.2, 0.5); lo = mid - half; hi = mid + half; }
    else { lo = mid - sc; hi = mid + sc; }
  }
  for (let i = 0; i <= 8; i++){
    const y = i / 8 * H;
    ctx.strokeStyle = '#151f2a'; ctx.beginPath(); ctx.moveTo(0,y); ctx.lineTo(W,y); ctx.stroke();
  }

  if (data.length > 1){
    ctx.strokeStyle = '#39d98a'; ctx.lineWidth = 1.6; ctx.beginPath();
    for (let i = 0; i < data.length; i++){
      const x = (i + (N - data.length)) / (N - 1) * W;
      const y = H - (data[i] - lo) / (hi - lo) * H;
      i ? ctx.lineTo(x,y) : ctx.moveTo(x,y);
    }
    ctx.stroke();
  }
  ctx.fillStyle = '#8b98a5'; ctx.font = '11px system-ui';
  ctx.fillText(hi.toFixed(2) + ' mV', 6, 13);
  ctx.fillText(lo.toFixed(2) + ' mV', 6, H - 5);

  if (data.length){
    let mn = Infinity, mx = -Infinity;
    for (const v of data){ if (v < mn) mn = v; if (v > mx) mx = v; }
    document.getElementById('amp').textContent = (mx - mn).toFixed(2) + ' mV';
    const b = detectBPM(data);
    document.getElementById('bpm').textContent = b ? b : '--';
  }
  const st = document.getElementById('state');
  const online = Date.now() - lastOk < 2500;
  if (!online){ st.textContent = 'Offline'; st.style.color = 'var(--bad)'; }
  else if (saturated){ st.textContent = 'Saturazione'; st.style.color = 'var(--bad)'; }
  else { st.textContent = 'OK'; st.style.color = 'var(--ok)'; }
  document.getElementById('info').textContent = buf.length + ' campioni, riconnessioni: ' + reconnects;
}
setInterval(() => {
  saturated = buf.slice(-2 * FS).some(v => Math.abs(v) >= 131000);
}, 1000);

(function loop(){ if (!paused) draw(); requestAnimationFrame(loop); })();
connect();
</script>
</body>
</html>
)rawliteral";

// ============================================================
//  Costruzione JSON (condivisa tra /data e flusso SSE)
// ============================================================
// Copia i campioni da 'from' fino a totalSamples. Ritorna il nuovo 'from' effettivo.
uint32_t copiaCampioni(uint32_t from, int32_t* tmp, uint32_t& count, uint32_t& total) {
  xSemaphoreTake(bufMutex, portMAX_DELAY);
  total = totalSamples;
  if (from > total || total - from > BUF_SIZE - 16) {
    from = (total > 2 * ECG_FS) ? total - 2 * ECG_FS : 0;
  }
  count = total - from;
  if (count > MAX_CHUNK) { from = total - MAX_CHUNK; count = MAX_CHUNK; }
  for (uint32_t i = 0; i < count; i++) tmp[i] = ringBuf[(from + i) % BUF_SIZE];
  xSemaphoreGive(bufMutex);
  return from;
}

String costruisciJson(uint32_t from, uint32_t total, const int32_t* tmp, uint32_t count) {
  String out;
  out.reserve(count * 7 + 80);
  out += "{\"from\":"; out += from;
  out += ",\"next\":"; out += total;
  out += ",\"lsb\":"; out += String(LSB_UV, 4);
  out += ",\"s\":[";
  for (uint32_t i = 0; i < count; i++) {
    if (i) out += ',';
    out += tmp[i];
  }
  out += "]}";
  return out;
}

// ============================================================
//  HTTP (porta 80)
// ============================================================
void handleRoot() {
  server.send(200, "text/html", INDEX_HTML);
}

void handleData() {   // endpoint di riserva (polling), utile per debug
  static int32_t tmp[MAX_CHUNK];
  uint32_t from = (uint32_t)strtoul(server.arg("from").c_str(), nullptr, 10);
  uint32_t count, total;
  from = copiaCampioni(from, tmp, count, total);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", costruisciJson(from, total, tmp, count));
}

// ============================================================
//  Flusso SSE (porta 81)
// ============================================================
void accettaClientStream() {
  WiFiClient c = streamServer.available();
  if (!c) return;

  // leggi (e scarta) la richiesta HTTP fino alla riga vuota, max 500 ms
  uint32_t t0 = millis();
  uint32_t tail = 0;
  while (c.connected() && millis() - t0 < 500) {
    if (c.available()) {
      tail = (tail << 8) | (uint8_t)c.read();
      if (tail == 0x0D0A0D0A) break;
    } else {
      vTaskDelay(pdMS_TO_TICKS(2));
    }
  }

  c.setNoDelay(true);
  c.print("HTTP/1.1 200 OK\r\n"
          "Content-Type: text/event-stream\r\n"
          "Cache-Control: no-cache\r\n"
          "Connection: keep-alive\r\n"
          "Access-Control-Allow-Origin: *\r\n\r\n");

  // slot libero, altrimenti sostituisci il primo
  int slot = 0;
  for (int k = 0; k < MAX_STREAMS; k++) {
    if (!streamClients[k].connected()) { slot = k; break; }
  }
  streamClients[slot].stop();
  streamClients[slot] = c;
  streamNext[slot] = totalSamples;   // verra' riallineato da copiaCampioni
  streamLastSend[slot] = 0;
}

void inviaStream() {
  static int32_t tmp[MAX_CHUNK];
  for (int k = 0; k < MAX_STREAMS; k++) {
    WiFiClient& c = streamClients[k];
    if (!c.connected()) { c.stop(); continue; }

    uint32_t count, total;
    uint32_t from = copiaCampioni(streamNext[k], tmp, count, total);

    uint32_t now = millis();
    if (count == 0 && now - streamLastSend[k] < 500) continue;   // heartbeat ogni 500 ms

    String msg = "data: " + costruisciJson(from, total, tmp, count) + "\n\n";
    size_t w = c.write((const uint8_t*)msg.c_str(), msg.length());
    if (w != msg.length()) { c.stop(); continue; }                // client lento/morto
    streamNext[k] = total;
    streamLastSend[k] = now;
  }
}

// ============================================================
//  TASK 2: rete
// ============================================================
void taskWeb(void* pv) {
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.begin();
  streamServer.begin();
  streamServer.setNoDelay(true);

  for (;;) {
    server.handleClient();
    accettaClientStream();
    inviaStream();
    vTaskDelay(pdMS_TO_TICKS(30));    // ~33 invii al secondo
  }
}

// ============================================================
//  SETUP / LOOP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  // 1=accensione, 3=software, 4=panic, 5-7=watchdog, 15=brownout (alimentazione insufficiente)
  Serial.printf("Motivo ultimo reset: %d\n", (int)esp_reset_reason());

  bufMutex = xSemaphoreCreateMutex();

  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, -1);

  if (maxInit()) {
    Serial.println("MAX30003 OK");
  } else {
    Serial.println("ERRORE: MAX30003 non trovato! Riavvio...");
    delay(3000);
    ESP.restart();
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                 // niente risparmio energetico: meno latenza e disconnessioni
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(250);

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Apri nel browser: http://");
    Serial.println(WiFi.localIP());
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.setSleep(false);
    WiFi.softAP(AP_SSID, AP_PASS);
    Serial.print("WiFi non disponibile. Access point '");
    Serial.print(AP_SSID);
    Serial.print("' -> http://");
    Serial.println(WiFi.softAPIP());
  }

  xTaskCreate(taskECG, "ecg", 4096, nullptr, 3, nullptr);
  xTaskCreate(taskWeb, "web", 8192, nullptr, 1, nullptr);
}

void loop() {
  // diagnostica ogni secondo: con l'acquisizione sana vedi ~128 campioni/s
  static uint32_t lastTot = 0;
  uint32_t tot = totalSamples;
  Serial.printf("campioni/s: %u | RSSI: %d dBm | heap libero: %u\n",
                (unsigned)(tot - lastTot), WiFi.RSSI(), (unsigned)ESP.getFreeHeap());
  lastTot = tot;
  vTaskDelay(pdMS_TO_TICKS(1000));
}