// ============================================================
//  ECG Monitor - MAX30003 + ESP32 + FreeRTOS + Web UI  (v4 - bench prototype)
//  - taskECG : reads the MAX30003 FIFO over SPI
//  - taskWeb : web page (port 80) + continuous SSE stream (port 81)
//  - taskAI  : classifies the latest ECG window every 10 s (Edge Impulse)
//  - heartRateTask : estimates BPM from the ECG independently of the model
//  - displayTask : optional physical SSD1306 OLED display
//  - buttonTask : local response prompt and latched alarm
//  The Arduino sketch folder must match the .ino filename.
// ============================================================
#include <Recreating-Arrhythmia-classification_ECG_inferencing.h>
#include <SPI.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_system.h>

#include <math.h>
#include <string.h>
#include <strings.h>
#include <stdarg.h>
#include <esp_arduino_version.h>

// ---------------- WiFi configuration ----------------
const char* WIFI_SSID = "Immersed-WiFi";
const char* WIFI_PASS = "aaaabbbb";
const char* AP_SSID   = "ECG-Monitor";   // used if WiFi does not connect
const char* AP_PASS   = "12345678";

// ---------------- Pin ----------------
#define PIN_SCK   18
#define PIN_MISO  20
#define PIN_MOSI  19
#define PIN_CS    21


// ---------------- BENCH PROTOTYPE configuration ----------------
// NOT a medical device. No clinical diagnosis or reliable rescue capability.
// Use a simulator or prerecorded ECG for testing, not a connected patient.
// Display: ELEGOO IIC 0.96" 128x64 SSD1306 OLED.
// Install Adafruit GFX and Adafruit SSD1306 libraries.
#define ENABLE_SSD1306 1
#if ENABLE_SSD1306
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#endif
constexpr int OLED_SDA_PIN = 6;
constexpr int OLED_SCL_PIN = 7;
constexpr int OLED_WIDTH = 128;
constexpr int OLED_HEIGHT = 64;
constexpr int OLED_RESET = -1;
constexpr int OLED_ROTATION = 0;
constexpr uint8_t OLED_ADDRESS = 0x3C;

// Active-low momentary button to GND; passive buzzer via suitable driver.
// -1 leaves the response hardware disabled; select board-appropriate GPIOs.
constexpr int BUTTON_PIN = 2;     // TODO
constexpr int BUZZER_PIN = 3;     // TODO
constexpr uint32_t CHECK_GREEN_MS = 120000; // experimental, not clinical
constexpr uint32_t CHECK_YELLOW_MS = 30000;
constexpr uint32_t CHECK_RED_MS = 10000;
constexpr uint32_t RESPONSE_MS = 10000; // prototype grace period
constexpr uint32_t BUTTON_DEBOUNCE_MS = 35;
constexpr uint32_t RESCUE_RESET_HOLD_MS = 3000;
constexpr uint32_t ATTENTION_HZ = 500;
constexpr uint32_t RESCUE_HZ = 3000; // center of 2-4 kHz historical PASS chirps

// Exact Edge Impulse labels must be supplied by the project owner.
// All unconfigured/unrecognized/low-score outputs are CAUTION, not normal.
// Comma-separated labels are not supported; add more exact comparisons if needed.
constexpr const char* AI_NORMAL_LABEL = "";   // TODO: e.g. "N" only if verified
constexpr const char* AI_HIGH_LABEL_1 = "";   // TODO: validated model class
constexpr const char* AI_HIGH_LABEL_2 = "";   // TODO: optional second class
constexpr float AI_MIN_SCORE = 0.80f;        // experimental, not calibrated
constexpr uint32_t AI_STALE_MS = 25000;

// ---------------- MAX30003 registers ----------------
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

// ---------------- ECG parameters ----------------
#define ECG_FS        128
#define ECG_GAIN      20.0f
#define VREF_UV       1000000.0f
const float LSB_UV = VREF_UV / (131072.0f * ECG_GAIN);   // ~0.381 uV per LSB

// ---------------- Shared ring buffer ----------------
// 2048 samples = 16 s at 128 Hz. The model window must fit in this buffer
// (taskAI checks at startup); increase BUF_SIZE if necessary.
#define BUF_SIZE   2048
#define MAX_CHUNK  256
int32_t ringBuf[BUF_SIZE];
volatile uint32_t totalSamples = 0;
SemaphoreHandle_t bufMutex;
// Protected by bufMutex: number of contiguous samples since the last data gap.
uint32_t contiguousSamples = 0;
uint32_t sampleEpoch = 0;
uint32_t lastSampleMs = 0;


// ---------------- Classification (Edge Impulse) ----------------
#define AI_PERIOD_MS   10000          // classification interval
#define AI_REMOVE_DC   1              // 1 = subtract the window mean before inference
#define AI_JSON_SIZE   512

static_assert(EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME == 1,
              "The model expects one channel (one axis)");

static float aiFeatures[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];   // model input buffer
SemaphoreHandle_t aiMutex;
char aiJson[AI_JSON_SIZE] = "";       // latest result as JSON (for the web page)
volatile uint32_t aiSeq = 0;          // incremented for each new result

// ---------------- Shared monitor state ----------------
enum RiskLevel { GREEN, YELLOW, RED };
enum CheckState { CHECK_DISABLED, CHECK_WAITING, CHECK_PROMPT, CHECK_RESCUE, CHECK_FAULT };
struct MonitorState {
  int bpm = 0;                 // 0 = unavailable; never interpreted as zero HR
  bool bpmValid = false;
  uint32_t bpmMs = 0;
  uint32_t bpmEpoch = 0;
  bool aiValid = false;
  uint32_t aiMs = 0;
  uint32_t aiEpoch = 0;
  char label[64] = "";
  float score = 0;
  CheckState check = CHECK_DISABLED;
};
SemaphoreHandle_t monitorMutex;
MonitorState monitor;

struct MonitorView {
  MonitorState data;
  bool ecgFresh;
  bool bpmFresh;
  bool aiFresh;
  RiskLevel risk;
};

// Explicit prototypes for custom types (Arduino sketch preprocessing).
static MonitorView getMonitorView();
static const char* riskName(RiskLevel r);
static const char* checkName(CheckState s);
static void publishCheck(CheckState state);
static uint32_t checkInterval(RiskLevel r);

static bool matchesLabel(const char* label, const char* expected) {
  return expected[0] && strcmp(label, expected) == 0;
}

static MonitorView getMonitorView() {
  MonitorView v;
  xSemaphoreTake(monitorMutex, portMAX_DELAY);
  v.data = monitor;
  xSemaphoreGive(monitorMutex);
  xSemaphoreTake(bufMutex, portMAX_DELAY);
  uint32_t epoch = sampleEpoch, last = lastSampleMs, contiguous = contiguousSamples;
  xSemaphoreGive(bufMutex);
  uint32_t now = millis();
  v.ecgFresh = contiguous > 0 && now - last <= 1000;
  v.bpmFresh = v.ecgFresh && v.data.bpmValid && v.data.bpmEpoch == epoch && now - v.data.bpmMs <= 2500;
  v.aiFresh = v.ecgFresh && v.data.aiValid && v.data.aiEpoch == epoch && now - v.data.aiMs <= AI_STALE_MS;
  // NEWS2 pulse bands used ONLY as inspiration for bench status thresholds.
  // This is NOT a NEWS2 score; electrical ECG rate is not a perfusion measurement.
  bool highRate = v.bpmFresh && (v.data.bpm <= 40 || v.data.bpm >= 131);
  bool highAI = v.aiFresh && v.data.score >= AI_MIN_SCORE &&
      (matchesLabel(v.data.label, AI_HIGH_LABEL_1) || matchesLabel(v.data.label, AI_HIGH_LABEL_2));
  bool normalAI = v.aiFresh && v.data.score >= AI_MIN_SCORE && matchesLabel(v.data.label, AI_NORMAL_LABEL);
  if (v.data.check == CHECK_RESCUE || highRate || highAI) v.risk = RED;
  else if (!v.bpmFresh || !normalAI || v.data.bpm < 51 || v.data.bpm > 90 ||
           (v.data.check == CHECK_DISABLED || v.data.check == CHECK_FAULT)) v.risk = YELLOW;
  else v.risk = GREEN;
  return v;
}

static const char* riskName(RiskLevel r) {
  return r == RED ? "RED" : r == YELLOW ? "YELLOW" : "GREEN";
}
static const char* checkName(CheckState s) {
  switch (s) {
    case CHECK_WAITING: return "Waiting";
    case CHECK_PROMPT: return "Press button";
    case CHECK_RESCUE: return "NO RESPONSE";
    case CHECK_FAULT: return "Button/buzzer fault";
    default: return "Check disabled";
  }
}
static void publishCheck(CheckState state) {
  xSemaphoreTake(monitorMutex, portMAX_DELAY);
  monitor.check = state;
  xSemaphoreGive(monitorMutex);
}

// ---------------- Server ----------------
WebServer  server(80);
WiFiServer streamServer(81);
#define MAX_STREAMS 2
WiFiClient streamClients[MAX_STREAMS];
uint32_t   streamNext[MAX_STREAMS];
uint32_t   streamLastSend[MAX_STREAMS];
uint32_t   streamAiSeq[MAX_STREAMS];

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
//  MAX30003 initialization (electrode inputs)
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

  // CNFG_GEN: EN_ECG (bit 19) + 100 MOhm resistive bias on ECGP/ECGN (0x17)
  spiScriviRegistro(REG_CNFG_GEN,  0x080017);
  spiScriviRegistro(REG_CNFG_CAL,  0x000000);  // calibration generator OFF
  spiScriviRegistro(REG_CNFG_EMUX, 0x000000);  // ECGP/ECGN connected to electrodes
  spiScriviRegistro(REG_CNFG_ECG,  0x805000);  // 128 sps, gain 20, HPF 0.5 Hz, LPF 40 Hz
  spiScriviRegistro(REG_SYNCH,     0x000000);
  spiScriviRegistro(REG_FIFO_RST,  0x000000);
  return true;
}

// ============================================================
//  TASK 1: ECG acquisition
// ============================================================
void pushSample(int32_t v) {
  xSemaphoreTake(bufMutex, portMAX_DELAY);
  uint32_t now = millis();
  if (contiguousSamples && now - lastSampleMs > 1000) {
    contiguousSamples = 0;
    ++sampleEpoch;
  }
  lastSampleMs = now;
  if (contiguousSamples < BUF_SIZE) ++contiguousSamples;
  ringBuf[totalSamples % BUF_SIZE] = v;
  totalSamples = totalSamples + 1;
  xSemaphoreGive(bufMutex);
}

static void markECGGap() {
  xSemaphoreTake(bufMutex, portMAX_DELAY);
  contiguousSamples = 0;
  ++sampleEpoch;
  xSemaphoreGive(bufMutex);
}

void taskECG(void* pv) {
  for (;;) {
    uint32_t status = spiLeggiRegistro(REG_STATUS);

    if (status & 0x800000) {                 // EINT: samples available
      for (int n = 0; n < 32; n++) {
        uint32_t f = spiLeggiRegistro(REG_ECG_FIFO);
        uint8_t etag = (f >> 3) & 0x07;

        if (etag == 0x00 || etag == 0x02) {          // valid sample
          pushSample(((int32_t)(f << 8)) >> 14);     // signed 18-bit value
        } else if (etag == 0x07) {                   // FIFO overflow
          markECGGap();
          spiScriviRegistro(REG_FIFO_RST, 0x000000);
          break;
        } else if (etag == 0x06) {                   // FIFO empty
          break;
        } else { // fast-recovery or unsupported tag: not a reliable ECG sample
          markECGGap();
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ============================================================
//  TASK 3: Edge Impulse classification
// ============================================================
// Callback used by the library to read our buffer
static int aiGetData(size_t offset, size_t length, float* out_ptr) {
  memcpy(out_ptr, aiFeatures + offset, length * sizeof(float));
  return 0;
}

// Bounded snprintf helper
static int jsonAppend(char* buf, int pos, int size, const char* fmt, ...) {
  if (pos >= size - 1) return pos;
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf + pos, size - pos, fmt, ap);
  va_end(ap);
  if (n < 0) return pos;
  return (pos + n >= size) ? size - 1 : pos + n;
}

void taskAI(void* pv) {
  const float    modelFs = EI_CLASSIFIER_FREQUENCY;          // model sampling frequency in Hz
  const uint32_t modelN  = EI_CLASSIFIER_RAW_SAMPLE_COUNT;   // number of samples expected by the model
  const bool     sameFs  = fabsf(modelFs - (float)ECG_FS) < 0.01f;
  // Number of 128 Hz samples needed to cover the model window
  const uint32_t srcN = sameFs ? modelN : (uint32_t)ceilf(modelN * (float)ECG_FS / modelFs);

  Serial.printf("[AI] model: %u samples at %.1f Hz (%.2f s) -> using latest %u ECG samples\n",
                (unsigned)modelN, modelFs, modelN / modelFs, (unsigned)srcN);

  if (srcN > BUF_SIZE - 16) {
    Serial.printf("[AI] ERROR: window (%u samples) exceeds ring buffer (%u). Increase BUF_SIZE.\n",
                  (unsigned)srcN, (unsigned)BUF_SIZE);
    vTaskDelete(nullptr);
  }

  int32_t* src = (int32_t*)malloc(srcN * sizeof(int32_t));
  if (!src) {
    Serial.println("[AI] ERROR: insufficient working buffer memory");
    vTaskDelete(nullptr);
  }

  const float k = LSB_UV / 1000.0f;   // ADC counts -> mV
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(AI_PERIOD_MS));

    // ---- 1. copy the latest srcN samples from the ring buffer ----
    xSemaphoreTake(bufMutex, portMAX_DELAY);
    uint32_t total = totalSamples;
    uint32_t epoch = sampleEpoch;
    uint32_t acquiredAt = lastSampleMs;
    bool enough = contiguousSamples >= srcN && millis() - acquiredAt <= 1000;
    if (enough) {
      uint32_t from = total - srcN;
      for (uint32_t i = 0; i < srcN; i++) src[i] = ringBuf[(from + i) % BUF_SIZE];
    }
    xSemaphoreGive(bufMutex);

    if (!enough) {
      xSemaphoreTake(monitorMutex, portMAX_DELAY); monitor.aiValid = false; xSemaphoreGive(monitorMutex);
      Serial.printf("[AI] insufficient samples (%u/%u), skipping\n", (unsigned)total, (unsigned)srcN);
      continue;
    }

    // ---- 2. fill the model buffer: mV + linear resampling ----
    if (sameFs) {
      for (uint32_t i = 0; i < modelN; i++) aiFeatures[i] = src[i] * k;
    } else {
      const float ratio = (float)ECG_FS / modelFs;
      for (uint32_t i = 0; i < modelN; i++) {
        float t = i * ratio;
        uint32_t i0 = (uint32_t)t;
        if (i0 >= srcN) i0 = srcN - 1;
        uint32_t i1 = (i0 + 1 < srcN) ? i0 + 1 : srcN - 1;
        float fr = t - (float)i0;
        aiFeatures[i] = (src[i0] * (1.0f - fr) + src[i1] * fr) * k;
      }
    }

#if AI_REMOVE_DC
    float mean = 0;
    for (uint32_t i = 0; i < modelN; i++) mean += aiFeatures[i];
    mean /= modelN;
    for (uint32_t i = 0; i < modelN; i++) aiFeatures[i] -= mean;
#endif

    // ---- 3. inference ----
    signal_t sig;
    sig.total_length = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;
    sig.get_data = &aiGetData;

    ei_impulse_result_t result = { 0 };
    EI_IMPULSE_ERROR res = run_classifier(&sig, &result, false);
    if (res != EI_IMPULSE_OK) {
      xSemaphoreTake(monitorMutex, portMAX_DELAY); monitor.aiValid = false; xSemaphoreGive(monitorMutex);
      Serial.printf("[AI] ERROR run_classifier: %d\n", (int)res);
      continue;
    }

    // ---- 4. most likely class ----
    uint16_t best = 0;
    for (uint16_t i = 1; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
      if (result.classification[i].value > result.classification[best].value) best = i;
    }

    Serial.printf("[AI] -> %s (%.1f%%) | DSP %d ms, inference %d ms | free stack %u B\n",
                  ei_classifier_inferencing_categories[best],
                  result.classification[best].value * 100.0f,
                  (int)result.timing.dsp, (int)result.timing.classification,
                  (unsigned)uxTaskGetStackHighWaterMark(nullptr));
    for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
      Serial.printf("       %s: %.4f\n", ei_classifier_inferencing_categories[i],
                    result.classification[i].value);
    }

    // Publish a typed copy of the model result for the display and button task.
    xSemaphoreTake(monitorMutex, portMAX_DELAY);
    monitor.aiValid = true;
    monitor.aiMs = acquiredAt; // time of the data, not the end of inference
    monitor.aiEpoch = epoch;
    snprintf(monitor.label, sizeof(monitor.label), "%s", ei_classifier_inferencing_categories[best]);
    monitor.score = result.classification[best].value;
    xSemaphoreGive(monitorMutex);

    // ---- 5. JSON for the web page ----
    char js[AI_JSON_SIZE];
    int p = 0;
    p = jsonAppend(js, p, sizeof(js), "{\"label\":\"%s\",\"score\":%.3f,\"dsp\":%d,\"inf\":%d",
                   ei_classifier_inferencing_categories[best], result.classification[best].value,
                   (int)result.timing.dsp, (int)result.timing.classification);
#if EI_CLASSIFIER_HAS_ANOMALY
    p = jsonAppend(js, p, sizeof(js), ",\"anomaly\":%.3f", result.anomaly);
#endif
    p = jsonAppend(js, p, sizeof(js), ",\"p\":{");
    for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
      p = jsonAppend(js, p, sizeof(js), "%s\"%s\":%.3f", i ? "," : "",
                     ei_classifier_inferencing_categories[i], result.classification[i].value);
    }
    p = jsonAppend(js, p, sizeof(js), "}}");

    xSemaphoreTake(aiMutex, portMAX_DELAY);
    strcpy(aiJson, js);
    aiSeq = aiSeq + 1;
    xSemaphoreGive(aiMutex);
  }
}

// ============================================================
//  Web page (embedded HTML/JS)
// ============================================================
const char INDEX_HTML[] = R"rawliteral(
<!doctype html>
<html lang="en">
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
  #aiprob{padding:0 16px 16px;color:var(--mut);font-size:13px}
</style>
</head>
<body>
<header>
  <h1>ECG Monitor &middot; MAX30003</h1>
  <div class="stats">
    <div class="box"><small>BPM (estimate)</small><b id="bpm">--</b></div>
    <div class="box"><small>Amplitude p-p</small><b id="amp">--</b></div>
    <div class="box"><small>Classification</small><b id="ai" style="font-size:17px">--</b></div>
    <div class="box"><small>Status</small><b id="state" style="font-size:15px">--</b></div>
  </div>
</header>
<div id="wrap"><canvas id="cv"></canvas></div>
<div class="bar">
  <button id="pause">Pause</button>
  <label>Window
    <select id="win"><option value="3">3 s</option><option value="5" selected>5 s</option><option value="10">10 s</option></select>
  </label>
  <label>Scale
    <select id="scale"><option value="0" selected>Auto</option><option value="1">&plusmn;1 mV</option><option value="2">&plusmn;2 mV</option><option value="5">&plusmn;5 mV</option></select>
  </label>
  <span id="info"></span>
</div>
<div id="aiprob"></div>
<script>
const FS = 128;
const cv = document.getElementById('cv'), ctx = cv.getContext('2d');
let buf = [], next = 0, lsb = 0.381, paused = false, lastOk = 0, saturated = false, reconnects = 0;
let deviceBPM = null, deviceRisk = "YELLOW", deviceCheck = "Check disabled", deviceECG = false;

function resize(){
  const r = window.devicePixelRatio || 1;
  cv.width = cv.clientWidth * r; cv.height = cv.clientHeight * r;
  ctx.setTransform(r,0,0,r,0,0);
}
window.addEventListener('resize', resize); resize();

document.getElementById('pause').onclick = e => {
  paused = !paused; e.target.textContent = paused ? 'Resume' : 'Pause';
};

function showAI(j){
  document.getElementById('ai').textContent = j.label + ' ' + Math.round(j.score * 100) + '%';
  const parts = Object.entries(j.p).map(([k,v]) => k + ': ' + (v * 100).toFixed(1) + '%');
  let txt = 'Last classification ' + new Date().toLocaleTimeString() + ' \u2014 ' + parts.join(' \u00b7 ');
  if (j.anomaly !== undefined) txt += ' \u00b7 anomaly: ' + j.anomaly.toFixed(2);
  txt += ' (DSP ' + j.dsp + ' ms, inference ' + j.inf + ' ms)';
  document.getElementById('aiprob').textContent = txt;
}

// ---- continuous stream (Server-Sent Events, port 81) ----
function connect(){
  const es = new EventSource('http://' + location.hostname + ':81/');
  es.onmessage = ev => {
    let j; try { j = JSON.parse(ev.data); } catch(e){ return; }
    lsb = j.lsb;
    deviceBPM = j.bpm;
    deviceRisk = j.risk;
    deviceCheck = j.check;
    deviceECG = j.ecgFresh;
    document.getElementById('bpm').textContent = deviceBPM ?? '--';
    const st = document.getElementById('state');
    st.textContent = deviceRisk + ' / ' + deviceCheck + (!deviceECG ? ' / ECG unavailable' : '');
    st.style.color = deviceRisk === 'RED' ? 'var(--bad)' : deviceRisk === 'GREEN' ? 'var(--ok)' : '#e5c34b';
    if (!j.aiFresh) document.getElementById('ai').textContent = '--';
    if (j.from !== next) buf = [];             // data gap: restart buffer
    for (const v of j.s) buf.push(v);
    next = j.next;
    const maxKeep = 12 * FS;
    if (buf.length > maxKeep) buf.splice(0, buf.length - maxKeep);
    lastOk = Date.now();
  };
  es.addEventListener('ai', ev => {            // model result (every 10 s)
    let j; try { j = JSON.parse(ev.data); } catch(e){ return; }
    showAI(j);
  });
  es.onerror = () => {                         // reconnect if closed
    reconnects++;
    if (es.readyState === 2){ setTimeout(connect, 1000); }
  };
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
  }
  const st = document.getElementById('state');
  const online = Date.now() - lastOk < 2500;
  if (!online){ st.textContent = 'Offline'; st.style.color = 'var(--bad)'; document.getElementById('bpm').textContent = '--'; }
  else {
    st.textContent = deviceRisk + ' / ' + deviceCheck + (!deviceECG ? ' / ECG unavailable' : saturated ? ' / Saturation' : '');
    st.style.color = deviceRisk === 'RED' ? 'var(--bad)' : deviceRisk === 'GREEN' ? 'var(--ok)' : '#e5c34b';
  }
  document.getElementById('info').textContent = buf.length + ' samples, reconnects: ' + reconnects;
}
setInterval(() => {
  saturated = buf.slice(-2 * FS).some(v => Math.abs(v) >= 131000);
}, 1000);

(function loop(){
  if (!paused) draw();
  // A paused plot must not display a stale BPM as current.
  if (Date.now() - lastOk >= 2500) {
    document.getElementById('bpm').textContent = '--';
    document.getElementById('state').textContent = 'Offline';
    document.getElementById('ai').textContent = '--';
    document.getElementById('state').style.color = 'var(--bad)';
  }
  requestAnimationFrame(loop);
})();
connect();
</script>
</body>
</html>
)rawliteral";

// ============================================================
//  JSON construction (shared by /data and SSE)
// ============================================================
// Copy samples from 'from' to totalSamples. Return the actual new 'from'.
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
  MonitorView v = getMonitorView();
  out += ",\"bpm\":";
  if (v.bpmFresh) out += v.data.bpm; else out += "null";
  out += ",\"risk\":\""; out += riskName(v.risk); out += "\"";
  out += ",\"check\":\""; out += checkName(v.data.check); out += "\"";
  out += ",\"ecgFresh\":"; out += (v.ecgFresh ? "true" : "false");
  out += ",\"aiFresh\":"; out += (v.aiFresh ? "true" : "false");
  out += ",\"s\":[";
  for (uint32_t i = 0; i < count; i++) {
    if (i) out += ',';
    out += tmp[i];
  }
  out += "]}";
  return out;
}

// ============================================================
//  HTTP (port 80)
// ============================================================
void handleRoot() {
  server.send(200, "text/html", INDEX_HTML);
}

void handleData() {   // fallback polling endpoint for debugging
  static int32_t tmp[MAX_CHUNK];
  uint32_t from = (uint32_t)strtoul(server.arg("from").c_str(), nullptr, 10);
  uint32_t count, total;
  from = copiaCampioni(from, tmp, count, total);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", costruisciJson(from, total, tmp, count));
}

void handleAI() {     // latest model result for debugging
  char js[AI_JSON_SIZE];
  xSemaphoreTake(aiMutex, portMAX_DELAY);
  strcpy(js, aiJson[0] ? aiJson : "{}");
  xSemaphoreGive(aiMutex);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", js);
}

// ============================================================
//  SSE stream (port 81)
// ============================================================
void accettaClientStream() {
  WiFiClient c = streamServer.available();
  if (!c) return;

  // read and discard HTTP request up to the blank line, max 500 ms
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

  // use a free slot, otherwise replace the first
  int slot = 0;
  for (int k = 0; k < MAX_STREAMS; k++) {
    if (!streamClients[k].connected()) { slot = k; break; }
  }
  streamClients[slot].stop();
  streamClients[slot] = c;
  xSemaphoreTake(bufMutex, portMAX_DELAY);
  streamNext[slot] = totalSamples;   // will be realigned by copiaCampioni
  xSemaphoreGive(bufMutex);
  streamLastSend[slot] = 0;
  streamAiSeq[slot] = 0;             // new client immediately receives the latest result
}

void inviaStream() {
  static int32_t tmp[MAX_CHUNK];
  for (int k = 0; k < MAX_STREAMS; k++) {
    WiFiClient& c = streamClients[k];
    if (!c.connected()) { c.stop(); continue; }

    // new model result? send as an "ai" event
    if (streamAiSeq[k] != aiSeq) {
      char js[AI_JSON_SIZE];
      xSemaphoreTake(aiMutex, portMAX_DELAY);
      strcpy(js, aiJson);
      uint32_t seq = aiSeq;
      xSemaphoreGive(aiMutex);

      String ev = String("event: ai\ndata: ") + js + "\n\n";
      if (c.write((const uint8_t*)ev.c_str(), ev.length()) != ev.length()) { c.stop(); continue; }
      streamAiSeq[k] = seq;
    }

    uint32_t count, total;
    uint32_t from = copiaCampioni(streamNext[k], tmp, count, total);

    uint32_t now = millis();
    if (count == 0 && now - streamLastSend[k] < 500) continue;   // heartbeat every 500 ms

    String msg = "data: " + costruisciJson(from, total, tmp, count) + "\n\n";
    size_t w = c.write((const uint8_t*)msg.c_str(), msg.length());
    if (w != msg.length()) { c.stop(); continue; }                // slow/disconnected client
    streamNext[k] = total;
    streamLastSend[k] = now;
  }
}

// ============================================================
//  TASK 2: networking
// ============================================================
void taskWeb(void* pv) {
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/ai", handleAI);
  server.begin();
  streamServer.begin();
  streamServer.setNoDelay(true);

  for (;;) {
    server.handleClient();
    accettaClientStream();
    inviaStream();
    vTaskDelay(pdMS_TO_TICKS(30));    // ~33 sends per second
  }
}

// ============================================================
// TASK 4: heart rate (Elgendi two-moving-average QRS adaptation)
// https://doi.org/10.1371/journal.pone.0073557
// Offset follows the NeuroKit2 implementation (8% of mean squared signal).
// https://neuropsychology.github.io/NeuroKit/_modules/neurokit2/ecg/ecg_findpeaks.html
// Refractory period inspired by Pan & Tompkins (1985), DOI 10.1109/TBME.1985.325532.
// This detector is independent of the model input and is NOT clinically validated.
// ============================================================
constexpr int HR_N = 10 * ECG_FS;
constexpr int HR_QRS = 13;      // nearest odd length to 97 ms at 128 Hz
constexpr int HR_BEAT = 79;     // nearest odd length to 611 ms at 128 Hz
constexpr int HR_REFRACTORY = 26; // approximately 200 ms
constexpr int HR_EDGE = ECG_FS / 2;
static_assert(ECG_FS == 128, "Recalculate the HR filter coefficients and windows if ECG_FS changes");

// Butterworth 8-20 Hz, order 2 bandpass (two biquads, 128 Hz).
// Forward/backward application to a finite window reduces phase displacement.
static void hrBiquad(float* x, int n, bool reverse, float b0, float b1, float b2, float a1, float a2) {
  float z1 = 0, z2 = 0;
  for (int j = 0; j < n; ++j) {
    int i = reverse ? n - 1 - j : j;
    float in = x[i], y = b0 * in + z1;
    z1 = b1 * in - a1 * y + z2;
    z2 = b2 * in - a2 * y;
    x[i] = y;
  }
}

static int estimateBPM(const int32_t* raw) {
  // Static workspace belongs exclusively to heartRateTask (not shared with AI).
  static float x[HR_N], energy[HR_N + 1];
  static int peaks[HR_N / HR_REFRACTORY + 2];
  static float rr[HR_N / HR_REFRACTORY + 2];
  int32_t lo = raw[0], hi = raw[0];
  double mean = 0;
  for (int i = 0; i < HR_N; ++i) {
    if (raw[i] >= 131000 || raw[i] <= -131000) return 0;
    if (raw[i] < lo) lo = raw[i];
    if (raw[i] > hi) hi = raw[i];
    mean += raw[i];
  }
  // Heuristic signal checks, not a validated signal-quality index.
  if ((hi - lo) * LSB_UV < 50.0f) return 0;
  mean /= HR_N;
  for (int i = 0; i < HR_N; ++i) x[i] = (raw[i] - mean) * LSB_UV / 1000.0f;
  for (int pass = 0; pass < 2; ++pass) {
    hrBiquad(x, HR_N, pass != 0, 0.06049851f, 0.12099702f, 0.06049851f, -0.99874157f, 0.58312946f);
    hrBiquad(x, HR_N, pass != 0, 1.0f, -2.0f, 1.0f, -1.58128179f, 0.74753108f);
  }
  energy[0] = 0;
  for (int i = 0; i < HR_N; ++i) energy[i + 1] = energy[i] + x[i] * x[i];
  float offset = 0.08f * (energy[HR_N-HR_EDGE] - energy[HR_EDGE]) / (HR_N - 2*HR_EDGE);
  if (!isfinite(offset) || offset <= 0) return 0;
  int block = -1, count = 0;
  for (int i = HR_EDGE; i <= HR_N - HR_EDGE; ++i) {
    bool above = false;
    if (i < HR_N - HR_EDGE) {
      float shortMA = (energy[i + HR_QRS/2 + 1] - energy[i - HR_QRS/2]) / HR_QRS;
      float longMA = (energy[i + HR_BEAT/2 + 1] - energy[i - HR_BEAT/2]) / HR_BEAT;
      above = shortMA > longMA + offset;
    }
    if (above && block < 0) block = i;
    if (!above && block >= 0) {
      // Reject truncated edge blocks; detect maximum absolute filtered ECG.
      if (block > HR_EDGE && i < HR_N - HR_EDGE && i - block >= HR_QRS) {
        int peak = block;
        for (int j = block+1; j < i; ++j) if (fabsf(x[j]) > fabsf(x[peak])) peak = j;
        if (count && peak - peaks[count-1] < HR_REFRACTORY) {
          if (fabsf(x[peak]) > fabsf(x[peaks[count-1]])) peaks[count-1] = peak;
        } else if (count < (int)(sizeof(peaks)/sizeof(peaks[0]))) peaks[count++] = peak;
      }
      block = -1;
    }
  }
  if (count < 3 || HR_N - HR_EDGE - peaks[count-1] > 3*ECG_FS) return 0;
  int nRR = count-1;
  for (int i = 0; i < nRR; ++i) {
    rr[i] = (float)(peaks[i+1] - peaks[i]) / ECG_FS;
    // Do not discard long/short intervals silently: mark the estimate unavailable.
    if (rr[i] < 0.20f || rr[i] > 3.0f) return 0;
  }
  // Median RR reduces the effect of an isolated missed/extra detection.
  // It reports a typical ventricular rate, not every instantaneous rate.
  for (int i = 1; i < nRR; ++i) {
    float key = rr[i]; int j = i-1;
    while (j >= 0 && rr[j] > key) { rr[j+1] = rr[j]; --j; }
    rr[j+1] = key;
  }
  float median = nRR % 2 ? rr[nRR/2] : 0.5f * (rr[nRR/2-1] + rr[nRR/2]);
  return (int)lroundf(60.0f / median);
}

void heartRateTask(void* pv) {
  static int32_t raw[HR_N];
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    xSemaphoreTake(bufMutex, portMAX_DELAY);
    uint32_t total = totalSamples, epoch = sampleEpoch, acquiredAt = lastSampleMs;
    bool ready = contiguousSamples >= HR_N && millis() - acquiredAt <= 1000;
    if (ready) for (int i = 0; i < HR_N; ++i) raw[i] = ringBuf[(total - HR_N + i) % BUF_SIZE];
    xSemaphoreGive(bufMutex);
    int bpm = ready ? estimateBPM(raw) : 0;
    xSemaphoreTake(monitorMutex, portMAX_DELAY);
    monitor.bpm = bpm;
    monitor.bpmValid = bpm > 0;
    monitor.bpmMs = acquiredAt;
    monitor.bpmEpoch = epoch;
    xSemaphoreGive(monitorMutex);
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000));
  }
}

// ============================================================
// TASK 5: physical display (SSD1306 I2C OLED)
// ============================================================
static bool ecgPin(int p) {
  return p == PIN_SCK || p == PIN_MOSI || p == PIN_MISO || p == PIN_CS;
}

static const char* connectivityName() {
  if (WiFi.status() == WL_CONNECTED) return "WiFi connected";
  if (WiFi.getMode() == WIFI_AP || WiFi.getMode() == WIFI_AP_STA) {
    return WiFi.softAPgetStationNum() ? "AP: client present" : "AP: no client";
  }
  return "WiFi offline";
}

#if ENABLE_SSD1306
static bool displayPinsOK() {
  const int p[] = {OLED_SDA_PIN, OLED_SCL_PIN};
  for (int i = 0; i < 2; ++i) {
    if (p[i] < 0 || ecgPin(p[i]) || p[i] == BUTTON_PIN || p[i] == BUZZER_PIN) return false;
  }
  return p[0] != p[1];
}
#endif

void displayTask(void *pv) {
#if ENABLE_SSD1306
  if (!displayPinsOK()) {
    Serial.println("Display disabled: invalid/conflicting pins");
    vTaskDelete(nullptr); return;
  }
  // Initialize I2C on the selected ESP32-C6 GPIOs.
  if (!Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN)) {
    Serial.println("OLED: I2C initialization failed");
    vTaskDelete(nullptr); return;
  }
  Wire.beginTransmission(OLED_ADDRESS);
  if (Wire.endTransmission() != 0) {
    Serial.println("OLED: no I2C response at configured address");
    vTaskDelete(nullptr); return;
  }
  static Adafruit_SSD1306 oled(OLED_WIDTH, OLED_HEIGHT, &Wire, OLED_RESET);
  // Wire is already initialized, so do not let the display library restart it.
  if (!oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS, true, false)) {
    Serial.println("OLED initialization failed");
    vTaskDelete(nullptr); return;
  }
  oled.setRotation(OLED_ROTATION);
  oled.setTextWrap(false);
  int previousRisk = -1;
  char previous[180] = "";
  for (;;) {
    MonitorView v = getMonitorView();
    char bpm[12] = "--", ai[32], frame[180];
    if (v.bpmFresh) snprintf(bpm, sizeof(bpm), "%d", v.data.bpm);
    if (v.aiFresh) snprintf(ai, sizeof(ai), "AI: %.10s %.0f%%", v.data.label, 100*v.data.score);
    else snprintf(ai, sizeof(ai), "AI: unavailable");
    snprintf(frame, sizeof(frame), "%s|%s|%s|%s|%d", bpm, ai, connectivityName(), checkName(v.data.check), v.ecgFresh);
    if (previousRisk != (int)v.risk || strcmp(frame, previous)) {
      oled.clearDisplay();
      oled.setTextSize(1);
      // Monochrome OLED: use text plus an inverse banner for RED.
      if (v.risk == RED) {
        oled.fillRect(0, 0, OLED_WIDTH, 8, SSD1306_WHITE);
        oled.setTextColor(SSD1306_BLACK);
      } else {
        oled.setTextColor(SSD1306_WHITE);
      }
      oled.setCursor(0, 0); oled.print("STATUS: "); oled.print(riskName(v.risk));
      oled.setTextColor(SSD1306_WHITE);
      oled.setTextSize(2); oled.setCursor(0, 12); oled.print(bpm); oled.print(" BPM");
      oled.setTextSize(1);
      oled.setCursor(0, 32); oled.print(connectivityName());
      oled.setCursor(0, 40); oled.print(v.ecgFresh ? "ECG data received" : "ECG unavailable");
      oled.setCursor(0, 48); oled.print(ai);
      oled.setCursor(0, 56); oled.print(checkName(v.data.check));
      oled.display();
      previousRisk = v.risk;
      snprintf(previous, sizeof(previous), "%s", frame);
    }
    vTaskDelay(pdMS_TO_TICKS(500));
  }
#else
  Serial.println("Physical display disabled: ENABLE_SSD1306 is 0");
  vTaskDelete(nullptr);
#endif
}

// ============================================================
// TASK 6: button response check (bench-only, NOT a consciousness test)
// Timing inspiration: graded observation in NEWS2; PASS pre-alarm/full alarm.
// Audio inspiration: IEC 60601-1-8 historical tone range and NFPA PASS report.
// Neither the timing nor single tones are validated medical/rescue specifications.
// NEWS2: https://www.rcp.ac.uk/resources/national-early-warning-score-news-2/
// PASS: https://www.nist.gov/el/fire-research-division-73300/firegov-fire-service/electronic-safety-equipment
// PASS report: https://content.nfpa.org/-/media/Project/Storefront/Catalog/Files/Research/Research-Foundation/Reports/RFPASSAudibility.pdf
// Use safe bench sound levels; PWM frequency alone does not determine loudness.
// ============================================================
static uint32_t checkInterval(RiskLevel r) {
  return r == RED ? CHECK_RED_MS : r == YELLOW ? CHECK_YELLOW_MS : CHECK_GREEN_MS;
}

static bool buzzerReady() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcAttach(BUZZER_PIN, ATTENTION_HZ, 8);
#else
  // ESP32-C6 normally uses Arduino-ESP32 3.x; legacy core not supported here.
  return false;
#endif
}
static bool setBuzzer(uint32_t hz) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if (hz) return ledcWriteTone(BUZZER_PIN, hz) != 0;
  return ledcWrite(BUZZER_PIN, 0);
#else
  return false;
#endif
}

void buttonTask(void* pv) {
  if (BUTTON_PIN < 0 || BUZZER_PIN < 0) {
    publishCheck(CHECK_DISABLED);
    Serial.println("Response check disabled: assign BUTTON_PIN and BUZZER_PIN");
    vTaskDelete(nullptr); return;
  }
  if (BUTTON_PIN == BUZZER_PIN || ecgPin(BUTTON_PIN) || ecgPin(BUZZER_PIN)
#if ENABLE_SSD1306
      || BUTTON_PIN == OLED_SDA_PIN || BUTTON_PIN == OLED_SCL_PIN
      || BUZZER_PIN == OLED_SDA_PIN || BUZZER_PIN == OLED_SCL_PIN
#endif
      ) { publishCheck(CHECK_FAULT); Serial.println("Response check: conflicting GPIOs"); vTaskDelete(nullptr); return; }
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  if (!buzzerReady() || !setBuzzer(0)) {
    publishCheck(CHECK_FAULT); Serial.println("Response check: buzzer PWM failed"); vTaskDelete(nullptr); return;
  }
  CheckState state = CHECK_WAITING;
  publishCheck(state);
  uint32_t started = millis(), interval = checkInterval(getMonitorView().risk);
  uint32_t promptStart = 0, rescueStart = 0, resetStart = 0;
  bool raw = digitalRead(BUTTON_PIN) == LOW, stable = raw;
  bool armed = false, resetHolding = false;
  uint32_t changed = millis(), lastTone = 0;
  for (;;) {
    uint32_t now = millis();
    bool reading = digitalRead(BUTTON_PIN) == LOW;
    if (reading != raw) { raw = reading; changed = now; }
    bool pressed = false;
    if (raw != stable && now - changed >= BUTTON_DEBOUNCE_MS) {
      stable = raw; pressed = stable;
    }
    uint32_t toneHz = 0;
    MonitorView v = getMonitorView();
    if (state == CHECK_WAITING) {
      // A worsening state can shorten a pending check; improvement never postpones it.
      uint32_t candidate = checkInterval(v.risk);
      if (candidate < interval) interval = candidate;
      if (now - started >= interval) {
        state = CHECK_PROMPT; promptStart = now;
        // A button already held down cannot acknowledge a new prompt.
        armed = !stable && !raw;
        publishCheck(state);
        Serial.println("[CHECK] New response prompt");
      }
    }
    if (state == CHECK_PROMPT) {
      if (!stable && !raw) armed = true;
      // A press after the deadline must not silently cancel the escalation.
      if (now - promptStart >= RESPONSE_MS) {
        state = CHECK_RESCUE; rescueStart = now;
        armed = false; resetHolding = false;
        publishCheck(state);
        Serial.println("[CHECK] NO RESPONSE: local rescue alarm latched");
      } else if (armed && pressed) {
        state = CHECK_WAITING; started = now; publishCheck(state);
        interval = checkInterval(getMonitorView().risk);
        Serial.println("[CHECK] Button acknowledged (not proof of consciousness)");
      } else {
        // Gentle pattern is a timing choice; loudness also depends on the transducer.
        toneHz = ((now - promptStart) % 1000 < 200) ? ATTENTION_HZ : 0;
      }
    }
    if (state == CHECK_RESCUE) {
      // Deliberate manual reset: release after escalation, then hold for 3 seconds.
      if (!stable && !raw) { armed = true; resetHolding = false; }
      if (armed && pressed) { resetHolding = true; resetStart = now; }
      if (resetHolding && !raw) resetHolding = false;
      if (resetHolding && stable && raw && now - resetStart >= RESCUE_RESET_HOLD_MS) {
        state = CHECK_WAITING; started = now; publishCheck(state);
        interval = checkInterval(getMonitorView().risk);
        Serial.println("[CHECK] Manual alarm reset; no clinical conclusion");
      } else {
        toneHz = ((now - rescueStart) % 500 < 350) ? RESCUE_HZ : 0;
      }
    }
    if (toneHz != lastTone) {
      if (!setBuzzer(toneHz)) {
        setBuzzer(0); publishCheck(CHECK_FAULT);
        Serial.println("[CHECK] Buzzer command failed; response checking stopped");
        vTaskDelete(nullptr); return;
      }
      lastTone = toneHz;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}


// ============================================================
//  SETUP / LOOP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  // Reset reason is an esp_reset_reason_t value (see ESP-IDF documentation).
  Serial.printf("Last reset reason: %d\n", (int)esp_reset_reason());

  bufMutex = xSemaphoreCreateMutex();
  aiMutex  = xSemaphoreCreateMutex();
  monitorMutex = xSemaphoreCreateMutex();
  if (!bufMutex || !aiMutex || !monitorMutex) {
    Serial.println("ERROR: could not allocate monitor mutexes");
    while (true) delay(1000);
  }

  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, -1);

  if (maxInit()) {
    Serial.println("MAX30003 OK");
  } else {
    Serial.println("ERROR: MAX30003 not found! Restarting...");
    delay(3000);
    ESP.restart();
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                 // disable power saving to reduce latency and disconnections
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(250);

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Open in browser: http://");
    Serial.println(WiFi.localIP());
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.setSleep(false);
    WiFi.softAP(AP_SSID, AP_PASS);
    Serial.print("WiFi unavailable. Access point '");
    Serial.print(AP_SSID);
    Serial.print("' -> http://");
    Serial.println(WiFi.softAPIP());
  }

  // ECG acquisition has the highest application task priority.
  // Response/HR tasks have priority 2; network, AI and display use priority 1.
  xTaskCreate(taskECG, "ecg", 4096,  nullptr, 3, nullptr);
  xTaskCreate(taskWeb, "web", 8192,  nullptr, 1, nullptr);
  xTaskCreate(taskAI,  "ai",  16384, nullptr, 1, nullptr);   // inference requires a large stack
  if (xTaskCreate(heartRateTask, "hr", 4096, nullptr, 2, nullptr) != pdPASS)
    Serial.println("ERROR: heartRateTask creation failed");
  if (xTaskCreate(displayTask, "display", 4096, nullptr, 1, nullptr) != pdPASS)
    Serial.println("ERROR: displayTask creation failed");
  if (xTaskCreate(buttonTask, "button", 4096, nullptr, 2, nullptr) != pdPASS) {
    publishCheck(CHECK_FAULT);
    Serial.println("ERROR: buttonTask creation failed");
  }
}

void loop() {
  // diagnostics each second: healthy acquisition should yield about 128 samples/s
  static uint32_t lastTot = 0;
  xSemaphoreTake(bufMutex, portMAX_DELAY);
  uint32_t tot = totalSamples;
  xSemaphoreGive(bufMutex);
  Serial.printf("samples/s: %u | RSSI: %d dBm | free heap: %u\n",
                (unsigned)(tot - lastTot), WiFi.RSSI(), (unsigned)ESP.getFreeHeap());
  lastTot = tot;
  vTaskDelay(pdMS_TO_TICKS(1000));
}
