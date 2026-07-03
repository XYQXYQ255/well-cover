#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_NeoPixel.h>

// ============ CONFIG ============
const char* AP_SSID = "WellSafety";
const char* AP_PASS = "12345678";

// I2C: AHT20
const int I2C_SDA = 41, I2C_SCL = 42;
const uint8_t AHT20_ADDR = 0x38;

// ADC pins (ESP32-S3 ADC1)
const int ADC_LM386 = 1;   // noise
const int ADC_DUST  = 2;   // light sensor (dust)
const int ADC_GAS   = 3;   // MQ gas sensor

// GPIO
const int PIN_SPRAY = 10;  // spray relay
const int PIN_BUZZ  = 7;   // alert buzzer (LEDC)
const int PIN_LED   = 8;   // WS2812 data
const int NUMPIXELS = 8;   // 8-bead strip

// Thresholds
const float TEMP_HIGH    = 40.0f;
const float TEMP_WARN    = 35.0f;
const float HUMID_HIGH   = 90.0f;
const float HUMID_DRY    = 20.0f;  // dry = dust risk
const int   NOISE_WARN   = 80;     // ~dB
const int   NOISE_DANGER = 95;
const float DUST_SPRAY   = 30.0f;  // dust index % → spray
const float GAS_WARN     = 2.0f;   // gas index multiplier

// Spray timing
const int SPRAY_DURATION = 5000;
const int SPRAY_COOLDOWN = 30000;

// MQ preheat
const int MQ_PREHEAT_MS = 45000;

// ============ STATE ============
// AHT20
float temperature = 25.0, humidity = 50.0;
bool ath20Ok = false;

// LM386
float noiseDB = 45.0, noisePeak = 45.0;
int noiseSamples[64];

// 光敏 dust
float dustIndex = 0;       // 0-100%
int dustBaseline = 2800;   // calibrated in clean air
bool dustCalibrated = false;

// MQ gas
float gasIndex = 1.0;      // 1.0 = baseline
int gasBaseline = 800;
bool gasReady = false;

// Spray
bool spraying = false;
unsigned long sprayStart = 0;
unsigned long sprayLastEnd = 0;
int sprayTotalSec = 0;     // cumulative spray seconds (water usage)

// LED illumination
int ledBrightness = 0;       // 0-255
String ledMode = "auto";     // auto / manual / off
int ledManualBrightness = 128;
unsigned long lastLEDUpdate = 0;

// Mode
String userMode = "welding"; // welding / cutting / inspection / emergency

// Timing
unsigned long lastAHT20=0, lastADC=0, lastSpray=0;
unsigned long bootTime = 0;

// ============ OBJECTS ============
WebServer server(80);
Adafruit_NeoPixel strip(NUMPIXELS, PIN_LED, NEO_GRB + NEO_KHZ800);

// ============ FORWARD ============
extern const char INDEX_HTML[] PROGMEM;
void handleRoot();
void handleAPIState();
void handleAPIControl();
bool initAHT20();
bool readAHT20();
void sampleAudio();
void readDust();
void readGas();
void updateLED();
void evaluateSafety();
void triggerSpray(const char* reason);
String stateJson();

// ============ AHT20 ============
bool initAHT20() {
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.beginTransmission(AHT20_ADDR); Wire.write(0xBA);
  if (Wire.endTransmission() != 0) return false;
  delay(20);
  Wire.beginTransmission(AHT20_ADDR);
  Wire.write(0xBE); Wire.write(0x08); Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;
  delay(10);
  return true;
}

bool ath20Ready() {
  Wire.beginTransmission(AHT20_ADDR);
  Wire.write(0x71);
  if (Wire.endTransmission() != 0) return false;
  Wire.requestFrom(AHT20_ADDR, (uint8_t)1);
  if (!Wire.available()) return false;
  return (Wire.read() & 0x18) == 0x18;
}

bool readAHT20() {
  if (!ath20Ok) return false;
  Wire.beginTransmission(AHT20_ADDR);
  Wire.write(0xAC); Wire.write(0x33); Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;
  delay(80);
  Wire.requestFrom(AHT20_ADDR, (uint8_t)7);
  if (Wire.available() < 7) return false;
  uint8_t data[7];
  for (int i = 0; i < 7; i++) data[i] = Wire.read();
  if (data[0] & 0x80) return false;
  uint32_t rawH = ((uint32_t)data[1] << 12) | ((uint32_t)data[2] << 4) | (data[3] >> 4);
  uint32_t rawT = (((uint32_t)data[3] & 0x0F) << 16) | ((uint32_t)data[4] << 8) | data[5];
  humidity = (rawH / 1048576.0f) * 100.0f;
  temperature = (rawT / 1048576.0f) * 200.0f - 50.0f;
  return true;
}

// ============ LM386 AUDIO ============
void sampleAudio() {
  int sum = 0, peak = 0;
  for (int i = 0; i < 64; i++) {
    int v = analogRead(ADC_LM386);
    noiseSamples[i] = v;
    int ac = v - 2048;  // remove DC bias (3.3V/2 ≈ 2048)
    sum += ac * ac;
    if (abs(ac) > peak) peak = abs(ac);
  }
  float rms = sqrt((float)sum / 64.0f);
  // Rough calibration: 0-4095 ADC swing → ~35-105 dB range
  noiseDB = 35.0f + (rms / 2048.0f) * 70.0f;
  if (noiseDB < 35) noiseDB = 35;
  if (noiseDB > 110) noiseDB = 110;
  noisePeak = 35.0f + ((float)peak / 2048.0f) * 70.0f;
}

// ============ DUST (LIGHT SENSOR) ============
void readDust() {
  int raw = analogRead(ADC_DUST);
  if (!dustCalibrated) {
    // Auto-calibrate: treat highest reading as clean air
    if (raw > dustBaseline) dustBaseline = raw;
    dustIndex = 0;
    if (millis() - bootTime > 10000) dustCalibrated = true;
  } else {
    // Keep baseline slowly adapting upward (cleaner air)
    if (raw > dustBaseline) dustBaseline = raw;
    // Dust blocks light → ADC drops → index rises
    float idx = (dustBaseline - raw) / (float)dustBaseline * 100.0f;
    if (idx < 0) idx = 0;
    dustIndex = dustIndex * 0.7f + idx * 0.3f;
  }
}

// ============ MQ GAS ============
void readGas() {
  int raw = analogRead(ADC_GAS);
  if (!gasReady) {
    if (millis() - bootTime > MQ_PREHEAT_MS) {
      gasReady = true;
      gasBaseline = raw;
    }
    gasIndex = 1.0;
    return;
  }
  // Slow drift correction: gasBaseline tracks clean air
  if (raw < gasBaseline) gasBaseline = raw + (gasBaseline - raw) * 0.99f;
  gasIndex = (float)raw / (float)gasBaseline;
  if (gasIndex < 0.9f) gasIndex = 1.0f;
}

// ============ LED ILLUMINATION ============
void updateLED() {
  if (ledMode == "off") {
    if (ledBrightness != 0) {
      strip.setBrightness(0);
      strip.fill(strip.Color(255,220,180));
      strip.show();
      ledBrightness = 0;
    }
    return;
  }
  if (ledMode == "manual") {
    if (ledBrightness != ledManualBrightness) {
      ledBrightness = ledManualBrightness;
      strip.setBrightness(ledBrightness);
      strip.fill(strip.Color(255,220,180)); // warm white
      strip.show();
    }
    return;
  }
  // Auto mode: dark underground → bright; bright env → dim
  // Sensor outputs LOW ADC in bright light, HIGH ADC in dark
  if (ledMode == "auto") {
    int raw = analogRead(ADC_DUST);
    float ratio = (float)raw / (float)dustBaseline;
    if (ratio > 1.0f) ratio = 1.0f;
    if (ratio < 0.0f) ratio = 0.0f;
    int target = (int)(ratio * 255);  // dark→high ADC→bright LED
    target = ledBrightness + (target - ledBrightness) * 0.3f;
    if (abs(target - ledBrightness) >= 3) {
      ledBrightness = target;
      strip.setBrightness(ledBrightness);
      strip.fill(strip.Color(255,220,180));
      strip.show();
    }
  }
}

// ============ SPRAY ============
void triggerSpray(const char* reason) {
  if (spraying) return;
  if (millis() - sprayLastEnd < SPRAY_COOLDOWN) return;
  spraying = true;
  sprayStart = millis();
  digitalWrite(PIN_SPRAY, HIGH);
  Serial.printf("SPRAY: %s\n", reason);
}

void updateSpray() {
  if (!spraying) return;
  if (millis() - sprayStart >= SPRAY_DURATION) {
    spraying = false;
    digitalWrite(PIN_SPRAY, LOW);
    sprayTotalSec += SPRAY_DURATION / 1000;
    sprayLastEnd = millis();
    Serial.println("SPRAY: off");
  }
}

// ============ SAFETY EVALUATION ============
void evaluateSafety() {
  // Emergency mode: continuous spray
  if (userMode == "emergency") {
    if (!spraying) triggerSpray("emergency");
    return;
  }

  // Leaving emergency: stop if was emergency-triggered
  static String lastMode = "";
  if (lastMode == "emergency" && userMode != "emergency") {
    if (spraying) { spraying = false; digitalWrite(PIN_SPRAY, LOW); }
    digitalWrite(PIN_BUZZ, LOW);
  }
  lastMode = userMode;

  // Dust explosion risk: dry + dusty → spray
  if (dustIndex > DUST_SPRAY && humidity < HUMID_DRY) {
    triggerSpray("dust_dry");
  }
  // Hot + dusty → spray
  if (dustIndex > DUST_SPRAY && temperature > TEMP_WARN) {
    triggerSpray("dust_hot");
  }
  // Inspection mode: manual only, no auto spray
  if (userMode == "inspection") return;
}

// ============ JSON ============
String stateJson() {
  String s = "{";
  s += "\"temp\":" + String(temperature,1) + ",\"hum\":" + String(humidity,1) + ",";
  s += "\"ath20Ok\":" + String(ath20Ok?1:0) + ",";
  s += "\"noise\":" + String(noiseDB,0) + ",\"noisePeak\":" + String(noisePeak,0) + ",";
  s += "\"dust\":" + String(dustIndex,1) + ",\"dustBase\":" + String(dustBaseline) + ",\"dustCal\":" + String(dustCalibrated?1:0) + ",";
  s += "\"gas\":" + String(gasIndex,2) + ",\"gasBase\":" + String(gasBaseline) + ",\"gasReady\":" + String(gasReady?1:0) + ",";
  s += "\"spraying\":" + String(spraying?1:0) + ",\"spraySec\":" + String(sprayTotalSec) + ",";
  s += "\"led\":" + String(ledBrightness) + ",\"ledMode\":\"" + ledMode + "\",\"ledManual\":" + String(ledManualBrightness) + ",";
  s += "\"mode\":\"" + userMode + "\",";
  s += "\"uptime\":" + String((millis()-bootTime)/1000);
  s += "}";
  return s;
}

// ============ HTTP ============
void handleRoot() { server.send_P(200, "text/html", INDEX_HTML); }
void handleAPIState() { server.send(200, "application/json", stateJson()); }
void handleAPIControl() {
  if (server.method() != HTTP_POST) { server.send(405, "text/plain", "Method Not Allowed"); return; }
  for (int i = 0; i < server.args(); i++) {
    String k = server.argName(i), v = server.arg(i);
    if (k == "mode") {
      userMode = v;
      Serial.printf("Mode: %s\n", v.c_str());
    }
    else if (k == "spray" && v == "1") triggerSpray("manual");
    else if (k == "spray" && v == "0" && spraying) {
      spraying = false; digitalWrite(PIN_SPRAY, LOW);
    }
    else if (k == "calDust") { dustBaseline = analogRead(ADC_DUST); dustCalibrated = true; }
    else if (k == "calGas")  { gasBaseline = analogRead(ADC_GAS); gasReady = true; }
    else if (k == "buzz" && v == "1") digitalWrite(PIN_BUZZ, HIGH);
    else if (k == "buzz" && v == "0") digitalWrite(PIN_BUZZ, LOW);
    else if (k == "led") { ledManualBrightness = v.toInt(); ledManualBrightness = constrain(ledManualBrightness,0,255); if(ledMode=="manual")ledBrightness=-1; }
    else if (k == "ledMode") { ledMode = v; ledBrightness = -1; }
  }
  server.send(200, "application/json", "{\"ok\":1}");
}

// ============ EMBEDDED HTML ============
const char INDEX_HTML[] PROGMEM = R"=====(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1.0,user-scalable=no">
<title>井下作业安全监护</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
:root{--bg:#060d13;--surface:#0e1723;--elevated:#152133;--border:#1d2f44;--text:#e4ebf2;--dim:#70869c;--muted:#425870;--accent:#e8482e;--green:#1db854;--amber:#f08c00;--blue:#4a8fd9;--teal:#2ea8a2;--radius:10px;--radius-sm:6px}
body{font-family:system-ui,sans-serif;background:linear-gradient(180deg,#060d13,#0c1622);color:var(--text);min-height:100dvh;padding:8px;max-width:800px;margin:0 auto;user-select:none}
.topbar{display:flex;align-items:center;gap:8px;padding:10px 14px;background:var(--surface);border:1px solid var(--border);border-left:3px solid var(--amber);border-radius:var(--radius);margin-bottom:8px;flex-wrap:wrap}
.topbar .brand{display:flex;align-items:center;gap:8px;flex:1}
.topbar .icon{width:36px;height:36px;border-radius:6px;background:linear-gradient(135deg,#f08c00,#e8482e);display:flex;align-items:center;justify-content:center;font-size:18px;flex-shrink:0}
.topbar h1{font-size:15px;font-weight:600}.topbar span{font-size:10px;color:var(--dim);display:block}
.status{display:flex;align-items:center;gap:4px;font-size:11px;padding:4px 10px;border-radius:14px;font-weight:500}
.status.ok{background:rgba(29,184,84,.12);color:var(--green)}.status.warn{background:rgba(240,140,0,.12);color:var(--amber)}.status.danger{background:rgba(232,72,46,.12);color:var(--accent)}
.status .dot{width:7px;height:7px;border-radius:50%}.status.ok .dot{background:var(--green)}.status.warn .dot{background:var(--amber)}.status.danger .dot{background:var(--accent)}
.timer{font-size:18px;font-weight:700;font-variant-numeric:tabular-nums;min-width:60px;text-align:right}
.panel{background:var(--surface);border:1px solid var(--border);border-left:2px solid transparent;border-radius:var(--radius);padding:14px;margin-bottom:8px;transition:border-left-color .3s}
.panel h3{font-size:11px;font-weight:600;color:var(--dim);margin-bottom:10px;text-transform:uppercase;letter-spacing:.5px;display:flex;align-items:center;gap:6px}
.panel h3::before{content:'';width:8px;height:8px;border-radius:2px;background:var(--amber);opacity:.6;flex-shrink:0}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:8px}@media(max-width:640px){.grid{grid-template-columns:1fr}}
.mode-bar{display:flex;gap:3px;margin-bottom:8px;background:var(--surface);border:1px solid var(--border);border-radius:var(--radius);padding:4px}
.mode-bar button{flex:1;padding:8px 4px;border:none;background:transparent;color:var(--dim);font-size:10px;font-weight:600;cursor:pointer;border-radius:5px;font-family:inherit;transition:all .15s;position:relative}
.mode-bar button.active{background:var(--accent);color:#fff;box-shadow:0 0 12px rgba(232,72,46,.3)}
.mode-bar button.active::after{content:'';position:absolute;bottom:-5px;left:50%;transform:translateX(-50%);width:6px;height:3px;border-radius:0 0 3px 3px;background:var(--accent)}

.gauge-row{display:flex;gap:8px}
.gauge{flex:1;text-align:center;padding:10px 6px;background:var(--elevated);border-radius:var(--radius-sm);border:1px solid var(--border)}
.gauge .val{font-size:28px;font-weight:900;line-height:1.1}.gauge .lbl{font-size:9px;color:var(--dim);margin-top:2px}
.gauge.danger .val{color:var(--accent)}.gauge.danger{border-color:rgba(232,72,46,.3);box-shadow:inset 0 0 20px rgba(232,72,46,.06)}
.gauge.warn .val{color:var(--amber)}.gauge.warn{border-color:rgba(240,140,0,.3)}
.gauge.ok .val{color:var(--green)}.gauge.ok{border-color:rgba(29,184,84,.2)}

.wave-canvas{width:100%;height:100px;display:block;border-radius:var(--radius-sm);background:var(--elevated)}
.noise-meter{display:flex;align-items:center;gap:6px;margin-top:6px}
.noise-bar{flex:1;height:8px;border-radius:4px;background:var(--elevated);overflow:hidden}
.noise-fill{height:100%;border-radius:4px;transition:width .3s}
.noise-val{font-size:11px;font-weight:700;min-width:42px;text-align:right}

.bar-row{margin-top:8px}
.bar-label{display:flex;justify-content:space-between;font-size:10px;margin-bottom:2px}
.bar-label .l{color:var(--dim)}.bar-label .r{font-weight:600}
.bar-track{height:10px;border-radius:5px;background:var(--elevated);overflow:hidden}
.bar-fill{height:100%;border-radius:5px;transition:width .5s}

.btn{padding:8px 16px;border-radius:6px;border:1px solid var(--border);background:var(--elevated);color:var(--text);font-size:12px;font-weight:600;cursor:pointer;font-family:inherit;transition:all .15s}
.btn:hover{border-color:var(--amber)}.btn.primary{background:var(--accent);border-color:var(--accent);color:#fff}.btn.primary:hover{opacity:.85;box-shadow:0 0 14px rgba(232,72,46,.25)}
.btn-row{display:flex;gap:6px;flex-wrap:wrap;margin-top:8px}

.evt-log{max-height:150px;overflow-y:auto;font-size:10px}
.evt-item{padding:5px 8px;border-bottom:1px solid var(--border);display:flex;justify-content:space-between;gap:8px}
.evt-item .t{color:var(--dim);flex-shrink:0}.evt-item .warn{color:var(--amber)}.evt-item .danger{color:var(--accent)}

.alert-overlay{position:fixed;top:0;left:0;width:100%;height:100%;background:rgba(180,20,0,.94);z-index:200;display:none;flex-direction:column;align-items:center;justify-content:center;text-align:center;padding:20px}
.alert-overlay.show{display:flex}
.alert-overlay::before{content:'';position:absolute;top:0;left:0;right:0;height:4px;background:repeating-linear-gradient(90deg,var(--amber) 0,var(--amber) 16px,transparent 16px,transparent 32px)}
.alert-title{font-size:28px;font-weight:900;color:#fff;margin-bottom:8px}
.alert-sub{font-size:14px;color:rgba(255,255,255,.8);margin-bottom:20px}
.alert-btn{padding:10px 24px;border-radius:8px;border:2px solid rgba(255,255,255,.4);background:transparent;color:#fff;font-size:14px;cursor:pointer;font-family:inherit;font-weight:700}
.alert-btn:hover{background:rgba(255,255,255,.1);border-color:#fff}
</style>
</head>
<body>
<div class="topbar">
  <div class="brand"><div class="icon">&#9883;</div><div><h1>井下作业安全监护</h1><span>粉尘 · 噪音 · 气体 · 温湿度</span></div></div>
  <div class="status ok" id="connStatus"><span class="dot"></span><span id="connText">已连接</span></div>
  <div class="timer" id="uptime">00:00</div>
</div>
<div class="mode-bar" id="modeBar">
  <button class="active" onclick="setMode('welding')">&#128293; 电焊</button>
  <button onclick="setMode('cutting')">&#9881; 切割</button>
  <button onclick="setMode('inspection')">&#128270; 巡检</button>
  <button onclick="setMode('emergency')" style="color:var(--accent)">&#9888; 紧急</button>
</div>
<div class="grid">
  <div class="panel"><h3>&#128266; 噪音监测</h3>
    <canvas class="wave-canvas" id="waveCanvas" width="280" height="100"></canvas>
    <div class="noise-meter">
      <span style="font-size:10px;color:var(--dim)">dB</span>
      <div class="noise-bar"><div class="noise-fill" id="noiseFill" style="width:40%;background:var(--green)"></div></div>
      <span class="noise-val" id="noiseVal">45</span>
    </div>
    <div style="display:flex;justify-content:space-between;font-size:9px;color:var(--muted);margin-top:2px">
      <span>35</span><span>安全</span><span style="color:var(--amber)">80 警告</span><span style="color:var(--accent)">95 危险</span><span>110</span>
    </div>
  </div>
  <div class="panel"><h3>&#127777; 温湿度</h3>
    <div class="gauge-row">
      <div class="gauge" id="gTemp"><div class="val">25°</div><div class="lbl">温度</div></div>
      <div class="gauge" id="gHum"><div class="val">50%</div><div class="lbl">湿度</div></div>
    </div>
    <div style="display:flex;justify-content:space-around;font-size:9px;color:var(--muted);margin-top:6px">
      <span>高温 &#8805;35°C</span><span>干燥 &#8804;20%</span><span>高湿 &#8805;90%</span>
    </div>
  </div>
</div>
<div class="grid">
  <div class="panel"><h3>&#128168; 粉尘 + 气体</h3>
    <div class="bar-row">
      <div class="bar-label"><span class="l">粉尘浓度</span><span class="r" id="dustVal">0%</span></div>
      <div class="bar-track"><div class="bar-fill" id="dustBar" style="width:0%;background:var(--amber)"></div></div>
    </div>
    <div class="bar-row">
      <div class="bar-label"><span class="l">可燃气体</span><span class="r" id="gasVal">1.0x</span></div>
      <div class="bar-track"><div class="bar-fill" id="gasBar" style="width:20%;background:var(--accent)"></div></div>
    </div>
    <div style="font-size:9px;color:var(--muted);margin-top:4px">
      粉尘 &#8805;30% 自动喷淋 | 气体 &#8805;2x 危险
    </div>
  </div>
  <div class="panel"><h3>&#128167; 喷淋 + &#128161; 照明</h3>
    <div style="display:flex;gap:10px;align-items:center;margin-bottom:10px">
      <div style="text-align:center;flex:1">
        <span style="font-size:22px;font-weight:900;color:var(--teal)" id="sprayStatus">待机</span>
        <div style="font-size:9px;color:var(--dim)">喷淋</div>
      </div>
      <div style="text-align:center;flex:1">
        <span style="font-size:22px;font-weight:900;color:var(--amber)" id="ledStatus">--</span>
        <div style="font-size:9px;color:var(--dim)">照明</div>
      </div>
    </div>
    <div class="btn-row" style="justify-content:center;margin-bottom:8px">
      <button class="btn primary" id="sprayBtn" onclick="toggleSpray()">&#128167; 手动喷淋</button>
      <button class="btn" onclick="calibrate()">&#9881; 校准传感器</button>
    </div>
    <div style="display:flex;gap:4px;align-items:center;margin-top:4px">
      <button class="btn" style="font-size:10px;padding:4px 8px" id="ledAutoBtn" onclick="setLedMode('auto')">自动</button>
      <button class="btn" style="font-size:10px;padding:4px 8px" id="ledManualBtn" onclick="setLedMode('manual')">手动</button>
      <button class="btn" style="font-size:10px;padding:4px 8px" id="ledOffBtn" onclick="setLedMode('off')">关闭</button>
      <input type="range" id="ledSlider" min="0" max="255" value="128" oninput="setLedBrightness(this.value)" style="flex:1;accent-color:var(--amber)" title="手动亮度">
    </div>
  </div>
</div>
<div class="panel"><h3>&#128196; 安全事件</h3>
  <div class="evt-log" id="eventLog"><div style="color:var(--dim);font-size:10px;text-align:center;padding:10px">系统就绪</div></div>
  <div class="btn-row">
    <button class="btn" onclick="clearEvents()">&#128465; 清除</button>
  </div>
</div>
<div class="alert-overlay" id="alertOverlay">
  <div class="alert-title" id="alertTitle">&#9888; 安全告警</div>
  <div class="alert-sub" id="alertSub"></div>
  <button class="alert-btn" onclick="dismissAlert()">确认 / 解除</button>
</div>
<script>
// State
let temp=25,hum=50,noise=45,noisePeak=45,dust=0,gas=1,spraying=false,spraySec=0,gMode='welding';
let waveData=new Array(64).fill(0),events=[],alertActive=false,alertCooldown={};

// Waveform
function drawWave(){
  let c=document.getElementById('waveCanvas'),W=c.width,H=c.height,ctx=c.getContext('2d');
  ctx.clearRect(0,0,W,H);
  ctx.strokeStyle='#4d8fd9';ctx.lineWidth=1.5;ctx.beginPath();
  for(let i=0;i<waveData.length;i++){
    let x=i/W*waveData.length*W, y=H/2-(waveData[i]-2048)/2048*(H/2-4);
    i==0?ctx.moveTo(x,y):ctx.lineTo(x,y);
  }ctx.stroke();
  // Threshold lines
  ctx.setLineDash([4,6]);ctx.strokeStyle='rgba(245,158,11,.4)';ctx.lineWidth=1;
  let thY=H/2-((mapNoise(80)-35)/70)*(H/2-4);
  ctx.beginPath();ctx.moveTo(0,thY);ctx.lineTo(W,thY);ctx.stroke();
  ctx.setLineDash([]);
}

function mapNoise(n){return n<35?35:n>110?110:n}
function noisePct(n){return((n-35)/70*100).toFixed(0)}

// Events
function log(txt,cls){
  let ts=new Date().toTimeString().slice(0,8);
  events.unshift({time:ts,txt,cls:cls||''});
  if(events.length>60)events.length=60;
  renderEvents();
}
function renderEvents(){
  let h='';events.forEach(e=>{h+='<div class="evt-item"><span class="t">'+e.time+'</span><span class="'+e.cls+'">'+e.txt+'</span></div>'});
  document.getElementById('eventLog').innerHTML=h||'<div style="color:var(--dim);font-size:10px;text-align:center;padding:10px">暂无事件</div>';
}
function clearEvents(){events=[];renderEvents()}

// Mode
function setMode(m){
  gMode=m;alertCooldown={};dismissAlert();
  document.querySelectorAll('#modeBar button').forEach(b=>b.className='');
  document.getElementById('modeBar').querySelectorAll('button').forEach(b=>{
    if(b.textContent.includes(m==='welding'?'电焊':m==='cutting'?'切割':m==='inspection'?'巡检':'紧急'))b.className='active';
  });
  fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({mode:m})});
  if(m!=='emergency'){document.getElementById('connStatus').className='status ok';document.getElementById('connText').textContent='已连接';}
  log('切换模式: '+m,'');
}

// Spray
function toggleSpray(){
  let p=spraying?'0':'1';
  fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({spray:p})});
}

// Calibration
function calibrate(){
  fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({calDust:'1',calGas:'1'})});
  log('传感器校准','');
}

// LED
function setLedMode(m){
  let ab=document.getElementById('ledAutoBtn'),mb=document.getElementById('ledManualBtn'),ob=document.getElementById('ledOffBtn');
  ab.style.background=mb.style.background=ob.style.background='';ab.style.color=mb.style.color=ob.style.color='';
  if(m==='auto'){ab.style.background='var(--amber)';ab.style.color='#fff';}
  else if(m==='manual'){mb.style.background='var(--amber)';mb.style.color='#fff';}
  else{ob.style.background='var(--amber)';ob.style.color='#fff';}
  fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({ledMode:m})});
}
function setLedBrightness(v){
  fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({led:v})});
  setLedMode('manual');
}

// Alert
let lastAlertMsg='';
function showAlert(title,sub){
  if(alertActive&&lastAlertMsg===sub)return;
  if(alertCooldown[sub]&&Date.now()<alertCooldown[sub])return;
  alertActive=true;lastAlertMsg=sub;
  document.getElementById('alertTitle').textContent=title;
  document.getElementById('alertSub').textContent=sub;
  document.getElementById('alertOverlay').classList.add('show');
}
function dismissAlert(){alertActive=false;alertCooldown[lastAlertMsg]=Date.now()+10000;document.getElementById('alertOverlay').classList.remove('show')}

// Poll
function pollState(){
  fetch('/api/state').then(r=>r.json()).then(d=>{
    temp=d.temp;hum=d.hum;noise=d.noise;noisePeak=d.noisePeak;
    dust=d.dust;gas=d.gas;spraying=d.spraying;spraySec=d.spraySec;
    gMode=d.mode;

    let hasRisk=gas>=2||temp>=40||noise>=95||(dust>=30&&hum<=20);
    let cs=document.getElementById('connStatus'),ct=document.getElementById('connText');
    if(gMode==='emergency'){cs.className='status danger';ct.textContent='紧急模式';}
    else if(hasRisk){cs.className='status warn';ct.textContent='有风险';}
    else{cs.className='status ok';ct.textContent='已连接';}

    // Temp gauge
    let gt=document.getElementById('gTemp');
    gt.className='gauge'+(temp>=40?' danger':temp>=35?' warn':' ok');
    gt.querySelector('.val').textContent=temp.toFixed(1)+'°';

    // Hum gauge
    let gh=document.getElementById('gHum');
    gh.className='gauge'+(hum>=90?' danger':hum<=20?' warn':' ok');
    gh.querySelector('.val').textContent=hum.toFixed(0)+'%';

    // Noise
    document.getElementById('noiseVal').textContent=Math.round(noise);
    let np=noisePct(noise);
    document.getElementById('noiseFill').style.width=np+'%';
    document.getElementById('noiseFill').style.background=noise>=95?'var(--accent)':noise>=80?'var(--amber)':'var(--green)';

    // Dust
    document.getElementById('dustVal').textContent=dust.toFixed(0)+'%';
    document.getElementById('dustBar').style.width=dust+'%';
    document.getElementById('dustBar').style.background=dust>=30?'var(--accent)':dust>=15?'var(--amber)':'var(--teal)';

    // Gas
    document.getElementById('gasVal').textContent=gas.toFixed(1)+'x';
    let gp=Math.min(100,(gas/3)*100);
    document.getElementById('gasBar').style.width=gp+'%';
    document.getElementById('gasBar').style.background=gas>=2?'var(--accent)':gas>=1.5?'var(--amber)':'var(--teal)';

    // Spray
    document.getElementById('sprayStatus').textContent=spraying?'喷淋中...':'待机';
    document.getElementById('sprayStatus').style.color=spraying?'var(--teal)':'var(--dim)';
    document.getElementById('sprayBtn').textContent=spraying?'&#9632; 停止喷淋':'&#128167; 手动喷淋';
    document.getElementById('spraySec').textContent=spraySec;

    // LED
    document.getElementById('ledStatus').textContent=(d.ledMode==='off'?'关闭':d.led);
    document.getElementById('ledSlider').value=d.led;
    let lm=d.ledMode||'auto';
    let ab=document.getElementById('ledAutoBtn'),mb=document.getElementById('ledManualBtn'),ob=document.getElementById('ledOffBtn');
    ab.style.background=mb.style.background=ob.style.background='';ab.style.color=mb.style.color=ob.style.color='';
    if(lm==='auto'){ab.style.background='var(--amber)';ab.style.color='#fff';}
    else if(lm==='manual'){mb.style.background='var(--amber)';mb.style.color='#fff';}
    else{ob.style.background='var(--amber)';ob.style.color='#fff';}

    // Alerts (sensor-triggered only, with cooldown after dismiss)
    if(gas>=2) showAlert('气体超标！','可燃气体浓度 '+gas.toFixed(1)+' 倍基准值，立即撤离');
    else if(temp>=40) showAlert('高温告警！','温度 '+temp.toFixed(1)+'°C，有中暑风险');
    else if(noise>=95) showAlert('噪音超标！','峰值 '+Math.round(noisePeak)+' dB，请佩戴耳罩');
    else if(dust>=30&&hum<=20) showAlert('粉尘爆炸风险！','粉尘 '+dust.toFixed(0)+'% + 干燥 '+hum.toFixed(0)+'%，触发喷淋');

    drawWave();
  }).catch(()=>{
    document.getElementById('connStatus').className='status danger';document.getElementById('connText').textContent='离线';
  });
}

// Uptime
let start=Date.now();
setInterval(()=>{
  let s=Math.floor((Date.now()-start)/1000),m=Math.floor(s/60);
  document.getElementById('uptime').textContent=String(m).padStart(2,'0')+':'+String(s%60).padStart(2,'0');
},1000);

// Keyboard
document.addEventListener('keydown',e=>{
  if(e.key==='s')toggleSpray();
  if(e.key==='c')calibrate();
  if(e.key==='1')setMode('welding');
  if(e.key==='2')setMode('cutting');
  if(e.key==='3')setMode('inspection');
  if(e.key==='4')setMode('emergency');
});

setInterval(pollState,300);drawWave();
</script>
</body>
</html>
)=====";

// ============ SETUP ============
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== WellSafety ESP32-S3 ===");
  bootTime = millis();

  // GPIO
  pinMode(PIN_SPRAY, OUTPUT); digitalWrite(PIN_SPRAY, LOW);
  pinMode(PIN_BUZZ, OUTPUT);  digitalWrite(PIN_BUZZ, LOW);
  // Analog
  analogReadResolution(12);
  strip.begin();
  strip.setBrightness(0);
  strip.fill(strip.Color(255,220,180)); strip.show();
  Serial.println("GPIO: spray=10, buzz=7, led=8");

  // AHT20
  ath20Ok = initAHT20();
  if (ath20Ok) {
    delay(50);
    for (int retry = 0; retry < 20 && !ath20Ready(); retry++) delay(10);
    ath20Ok = ath20Ready();
  }
  Serial.println(ath20Ok ? "AHT20: OK" : "AHT20: NOT FOUND");

  // Init sensor baselines
  dustBaseline = analogRead(ADC_DUST);
  gasBaseline = analogRead(ADC_GAS);

  // WiFi
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP: "); Serial.println(AP_SSID);
  Serial.print("IP: "); Serial.println(WiFi.softAPIP());

  server.on("/", handleRoot);
  server.on("/api/state", handleAPIState);
  server.on("/api/control", handleAPIControl);
  server.begin();
  Serial.println("HTTP :80 ready");
  Serial.printf("MQ preheating (%ds)...\n", MQ_PREHEAT_MS/1000);
}

void loop() {
  server.handleClient();
  unsigned long now = millis();

  if (now - lastADC >= 30) {
    lastADC = now;
    sampleAudio();
    readDust();
    readGas();
  }

  if (now - lastAHT20 >= 500) {
    lastAHT20 = now;
    if (ath20Ok) readAHT20();
  }

  // Safety evaluation
  static unsigned long lastEval = 0;
  if (now - lastEval >= 1000) {
    lastEval = now;
    evaluateSafety();
  }

  // LED update
  if (now - lastLEDUpdate >= 200) { lastLEDUpdate = now; updateLED(); }

  // Spray update
  updateSpray();

  // Buzzer: pulse when danger
  static unsigned long lastBuzzToggle = 0;
  bool danger = (gasIndex >= 2.0f) || (noiseDB >= 95) || (userMode == "emergency");
  if (danger && now - lastBuzzToggle > 500) {
    lastBuzzToggle = now;
    digitalWrite(PIN_BUZZ, !digitalRead(PIN_BUZZ));
  }
  if (!danger) digitalWrite(PIN_BUZZ, LOW);
}
