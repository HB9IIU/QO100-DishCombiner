// QO-100 dish combiner: manual web control of the PE43702 attenuator (path 1)
// and the PE44820 phase shifter (path 2). Nothing is adjusted automatically.
#include <Arduino.h>
#include <HWCDC.h>
#include <SPI.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include "wifi_credentials.h"

// PE43702 attenuator
constexpr int ATT_CLK_PIN = 0;
constexpr int ATT_DATA_PIN = 1;
constexpr int ATT_LE_PIN = 2;
// PE44820 phase shifter
constexpr int PHASE_CLK_PIN = 4;
constexpr int PHASE_SI_PIN = 5;
constexpr int PHASE_LE_PIN = 6;

constexpr const char *HOSTNAME = "dishcombiner";  // http://dishcombiner.local

// Measured models of this particular hardware.
// Attenuator, 2395 MHz (attenuator_calibration.json): 4th-order polynomial, highest power first.
constexpr float ATT_POLY[] = {-1.279854844727909e-05f, 0.0005876876453027535f, -0.011277117301252552f,
                              1.1072470200913662f, -0.06472129916197704f};
// Phase shifter, 2406.5 MHz (phase_calibration.json): phase = slope * nominal + intercept.
constexpr float PHASE_SLOPE = 1.0284825f;
constexpr float PHASE_INTERCEPT = -2.1642458f;

HWCDC usbSerial;
WebServer server(80);
uint8_t attWord = 0;     // starts at minimum attenuation
uint8_t phaseWord = 0;

float attenuationOf(int word) {
    const float x = word * 0.25f;
    float y = 0;
    for (float c : ATT_POLY) y = y * x + c;
    return y;
}

float phaseOf(int word) {
    if (word == 0) return 0.0f;  // the reference: all phases are relative to word 0
    float phase = fmodf(PHASE_SLOPE * word * 360.0f / 256.0f + PHASE_INTERCEPT, 360.0f);
    return phase < 0 ? phase + 360.0f : phase;
}

uint8_t attenuationWordFor(float target) {
    int best = 0;
    for (int word = 1; word < 128; ++word) {
        if (fabsf(attenuationOf(word) - target) < fabsf(attenuationOf(best) - target)) best = word;
    }
    return best;
}

uint8_t phaseWordFor(float target) {
    auto error = [target](int word) { return fabsf(remainderf(phaseOf(word) - target, 360.0f)); };
    int best = 0;
    for (int word = 1; word < 256; ++word) {
        if (error(word) < error(best)) best = word;
    }
    return best;
}

void writeAttenuator(uint8_t word) {
    digitalWrite(ATT_LE_PIN, LOW);
    SPI.beginTransaction(SPISettings(1000000, LSBFIRST, SPI_MODE0));
    SPI.transfer(word);  // attenuation word
    SPI.transfer(0x00);  // address word
    SPI.endTransaction();
    delayMicroseconds(2);
    digitalWrite(ATT_LE_PIN, HIGH);
    delayMicroseconds(2);
    digitalWrite(ATT_LE_PIN, LOW);
}

void writePhaseShifter(uint8_t word) {
    digitalWrite(PHASE_LE_PIN, LOW);
    for (int bit = 0; bit < 13; ++bit) {
        bool value = bit < 8 ? ((word >> bit) & 1) : bit == 8 ? ((word >> 6) & 1) : false;
        digitalWrite(PHASE_SI_PIN, value ? HIGH : LOW);
        delayMicroseconds(2);
        digitalWrite(PHASE_CLK_PIN, HIGH);
        delayMicroseconds(2);
        digitalWrite(PHASE_CLK_PIN, LOW);
    }
    delayMicroseconds(2);
    digitalWrite(PHASE_LE_PIN, HIGH);
    delayMicroseconds(2);
    digitalWrite(PHASE_LE_PIN, LOW);
}

const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>QO-100 Dish Combiner</title>
<style>
  body{margin:0;padding:16px;background:#0c1420;color:#dce6ef;font-family:'Segoe UI',system-ui,sans-serif}
  main{max-width:760px;margin:auto}
  h1{margin:0;font-size:1.6em} .by{color:#55c6c9;margin-bottom:12px}
  svg{width:100%;height:auto;margin-top:14px}
  svg rect{fill:#182536;stroke:#486276;stroke-width:2}
  svg rect.ctl{stroke:#42d2ce}
  svg text{fill:#dce6ef;font:600 14px 'Segoe UI',system-ui,sans-serif;text-anchor:middle}
  svg text.ctl{fill:#42d2ce}
  svg path{fill:none;stroke:#93a9bc;stroke-width:2;marker-end:url(#a)}
  .card{background:#182536;border:1px solid #304258;border-radius:8px;padding:14px 16px;margin-top:14px}
  .row{display:flex;justify-content:space-between;align-items:baseline}
  .value{font-size:1.7em;font-weight:600;color:#42d2ce}
  input[type=range]{width:100%;height:36px;accent-color:#42d2ce}
  small{color:#93a9bc} #conn{display:flex;align-items:center;gap:8px;color:#93a9bc}
  #led{width:12px;height:12px;border-radius:50%;background:#647483}
  #led.ok{background:#3ddc84;box-shadow:0 0 8px #3ddc84} #led.bad{background:#ff4d5e;box-shadow:0 0 8px #ff4d5e}
  header{display:flex;justify-content:space-between;align-items:flex-start}
</style></head><body><main>
<header><div><h1>QO-100 Dish Combiner</h1><div class="by">By HB9IIU</div></div>
<div id="conn"><span id="status">Connecting…</span><span id="led"></span></div></header>
<div class="card">
  <div class="row"><b>BATC QO-100 wideband spectrum</b><small id="specStatus">Connecting…</small></div>
  <canvas id="spectrum" style="width:100%;height:240px;display:block;margin-top:8px"></canvas>
</div>
<div class="card">
  <div class="row"><b id="trackTitle">Click a signal in the spectrum to track it</b><span class="value" id="trackValue"></span></div>
  <canvas id="trend" style="width:100%;height:180px;display:block;margin-top:8px"></canvas>
</div>
<div class="card">
  <div class="row"><b>Attenuation</b><span class="value" id="attValue">–</span></div>
  <input type="range" id="att" min="0" max="29.25" step="0.25">
  <small>Added to the insertion loss of about 2.8 dB. Control word <span id="attWord">–</span></small>
</div>
<div class="card">
  <div class="row"><b>Phase</b><span class="value" id="phaseValue">–</span></div>
  <input type="range" id="phase" min="0" max="359" step="1">
  <small>Control word <span id="phaseWord">–</span></small>
</div>
<svg viewBox="0 0 660 200">
  <defs><marker id="a" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto" markerUnits="userSpaceOnUse">
    <polygon points="0,0 8,4 0,8" fill="#93a9bc"/></marker></defs>
  <path d="M100 100H128"/><path d="M228 100H245V45H278"/><path d="M228 100H245V155H278"/>
  <path d="M388 45H418"/><path d="M508 45H548"/><path d="M388 155H418"/><path d="M508 155H548"/>
  <rect x="8" y="80" width="92" height="40" rx="6"/><text x="54" y="105">PlutoSDR</text>
  <rect x="136" y="80" width="92" height="40" rx="6"/><text x="182" y="105">Splitter</text>
  <rect class="ctl" x="286" y="20" width="102" height="50" rx="6"/><text class="ctl" x="337" y="41">ATT</text><text class="ctl" id="dAtt" x="337" y="61">–</text>
  <rect class="ctl" x="286" y="130" width="102" height="50" rx="6"/><text class="ctl" x="337" y="151">Phase</text><text class="ctl" id="dPhase" x="337" y="171">–</text>
  <rect x="426" y="25" width="82" height="40" rx="6"/><text x="467" y="50">PA 1</text>
  <rect x="426" y="135" width="82" height="40" rx="6"/><text x="467" y="160">PA 2</text>
  <rect x="556" y="25" width="92" height="40" rx="6"/><text x="602" y="50">Dish 1</text>
  <rect x="556" y="135" width="92" height="40" rx="6"/><text x="602" y="160">Dish 2</text>
</svg>
</main>
<script>
const $ = id => document.getElementById(id);
let pending = {}, busy = false;
function setStatus(text, ok) { $('status').textContent = text; $('led').className = ok ? 'ok' : 'bad'; }
function show(s, moveSliders) {
  const att = (s.att < 0.05 ? 0 : s.att).toFixed(1) + ' dB', phase = (Math.round(s.phase) % 360) + '°';
  $('attValue').textContent = $('dAtt').textContent = att;
  $('phaseValue').textContent = $('dPhase').textContent = phase;
  $('attWord').textContent = s.attWord; $('phaseWord').textContent = s.phaseWord;
  if (moveSliders) { $('att').value = s.att; $('phase').value = Math.round(s.phase) % 360; }
  setStatus('Connected', true);
}
async function send() {                      // one request at a time; only the latest slider position is sent
  if (busy || !Object.keys(pending).length) return;
  busy = true;
  const query = new URLSearchParams(pending); pending = {};
  try { show(await (await fetch('/set?' + query, {method: 'POST'})).json(), false); }
  catch { setStatus('No answer from the ESP32', false); }
  busy = false; send();
}
$('att').oninput = e => { pending.att = e.target.value; send(); };
$('phase').oninput = e => { pending.phase = e.target.value; send(); };
fetch('/state').then(r => r.json()).then(s => show(s, true)).catch(() => setStatus('No answer from the ESP32', false));
// Check every 3 s that the ESP32 still answers, so the LED is true without touching a slider.
setInterval(() => fetch('/state').then(r => r.json()).then(() => setStatus('Connected', true)).catch(() => setStatus('No answer from the ESP32', false)), 3000);

// BATC wideband FFT, read by the browser directly from BATC (needs internet). Ported from QOCAST.
const F0 = 10490.5, F1 = 10499.5, PER_DB = 3276.8, SPAN = 10.5 * PER_DB;
let floor = 0.12 * 65535, plateau = null;
function draw(frame) {
  const c = $('spectrum'), g = c.getContext('2d'), r = window.devicePixelRatio || 1;
  const w = c.clientWidth, h = c.clientHeight, bottom = h - 16;
  c.width = w * r; c.height = h * r; g.setTransform(r, 0, 0, r, 0, 0);
  g.strokeStyle = 'rgba(127,151,169,.25)'; g.fillStyle = '#93a9bc'; g.font = '10px system-ui';
  for (let i = 0; i <= 4; i++) { g.beginPath(); g.moveTo(0, bottom * i / 4); g.lineTo(w, bottom * i / 4); g.stroke(); }
  for (const f of [10490.5, 10492.5, 10494.5, 10496.5, 10498.5]) {
    const x = (f - F0) * w / (F1 - F0);
    g.beginPath(); g.moveTo(x, 0); g.lineTo(x, bottom); g.stroke();
    g.textAlign = x ? 'center' : 'left'; g.fillText(f.toFixed(1), x, h - 3);
  }
  g.textAlign = 'right'; g.fillText('MHz', w, h - 3);
  // Keep the beacon plateau at 90 % of the height, followed slowly, whatever the BATC receiver gain is.
  const bin = f => Math.round((f - F0) * (frame.length - 1) / (F1 - F0));
  const beacon = Array.from(frame.slice(bin(10490.8), bin(10492.2))).sort((a, b) => a - b);
  const top = beacon[Math.floor(beacon.length * 0.75)];
  plateau = plateau === null ? top : plateau + (top - plateau) * 0.02;
  floor = plateau - 0.9 * SPAN;
  g.beginPath(); g.moveTo(0, bottom);
  for (let x = 0; x < w; x++) {
    const v = frame[Math.round(x * (frame.length - 1) / (w - 1))];
    g.lineTo(x, bottom - Math.max(0, Math.min(1, (v - floor) / SPAN)) * bottom);
  }
  g.lineTo(w, bottom); g.closePath();
  g.fillStyle = 'rgba(255,212,59,.3)'; g.fill();
  g.strokeStyle = '#ffd43b'; g.stroke();
  labelSignals(g, frame, w, bottom);
  track(g, frame, w, bottom);
}
// Level of every other signal against the beacon plateau, written above it.
let levels = [];
function labelSignals(g, frame, w, bottom) {
  const noise = Array.from(frame).sort((a, b) => a - b)[Math.floor(frame.length / 2)];
  const threshold = noise + 2 * PER_DB, perBin = (F1 - F0) / (frame.length - 1), next = [];
  let start = -1;
  for (let i = 0; i < frame.length; i++) {
    if (frame[i] > threshold) { if (start < 0) start = i; continue; }
    if (start < 0) continue;
    const mhz = F0 + (start + i) / 2 * perBin, width = (i - start) * perBin, edge = Math.floor((i - start) * 0.15);
    const core = Array.from(frame.slice(start + edge, i - edge)).sort((a, b) => a - b);
    start = -1;
    if (width < 0.04 || mhz < 10492.3) continue;       // noise spikes, and the beacon itself
    let db = (core[Math.floor(core.length * 0.75)] - plateau) / PER_DB;
    const before = levels.find(s => Math.abs(s.mhz - mhz) < 0.05);
    if (before) db = before.db + (db - before.db) * 0.2;  // steadier digits
    next.push({mhz, db, width});
    const x = (mhz - F0) * w / (F1 - F0), top = core[Math.floor(core.length * 0.75)];
    const y = Math.max(14, bottom - Math.max(0, Math.min(1, (top - floor) / SPAN)) * bottom - 8);
    g.font = 'bold 14px system-ui'; g.textAlign = 'center';
    g.fillStyle = db > 0 ? '#ff4d5e' : '#3ddc84';
    g.fillText((db > 0 ? '+' : '') + db.toFixed(1) + ' dB', x, y);
  }
  levels = next;
}
// The clicked signal: its band stays fixed, and its level against the beacon is plotted over time.
const KEEP = 120000;                                   // the plot shows the last 2 minutes
let tracked = null, history = [];
$('spectrum').style.cursor = 'crosshair';
$('spectrum').onclick = e => {
  const mhz = F0 + e.offsetX / e.target.clientWidth * (F1 - F0);
  const hit = levels.find(s => Math.abs(s.mhz - mhz) <= s.width / 2 + 0.03);
  if (!hit) return;
  tracked = {mhz: hit.mhz, width: hit.width}; history = [];
  $('trackTitle').textContent = 'Level vs beacon at ' + hit.mhz.toFixed(2) + ' MHz';
};
function track(g, frame, w, bottom) {
  if (!tracked) return;
  const bin = f => Math.round((f - F0) * (frame.length - 1) / (F1 - F0)), half = tracked.width * 0.35;
  const core = Array.from(frame.slice(bin(tracked.mhz - half), bin(tracked.mhz + half) + 1)).sort((a, b) => a - b);
  const db = (core[Math.floor(core.length * 0.75)] - plateau) / PER_DB, now = Date.now();
  history.push({t: now, db});
  while (history[0].t < now - KEEP) history.shift();
  g.fillStyle = 'rgba(66,210,206,.18)';                 // mark the tracked band on the spectrum
  g.fillRect((tracked.mhz - tracked.width / 2 - F0) * w / (F1 - F0), 0, tracked.width * w / (F1 - F0), bottom);
  $('trackValue').textContent = (db > 0 ? '+' : '') + db.toFixed(1) + ' dB';
  drawTrend(now);
}
function drawTrend(now) {
  const c = $('trend'), g = c.getContext('2d'), r = window.devicePixelRatio || 1;
  const w = c.clientWidth, h = c.clientHeight, left = 40, bottom = h - 16;
  c.width = w * r; c.height = h * r; g.setTransform(r, 0, 0, r, 0, 0);
  // Vertical range follows the data, at least 3 dB tall so noise does not fill the plot.
  const values = history.map(p => p.db);
  let lo = Math.min(...values), hi = Math.max(...values);
  const middle = (lo + hi) / 2, span = Math.max(3, (hi - lo) * 1.2);
  lo = middle - span / 2; hi = middle + span / 2;
  const x = t => left + (1 - (now - t) / KEEP) * (w - left), y = db => bottom - (db - lo) / (hi - lo) * (bottom - 6);
  g.strokeStyle = 'rgba(127,151,169,.25)'; g.fillStyle = '#93a9bc'; g.font = '10px system-ui';
  const step = span > 8 ? 2 : span > 4 ? 1 : 0.5;
  g.textAlign = 'right';
  for (let v = Math.ceil(lo / step) * step; v <= hi; v += step) {
    g.beginPath(); g.moveTo(left, y(v)); g.lineTo(w, y(v)); g.stroke(); g.fillText(v.toFixed(1), left - 5, y(v) + 3);
  }
  for (let s = 0; s <= 120; s += 30) {
    const px = x(now - s * 1000);
    g.beginPath(); g.moveTo(px, 6); g.lineTo(px, bottom); g.stroke();
    g.textAlign = s === 0 ? 'right' : s === 120 ? 'left' : 'center';
    g.fillText(s ? '-' + s + ' s' : 'now', px, h - 3);
  }
  g.beginPath();
  history.forEach((p, i) => i ? g.lineTo(x(p.t), y(p.db)) : g.moveTo(x(p.t), y(p.db)));
  g.strokeStyle = '#42d2ce'; g.lineWidth = 1.5; g.stroke();
}
function connectSpectrum() {
  const ws = new WebSocket('wss://eshail.batc.org.uk/wb/fft', 'fft');
  ws.binaryType = 'arraybuffer';
  ws.onopen = () => $('specStatus').textContent = 'Live';
  ws.onmessage = e => { if (e.data instanceof ArrayBuffer && !document.hidden) draw(new Uint16Array(e.data)); };
  ws.onclose = () => { $('specStatus').textContent = 'Disconnected, retrying…'; setTimeout(connectSpectrum, 3000); };
}
connectSpectrum();
</script></body></html>)HTML";

void sendState() {
    char json[128];
    snprintf(json, sizeof json, "{\"att\":%.2f,\"attWord\":%u,\"phase\":%.1f,\"phaseWord\":%u}",
             attenuationOf(attWord), attWord, phaseOf(phaseWord), phaseWord);
    server.send(200, "application/json", json);
}

void handleSet() {
    if (server.hasArg("att")) {
        attWord = attenuationWordFor(server.arg("att").toFloat());
        writeAttenuator(attWord);
    }
    if (server.hasArg("phase")) {
        phaseWord = phaseWordFor(server.arg("phase").toFloat());
        writePhaseShifter(phaseWord);
    }
    sendState();
}

void setup() {
    usbSerial.begin(115200);
    for (int pin : {ATT_CLK_PIN, ATT_DATA_PIN, ATT_LE_PIN, PHASE_CLK_PIN, PHASE_SI_PIN, PHASE_LE_PIN}) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
    SPI.begin(ATT_CLK_PIN, -1, ATT_DATA_PIN, -1);
    writeAttenuator(attWord);
    writePhaseShifter(phaseWord);

    WiFi.mode(WIFI_STA);
    WiFi.setHostname(HOSTNAME);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    server.on("/", HTTP_GET, [] { server.send_P(200, "text/html", PAGE); });
    server.on("/state", HTTP_GET, sendState);
    server.on("/set", HTTP_POST, handleSet);
    server.begin();
}

void loop() {
    static bool announced = false;
    static unsigned long lastReport = 0;
    const bool connected = WiFi.status() == WL_CONNECTED;
    if (connected && !announced) announced = MDNS.begin(HOSTNAME);
    // Report the address on USB every 5 seconds so it can be read with a serial monitor.
    if (millis() - lastReport >= 5000) {
        lastReport = millis();
        if (connected) usbSerial.printf("Web page: http://%s  or  http://%s.local\n", WiFi.localIP().toString().c_str(), HOSTNAME);
        else usbSerial.println("Connecting to Wi-Fi...");
    }
    server.handleClient();
    delay(2);
}
