/*
 * ESP-01 / ESP-01S (ESP8266) Wi-Fi Remote Controller for STM32F407 Balancing Robot
 *
 * Wiring (3.3V ONLY - DO NOT connect 5V to ESP-01!):
 *   ESP-01 VCC   ---> 3.3V (>= 300 mA, e.g. AMS1117-3.3 + 470uF cap)
 *   ESP-01 CH_PD ---> 3.3V (EN pin must be HIGH to boot)
 *   ESP-01 GND   ---> STM32 GND
 *   ESP-01 TX    ---> STM32 PA3 (USART2_RX)
 *   ESP-01 RX    <--- STM32 PA2 (USART2_TX) [optional]
 *   ESP-01 GPIO0 ---> leave floating/HIGH for run mode (GND only when flashing)
 *
 * Arduino IDE settings:
 *   Board: "Generic ESP8266 Module"
 *   Upload Speed: 115200
 *
 * Usage:
 *   1. Flash this sketch to ESP-01.
 *   2. Connect phone Wi-Fi to "XECANBANG-RC" (password: 12345678).
 *   3. Open browser at http://192.168.4.1
 */

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>

static const char *AP_SSID = "XECANBANG-RC";
static const char *AP_PASS = "12345678";

static const uint32_t UART_BAUD = 115200;
static const uint32_t CMD_SEND_INTERVAL_MS = 50;   /* 20 Hz to STM32 */
static const uint32_t WEB_TIMEOUT_MS = 400;        /* auto-stop if phone stops sending */

ESP8266WebServer server(80);

static int g_throttle = 0;  /* -100 .. +100 */
static int g_turn = 0;      /* -100 .. +100 */
static uint32_t g_last_web_ms = 0;
static uint32_t g_last_uart_ms = 0;

static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Xe Can Bang RC</title>
<style>
  *{box-sizing:border-box;user-select:none;-webkit-user-select:none;touch-action:none}
  body{margin:0;min-height:100vh;background:#0f172a;color:#e2e8f0;font-family:system-ui,sans-serif;
       display:flex;flex-direction:column;align-items:center;justify-content:space-between;padding:16px}
  h1{margin:0;font-size:20px;letter-spacing:.5px;color:#38bdf8}
  .status{font-size:13px;color:#94a3b8;margin-top:4px}
  .card{width:100%;max-width:360px;background:#1e293b;border-radius:18px;padding:16px;
        box-shadow:0 10px 25px rgba(0,0,0,.35);display:flex;flex-direction:column;align-items:center;gap:14px}
  #pad{width:220px;height:220px;border-radius:50%;background:radial-gradient(circle,#334155 0%,#0f172a 75%);
       border:2px solid #38bdf8;position:relative;display:flex;align-items:center;justify-content:center}
  #knob{width:72px;height:72px;border-radius:50%;background:linear-gradient(145deg,#38bdf8,#0284c7);
        box-shadow:0 4px 14px rgba(56,189,248,.5);position:absolute;transform:translate(0,0)}
  .dpad{display:grid;grid-template-columns:repeat(3,72px);grid-template-rows:repeat(3,56px);gap:8px}
  .btn{border:none;border-radius:12px;background:#334155;color:#f8fafc;font-size:16px;font-weight:700;cursor:pointer}
  .btn:active,.btn.on{background:#0284c7}
  .btn-stop{background:#dc2626}
  .btn-stop:active{background:#b91c1c}
  .row{width:100%;display:flex;align-items:center;justify-content:space-between;gap:10px;font-size:14px}
  input[type=range]{flex:1;accent-color:#38bdf8}
  .btn-util{width:100%;padding:10px;border:1px solid #475569;border-radius:12px;background:#0f172a;
            color:#cbd5e1;font-size:14px;font-weight:600}
  .btn-util:active{background:#334155}
</style>
</head>
<body>
  <div style="text-align:center">
    <h1>XE CAN BANG RC</h1>
    <div class="status" id="st">T: 0% | R: 0%</div>
  </div>

  <div class="card">
    <div id="pad"><div id="knob"></div></div>

    <div class="row">
      <span>Toc do</span>
      <input id="spd" type="range" min="30" max="100" value="70">
      <span id="spdVal">70%</span>
    </div>

    <div class="dpad">
      <div></div>
      <button class="btn" data-t="1" data-s="0">TIEN</button>
      <div></div>
      <button class="btn" data-t="0" data-s="-1">TRAI</button>
      <button class="btn btn-stop" id="btnStop">DUNG</button>
      <button class="btn" data-t="0" data-s="1">PHAI</button>
      <div></div>
      <button class="btn" data-t="-1" data-s="0">LUI</button>
      <div></div>
    </div>

    <button class="btn-util" id="btnZero">Reset Auto-Trim ($Z)</button>
  </div>

  <div class="status">Wi-Fi: XECANBANG-RC &bull; 192.168.4.1</div>

<script>
let throttle = 0, turn = 0, active = false;
const st = document.getElementById('st');
const pad = document.getElementById('pad');
const knob = document.getElementById('knob');
const spd = document.getElementById('spd');
const spdVal = document.getElementById('spdVal');

spd.oninput = () => spdVal.textContent = spd.value + '%';

function sendCmd(t, s) {
  throttle = Math.round(t);
  turn = Math.round(s);
  st.textContent = `T: ${throttle}% | R: ${turn}%`;
  fetch(`/cmd?t=${throttle}&s=${turn}`).catch(() => {});
}

function stopNow() {
  active = false;
  knob.style.transform = 'translate(0px,0px)';
  sendCmd(0, 0);
}

function handleStick(clientX, clientY) {
  const r = pad.getBoundingClientRect();
  const maxR = r.width / 2 - 36;
  let dx = clientX - (r.left + r.width / 2);
  let dy = clientY - (r.top + r.height / 2);
  const dist = Math.hypot(dx, dy);
  if (dist > maxR) { dx = dx * maxR / dist; dy = dy * maxR / dist; }
  knob.style.transform = `translate(${dx}px,${dy}px)`;
  const scale = Number(spd.value) / 100;
  sendCmd((-dy / maxR) * 100 * scale, (dx / maxR) * 100 * scale);
}

pad.addEventListener('pointerdown', e => {
  pad.setPointerCapture(e.pointerId);
  active = true;
  handleStick(e.clientX, e.clientY);
});
pad.addEventListener('pointermove', e => { if (active) handleStick(e.clientX, e.clientY); });
pad.addEventListener('pointerup', stopNow);
pad.addEventListener('pointercancel', stopNow);

document.querySelectorAll('.btn[data-t]').forEach(btn => {
  const press = e => {
    e.preventDefault();
    btn.classList.add('on');
    active = true;
    const s = Number(spd.value);
    sendCmd(Number(btn.dataset.t) * s, Number(btn.dataset.s) * s);
  };
  const release = e => {
    e.preventDefault();
    btn.classList.remove('on');
    stopNow();
  };
  btn.addEventListener('pointerdown', press);
  btn.addEventListener('pointerup', release);
  btn.addEventListener('pointercancel', release);
  btn.addEventListener('pointerleave', () => { if (btn.classList.contains('on')) release(new Event('x')); });
});

document.getElementById('btnStop').addEventListener('click', () => {
  stopNow();
  fetch('/stop').catch(() => {});
});
document.getElementById('btnZero').addEventListener('click', () => {
  fetch('/zero').catch(() => {});
});

const keys = {};
function updateKeys() {
  const s = Number(spd.value);
  let t = 0, r = 0;
  if (keys['ArrowUp'] || keys['KeyW']) t += s;
  if (keys['ArrowDown'] || keys['KeyS']) t -= s;
  if (keys['ArrowRight'] || keys['KeyD']) r += s;
  if (keys['ArrowLeft'] || keys['KeyA']) r -= s;
  active = (t !== 0 || r !== 0);
  sendCmd(t, r);
}
window.addEventListener('keydown', e => { if (!keys[e.code]) { keys[e.code] = true; updateKeys(); } });
window.addEventListener('keyup', e => { keys[e.code] = false; updateKeys(); });
window.addEventListener('blur', stopNow);

setInterval(() => {
  if (active || throttle !== 0 || turn !== 0) {
    fetch(`/cmd?t=${throttle}&s=${turn}`).catch(() => {});
  }
}, 100);
</script>
</body>
</html>
)rawliteral";

static int clampInt(int v, int lo, int hi)
{
    if (v > hi) return hi;
    if (v < lo) return lo;
    return v;
}

static void sendToStm32(int throttle, int turn)
{
    Serial.printf("$C,%d,%d\n", throttle, turn);
}

static void handleRoot()
{
    server.send_P(200, "text/html", INDEX_HTML);
}

static void handleCmd()
{
    if (server.hasArg("t")) g_throttle = clampInt(server.arg("t").toInt(), -100, 100);
    if (server.hasArg("s")) g_turn = clampInt(server.arg("s").toInt(), -100, 100);
    g_last_web_ms = millis();
    sendToStm32(g_throttle, g_turn);
    g_last_uart_ms = g_last_web_ms;
    server.send(200, "text/plain", "OK");
}

static void handleStop()
{
    g_throttle = 0;
    g_turn = 0;
    g_last_web_ms = millis();
    Serial.print("$S\n");
    server.send(200, "text/plain", "STOP");
}

static void handleZero()
{
    Serial.print("$Z\n");
    server.send(200, "text/plain", "ZERO");
}

void setup()
{
    Serial.begin(UART_BAUD);

    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);

    server.on("/", handleRoot);
    server.on("/cmd", handleCmd);
    server.on("/stop", handleStop);
    server.on("/zero", handleZero);
    server.begin();
}

void loop()
{
    server.handleClient();

    uint32_t now = millis();
    if (((g_throttle != 0) || (g_turn != 0)) && ((now - g_last_web_ms) > WEB_TIMEOUT_MS))
    {
        g_throttle = 0;
        g_turn = 0;
        sendToStm32(0, 0);
        g_last_uart_ms = now;
    }

    if ((now - g_last_uart_ms) >= CMD_SEND_INTERVAL_MS)
    {
        g_last_uart_ms = now;
        sendToStm32(g_throttle, g_turn);
    }
}
