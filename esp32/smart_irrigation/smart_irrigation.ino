/*
 * Smart Irrigation Valve - standalone, controlled from a website hosted ON THE ESP32
 * --------------------------------------------------------------------------------
 * Parts: ESP32, DHT11/DHT22, soil moisture sensor (analog), 2-channel 5 V relay module,
 *        12 V solenoid valve, 12 V DC water pump, 12 V supply + buck converter (12 V -> 5 V).
 * No laptop, Pi or Python needed: open the ESP32's IP address in any browser on the same Wi-Fi.
 *
 * Measured watering WITHOUT a flow sensor: the pump's flow is calibrated once (mL per second),
 * then "water 300 mL" runs it for 300 / (mL per second) seconds. A flow sensor can be switched on
 * later with USE_FLOW_SENSOR.
 *
 * All safety rules run on the ESP32 itself, so a slow or lost Wi-Fi can't over-water:
 *   - maximum run time per watering (MAX_RUN_S)
 *   - automatic mode waits AUTO_COOLDOWN_S between waterings so the water can soak in
 *   - valve opens before the pump starts, pump stops before the valve closes
 *
 * Wi-Fi: if it can't join your network within 15 s it makes its own network
 *   "Irrigation-Setup" (password water1234). Join it and open http://192.168.4.1
 *
 * Serial Monitor (115200 baud, line ending "Newline") commands:
 *   wifi <ssid> <password>   save Wi-Fi and reboot      status         readings + IP address
 *   server http://<laptop-ip>:8000   link to the robot website (server off = unlink)
 *   water <ml>               water an amount            stop           stop now
 *   auto on | auto off       automatic mode             raw            soil sensor raw value
 *   soildry | soilwet        save current raw as dry / wet (probe in dry soil / in water)
 *   cal <seconds>            run pump for N s into a jug, then:   mlps <ml measured>
 *   reboot
 *
 * Libraries (Library Manager): "DHT sensor library" by Adafruit + "Adafruit Unified Sensor".
 * Board: "ESP32 Dev Module".
 */

#include <WiFi.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <DHT.h>

// ============ EDIT 1: Wi-Fi (2.4 GHz only). You can also set it later over Serial. ============
const char* WIFI_SSID_DEFAULT = "YOUR_HOTSPOT";
const char* WIFI_PASS_DEFAULT = "YOUR_PASSWORD";
// Robot laptop (laptop_server.py). Then the robot website's Irrigation page controls this ESP32 too.
// Leave "" to use only this ESP32's own page. Can also be set over Serial:  server http://10.243.61.231:8000
const char* SERVER_DEFAULT = "";

// ============ EDIT 2: pins ==================================================================
const int PIN_SOIL  = 34;    // soil sensor AO. Must be an ADC1 pin (32-39): ADC2 pins stop working with Wi-Fi on
const int PIN_DHT   = 4;     // DHT data
const int PIN_PUMP  = 26;    // relay IN1 -> pump
const int PIN_VALVE = 27;    // relay IN2 -> solenoid valve
const int PIN_LED   = 2;     // on-board LED = status LED
#define DHT_TYPE DHT11       // change to DHT22 if yours is the white one
const bool RELAY_ACTIVE_LOW = true;   // most relay modules switch ON when IN goes LOW. If the pump runs at boot, set false

// Optional parts - leave false if you don't have them
#define USE_FLOW_SENSOR   false   // YF-S201 on PIN_FLOW (measures water exactly instead of by time)
#define USE_OVERRIDE_SW   false   // manual override switch between PIN_OVERRIDE and GND
const int PIN_FLOW     = 25;
const int PIN_OVERRIDE = 33;

// ============ EDIT 3: defaults (soil + pump calibration can be changed over Serial and are saved) ======
int   soilRawDry  = 3200;     // raw value in dry soil / air
int   soilRawWet  = 1300;     // raw value in water
float mlPerSec    = 25.0;     // pump flow. Calibrate with 'cal 10' then 'mlps <measured>'
const float PULSES_PER_LITRE = 450.0;   // only if USE_FLOW_SENSOR

const int SOIL_START_PCT = 30;          // auto: water when soil is drier than this ...
const int SOIL_STOP_PCT  = 55;          // ... and stop early once it reaches this
const int AUTO_DOSE_ML   = 300;         // auto: amount per watering
const unsigned long AUTO_COOLDOWN_S = 1800;   // auto: at least 30 min between waterings
const int MIN_ML = 20, MAX_ML = 2000;
const unsigned long MAX_RUN_S = 240;          // hard limit per watering
// ============================================================================================

DHT dht(PIN_DHT, DHT_TYPE);
Preferences prefs;
WebServer server(80);
String wifiSsid, wifiPass, serverUrl;
bool apMode = false;
volatile int pendCmd = 0, pendMl = 0, lastId = 0;   // commands from the robot website (1 water, 2 stop, 3 auto on, 4 auto off)
volatile bool laptopOk = false;
String evtText = "";                                // one-shot message for the robot website

volatile unsigned long pulses = 0;
void IRAM_ATTR onPulse() { pulses++; }

bool watering = false, autoEnabled = false, manualActive = false, pumpOn = false, valveOn = false, hasWatered = false;
float targetMl = 0, soilPct = 0, tempC = NAN, hum = NAN, lastMl = 0;
int soilRaw = 0, calSecs = 0;
String source = "none", lastResult = "none";
unsigned long startMs = 0, pumpStartMs = 0, pumpOnAt = 0, valveOffAt = 0, lastEndMs = 0, startPulses = 0;
unsigned long lastDht = 0, lastPrint = 0, bootMs = 0;
float pumpRanMs = 0;   // time the pump has actually run in this watering

// ---------------- relays and water ----------------
void setRelay(int pin, bool on) { digitalWrite(pin, RELAY_ACTIVE_LOW ? !on : on); }
void valve(bool on) { setRelay(PIN_VALVE, on); valveOn = on; }
void pump(bool on) {
  if (on && !pumpOn) pumpStartMs = millis();
  if (!on && pumpOn) pumpRanMs += millis() - pumpStartMs;
  setRelay(PIN_PUMP, on); pumpOn = on;
}

float deliveredMl() {
#if USE_FLOW_SENSOR
  return (pulses - startPulses) * 1000.0f / PULSES_PER_LITRE;
#else
  float ms = pumpRanMs + (pumpOn ? millis() - pumpStartMs : 0);
  return ms / 1000.0f * mlPerSec;
#endif
}

String startWatering(int ml, const char* src) {
  if (manualActive) return "manual switch is ON";
  if (watering) return "already watering";
  targetMl = constrain(ml, MIN_ML, MAX_ML);
  startPulses = pulses;
  pumpRanMs = 0;
  startMs = millis();
  source = src;
  watering = true;
  valve(true);                    // valve first, pump 0.3 s later
  pumpOnAt = millis() + 300;
  valveOffAt = 0;
  Serial.printf("WATERING %.0f mL (%s)\n", targetMl, src);
  return "ok";
}

void stopWatering(const char* reason) {
  if (!watering) return;
  pump(false);                    // pump first, valve closes 0.5 s later
  valveOffAt = millis() + 500;
  watering = false;
  hasWatered = true;
  lastEndMs = millis();
  lastMl = deliveredMl();
  lastResult = String(reason) + ": " + String((int)lastMl) + " mL in " + String((lastEndMs - startMs) / 1000) + " s (" + source + ")";
  Serial.println("STOPPED " + lastResult);
  evtText = String(reason) + "_" + String((int)lastMl) + "ml_" + String((lastEndMs - startMs) / 1000) + "s_" + source;
  evtText.replace(" ", "_");
}

void updateWatering() {
  if (!watering) return;
  if (!pumpOn && millis() >= pumpOnAt) pump(true);
  if (millis() - startMs > MAX_RUN_S * 1000UL) { stopWatering("time limit"); return; }
  if (deliveredMl() >= targetMl)               { stopWatering("done"); return; }
  if (source == "auto" && soilPct >= SOIL_STOP_PCT && millis() - startMs > 5000) { stopWatering("soil wet enough"); return; }
}

void readSensors() {
  long sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(PIN_SOIL);
  soilRaw = sum / 8;
  int span = soilRawDry - soilRawWet;
  if (span == 0) span = 1;
  soilPct = constrain((float)(soilRawDry - soilRaw) * 100.0f / span, 0.0f, 100.0f);
  if (millis() - lastDht > 3000) {
    lastDht = millis();
    float t = dht.readTemperature(), h = dht.readHumidity();
    if (!isnan(t)) tempC = t;
    if (!isnan(h)) hum = h;
  }
}

// ---------------- website ----------------
const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Smart Irrigation</title>
<style>
body{margin:0;font-family:system-ui,sans-serif;background:#f6f1e7;color:#1f2d1f}
header{background:#1f4d2b;color:#fff;padding:16px 20px;font:600 20px Georgia,serif}
main{max-width:760px;margin:auto;padding:16px}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:12px}
.card{background:#fff;border-radius:12px;padding:14px;box-shadow:0 1px 3px #0002}
.lbl{font-size:13px;color:#5a6b5a}.val{font:600 26px Georgia,serif;margin-top:4px}
.row{display:flex;gap:10px;flex-wrap:wrap;align-items:center;margin-top:12px}
input[type=number]{width:110px;padding:10px;font-size:16px;border:1px solid #bbb;border-radius:8px}
button{padding:11px 18px;font-size:16px;border:0;border-radius:8px;cursor:pointer;color:#fff}
.go{background:#2e7d32}.stop{background:#c62828}
.bar{height:14px;background:#e3e3e3;border-radius:7px;overflow:hidden;margin-top:10px}
.fill{height:100%;width:0;background:#2e7d32;transition:width .5s}
.on{color:#2e7d32}.off{color:#888}#msg{margin-top:8px;font-size:14px;color:#c62828}
.dot{display:inline-block;width:10px;height:10px;border-radius:50%;background:#888;margin-right:6px}
</style></head><body>
<header>Smart Irrigation Valve</header><main>
<div class="lbl"><span class="dot" id="dot"></span><span id="conn">connecting...</span></div>
<div class="grid" style="margin-top:12px">
 <div class="card"><div class="lbl">Soil moisture</div><div class="val" id="soil">-</div></div>
 <div class="card"><div class="lbl">Temperature</div><div class="val" id="temp">-</div></div>
 <div class="card"><div class="lbl">Humidity</div><div class="val" id="hum">-</div></div>
 <div class="card"><div class="lbl">Pump / Valve</div><div class="val" id="pv">-</div></div>
</div>
<div class="card" style="margin-top:12px">
 <div class="lbl">Water a measured amount</div>
 <div class="row"><input id="ml" type="number" value="200" min="20" max="2000"> mL
  <button class="go" onclick="water()">Water now</button>
  <button class="stop" onclick="cmd('/api/stop')">Stop</button></div>
 <div class="bar"><div class="fill" id="fill"></div></div>
 <div class="lbl" id="prog" style="margin-top:6px">idle</div>
 <div id="msg"></div>
</div>
<div class="card" style="margin-top:12px">
 <label><input type="checkbox" id="auto" onchange="cmd('/api/auto?on='+(this.checked?1:0))">
 Automatic watering (soil sensor decides)</label>
 <div class="lbl" style="margin-top:6px" id="last">Last watering: -</div>
</div></main>
<script>
function $(i){return document.getElementById(i)}
async function cmd(u){try{let r=await fetch(u);let j=await r.json();$('msg').textContent=j.ok?'':(j.error||'');upd()}catch(e){$('msg').textContent='no connection'}}
function water(){cmd('/api/water?ml='+$('ml').value)}
async function upd(){try{
 let j=await (await fetch('/api/status')).json();
 $('dot').style.background='#2e7d32';$('conn').textContent='connected - '+j.ip;
 $('soil').textContent=j.soil+'%';
 $('temp').textContent=j.temp==null?'-':j.temp.toFixed(1)+' °C';
 $('hum').textContent=j.hum==null?'-':Math.round(j.hum)+'%';
 $('pv').innerHTML='<span class="'+(j.pump?'on':'off')+'">'+(j.pump?'ON':'off')+'</span> / <span class="'+(j.valve?'on':'off')+'">'+(j.valve?'OPEN':'closed')+'</span>';
 let p=j.watering?Math.min(100,100*j.ml/j.target):0;$('fill').style.width=p+'%';
 $('prog').textContent=j.manual?'manual switch ON':j.watering?('watering '+j.ml+' / '+j.target+' mL ('+j.source+')'):'idle';
 if(document.activeElement!==$('auto'))$('auto').checked=j.auto;
 $('last').textContent='Last watering: '+j.last;
}catch(e){$('dot').style.background='#c62828';$('conn').textContent='not connected to the ESP32'}}
upd();setInterval(upd,1000);
</script></body></html>)HTML";

void sendJson(int code, const String& body) {
  server.sendHeader("Access-Control-Allow-Origin", "*");   // lets another dashboard (e.g. the PMR one) call this later
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", body);
}

String numOrNull(float v, int dec) { return isnan(v) ? String("null") : String(v, dec); }

String statusJson() {
  String ip = apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
  String s = "{";
  s += "\"soil\":" + String((int)soilPct) + ",\"raw\":" + String(soilRaw);
  s += ",\"temp\":" + numOrNull(tempC, 1) + ",\"hum\":" + numOrNull(hum, 0);
  s += ",\"pump\":" + String(pumpOn ? "true" : "false") + ",\"valve\":" + String(valveOn ? "true" : "false");
  s += ",\"watering\":" + String(watering ? "true" : "false") + ",\"manual\":" + String(manualActive ? "true" : "false");
  s += ",\"ml\":" + String((int)(watering ? deliveredMl() : 0)) + ",\"target\":" + String((int)targetMl);
  s += ",\"source\":\"" + source + "\",\"auto\":" + String(autoEnabled ? "true" : "false");
  s += ",\"last\":\"" + lastResult + "\",\"ml_per_s\":" + String(mlPerSec, 1);
  s += ",\"ip\":\"" + ip + "\",\"uptime\":" + String((millis() - bootMs) / 1000) + "}";
  return s;
}

void setupWeb() {
  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/api/status", []() { sendJson(200, statusJson()); });
  server.on("/api/water", []() {
    int ml = server.arg("ml").toInt();
    if (ml < MIN_ML || ml > MAX_ML) { sendJson(400, "{\"ok\":false,\"error\":\"amount must be 20-2000 mL\"}"); return; }
    String r = startWatering(ml, "web");
    sendJson(r == "ok" ? 200 : 409, r == "ok" ? "{\"ok\":true}" : "{\"ok\":false,\"error\":\"" + r + "\"}");
  });
  server.on("/api/stop", []() { stopWatering("stopped from website"); sendJson(200, "{\"ok\":true}"); });
  server.on("/api/auto", []() {
    autoEnabled = server.arg("on") == "1";
    prefs.putBool("auto", autoEnabled);
    sendJson(200, "{\"ok\":true}");
  });
  server.onNotFound([]() { sendJson(404, "{\"ok\":false,\"error\":\"not found\"}"); });
  server.begin();
}

void startWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
  Serial.print("Connecting to Wi-Fi '" + wifiSsid + "'");
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) { delay(300); Serial.print("."); }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    apMode = false;
    Serial.println("Wi-Fi OK. Open  http://" + WiFi.localIP().toString() + "  (or http://irrigation.local)");
    if (MDNS.begin("irrigation")) MDNS.addService("http", "tcp", 80);
  } else {
    apMode = true;
    WiFi.disconnect();
    WiFi.mode(WIFI_AP);
    WiFi.softAP("Irrigation-Setup", "water1234");
    Serial.println("Could not join Wi-Fi (2.4 GHz? password?). Made own network 'Irrigation-Setup' / water1234");
    Serial.println("Join it and open  http://192.168.4.1");
  }
}

// ---------------- link to the robot laptop (own task on core 0, never delays watering) ----------------
String kv(const String& s, const String& key) {
  int i = s.indexOf(key + "=");
  if (i < 0) return "";
  i += key.length() + 1;
  int j = s.indexOf('&', i);
  return s.substring(i, j < 0 ? s.length() : j);
}

String telemetry() {
  String s = "soil=" + String((int)soilPct) + "&raw=" + String(soilRaw) + "&level=-1";
  s += "&temp=" + (isnan(tempC) ? String("-99") : String(tempC, 1)) + "&hum=" + (isnan(hum) ? String("-99") : String(hum, 0));
  s += "&valve=" + String(valveOn ? 1 : 0) + "&pump=" + String(pumpOn ? 1 : 0);
  s += String("&state=") + (manualActive ? "manual" : watering ? "watering" : "idle");
  s += "&src=" + source + "&target=" + String((int)targetMl) + "&ml=" + String((int)(watering ? deliveredMl() : 0));
  s += String("&auto=") + (autoEnabled ? 1 : 0) + "&last_id=" + String((int)lastId) + "&rssi=" + String(WiFi.RSSI());
  return s;
}

void laptopTask(void*) {
  for (;;) {
    if (apMode || serverUrl.length() == 0 || WiFi.status() != WL_CONNECTED) { laptopOk = false; vTaskDelay(2000 / portTICK_PERIOD_MS); continue; }
    String body = telemetry();
    String evt = evtText;
    if (evt.length()) body += "&evt=" + evt;
    HTTPClient http;
    http.setTimeout(1500);
    bool ok = false;
    if (http.begin(serverUrl + "/api/irrigation/node")) {
      http.addHeader("Content-Type", "text/plain");
      if (http.POST(body) == 200) {
        ok = true;
        if (evt.length() && evtText == evt) evtText = "";
        String r = http.getString();
        String c = kv(r, "cmd");
        int id = kv(r, "id").toInt();
        if (c.length() && c != "none" && id != lastId) {
          lastId = id;
          if (c == "water") { pendMl = kv(r, "ml").toInt(); pendCmd = 1; }
          else if (c == "stop") pendCmd = 2;
          else if (c == "auto_on") pendCmd = 3;
          else if (c == "auto_off") pendCmd = 4;
        }
      }
      http.end();
    }
    laptopOk = ok;
    vTaskDelay((watering ? 700 : 2000) / portTICK_PERIOD_MS);
  }
}

// ---------------- Serial commands ----------------
void serialCommands() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.startsWith("wifi ")) {
    String rest = line.substring(5);
    int sp = rest.lastIndexOf(' ');                 // last word = password, the rest = network name
    if (sp < 0) { Serial.println("usage: wifi <ssid> <password>"); return; }
    prefs.putString("ssid", rest.substring(0, sp));
    prefs.putString("pass", rest.substring(sp + 1));
    Serial.println("Saved. Rebooting...");
    delay(500); ESP.restart();
  } else if (line.startsWith("server ")) {
    serverUrl = line.substring(7); serverUrl.trim();
    if (serverUrl == "off") serverUrl = "";
    if (serverUrl.endsWith("/")) serverUrl.remove(serverUrl.length() - 1);
    prefs.putString("server", serverUrl);
    Serial.println(serverUrl.length() ? "robot laptop = " + serverUrl : String("robot laptop link off"));
  } else if (line.startsWith("water ")) Serial.println(startWatering(line.substring(6).toInt(), "serial"));
  else if (line == "stop") stopWatering("stopped from serial");
  else if (line == "auto on")  { autoEnabled = true;  prefs.putBool("auto", true);  Serial.println("auto ON"); }
  else if (line == "auto off") { autoEnabled = false; prefs.putBool("auto", false); Serial.println("auto OFF"); }
  else if (line == "raw") Serial.printf("soil raw %d (dry %d, wet %d)\n", soilRaw, soilRawDry, soilRawWet);
  else if (line == "soildry") { soilRawDry = soilRaw; prefs.putInt("dry", soilRawDry); Serial.printf("dry = %d saved\n", soilRawDry); }
  else if (line == "soilwet") { soilRawWet = soilRaw; prefs.putInt("wet", soilRawWet); Serial.printf("wet = %d saved\n", soilRawWet); }
  else if (line.startsWith("cal ")) {
    calSecs = constrain(line.substring(4).toInt(), 3, 60);
    if (watering) { Serial.println("busy"); return; }
    Serial.printf("Pump into a measuring jug for %d s...\n", calSecs);
    valve(true); delay(300); pump(true);
    unsigned long t0 = millis();
    while (millis() - t0 < (unsigned long)calSecs * 1000UL) { server.handleClient(); delay(10); }
    pump(false); delay(500); valve(false);
    Serial.println("Done. Measure the water and type:  mlps <millilitres in the jug>");
  } else if (line.startsWith("mlps ")) {
    float ml = line.substring(5).toFloat();
    if (calSecs <= 0 || ml <= 0) { Serial.println("run 'cal 10' first"); return; }
    mlPerSec = ml / calSecs;
    prefs.putFloat("mlps", mlPerSec);
    Serial.printf("Saved: %.1f mL per second\n", mlPerSec);
  } else if (line == "status") {
    Serial.println(statusJson());
    Serial.println("robot laptop: " + (serverUrl.length() ? serverUrl + (laptopOk ? "  (connected)" : "  (NOT reachable)") : String("not set")));
  } else if (line == "reboot") ESP.restart();
  else if (line.length())
    Serial.println("commands: wifi <ssid> <pass> | server <laptop url> | status | water <ml> | stop | auto on|off | raw | soildry | soilwet | cal <s> | mlps <ml> | reboot");
}

void setup() {
  // relays OFF before the pins become outputs, so nothing clicks on at boot
  digitalWrite(PIN_PUMP,  RELAY_ACTIVE_LOW ? HIGH : LOW);
  digitalWrite(PIN_VALVE, RELAY_ACTIVE_LOW ? HIGH : LOW);
  pinMode(PIN_PUMP, OUTPUT);
  pinMode(PIN_VALVE, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  Serial.begin(115200);
  delay(300);
#if USE_FLOW_SENSOR
  pinMode(PIN_FLOW, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_FLOW), onPulse, FALLING);
#endif
#if USE_OVERRIDE_SW
  pinMode(PIN_OVERRIDE, INPUT_PULLUP);
#endif
  analogReadResolution(12);
  dht.begin();
  bootMs = millis();

  prefs.begin("irr", false);
  wifiSsid    = prefs.getString("ssid", WIFI_SSID_DEFAULT);
  wifiPass    = prefs.getString("pass", WIFI_PASS_DEFAULT);
  serverUrl   = prefs.getString("server", SERVER_DEFAULT);
  soilRawDry  = prefs.getInt("dry", soilRawDry);
  soilRawWet  = prefs.getInt("wet", soilRawWet);
  mlPerSec    = prefs.getFloat("mlps", mlPerSec);
  autoEnabled = prefs.getBool("auto", false);     // auto is OFF until you turn it on

  Serial.println("\nSmart irrigation starting. Type 'status' any time.");
  startWifi();
  setupWeb();
  xTaskCreatePinnedToCore(laptopTask, "laptop", 8192, nullptr, 1, nullptr, 0);
}

void loop() {
  server.handleClient();
  readSensors();
  serialCommands();

  int c = pendCmd;                                   // commands from the robot website
  if (c) {
    pendCmd = 0;
    if (c == 1) startWatering(pendMl, "website");
    else if (c == 2) stopWatering("stopped from website");
    else if (c == 3) { autoEnabled = true;  prefs.putBool("auto", true); }
    else if (c == 4) { autoEnabled = false; prefs.putBool("auto", false); }
  }

#if USE_OVERRIDE_SW
  bool ov = digitalRead(PIN_OVERRIDE) == LOW;
  if (ov && !manualActive) { stopWatering("manual switch"); manualActive = true; valve(true); delay(300); pump(true); source = "manual"; }
  else if (!ov && manualActive) { manualActive = false; pump(false); valveOffAt = millis() + 500; }
#endif

  if (!manualActive) {
    updateWatering();
    bool coolOk = !hasWatered || millis() - lastEndMs > AUTO_COOLDOWN_S * 1000UL;
    if (!watering && autoEnabled && coolOk && millis() - bootMs > 10000 && soilPct < SOIL_START_PCT)
      startWatering(AUTO_DOSE_ML, "auto");
  }
  if (valveOffAt && millis() >= valveOffAt && !watering && !manualActive) { valve(false); valveOffAt = 0; }

  // status LED: solid = watering, slow blink = on Wi-Fi, fast blink = own network (no Wi-Fi)
  if (watering || manualActive) digitalWrite(PIN_LED, HIGH);
  else digitalWrite(PIN_LED, (millis() / (apMode ? 200 : 1000)) % 2);

  if (millis() - lastPrint > 5000) {
    lastPrint = millis();
    Serial.printf("soil %.0f%% (raw %d)  %.1fC %.0f%%  %s  %s\n", soilPct, soilRaw, tempC, hum,
                  watering ? "WATERING" : "idle",
                  apMode ? "http://192.168.4.1" : ("http://" + WiFi.localIP().toString()).c_str());
  }
  delay(5);
}
