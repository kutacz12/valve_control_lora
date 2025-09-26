/*  TX – T3 v1.6.x (SX1276 + TCXO)
 *  Wi-Fi AP + WWW + OLED + PING/ACK + PRZYCISKI
 *  Parametry: 868.0 MHz, SF9/BW125/CR4/5, CRC ON, SyncWord=0xAB, TxPower=17, Preamble=12
 *
 *  Piny (realne na T3 v1.6.1, bez STOP):
 *   - Zawór A:  IO13  (bistabilny do GND, INPUT_PULLUP)
 *   - Zawór B:  IO14  (bistabilny do GND, INPUT_PULLUP)
 *   - ARM:      IO25  (bistabilny do GND, INPUT_PULLUP)
 *   - START:    IO15  (chwilowy do GND, INPUT_PULLUP)  // nie trzymaj wciśniętego przy starcie!
 *
 *  Logika:
 *   - Obsługa ZBOCZAMI (bez „autoustawiania” po starcie)
 *   - Stan startowy: A=CLOSE, B=CLOSE, ARM=OFF (DISARM)
 *   - START tylko gdy ARM aktywny
 */

#include <WiFi.h>
#include <WebServer.h>
#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "esp_task_wdt.h"
#include "esp_idf_version.h"
#include "LoRaBoards.h"

// ======= OLED (I2C) =======
#define OLED_SDA 21
#define OLED_SCL 22
Adafruit_SSD1306 display(128, 64, &Wire, -1);

// ======= Przyciski funkcji (REALNE PINS NA T3 v1.6.1) =======
// Nie używamy IO12 (strap)! Unikamy kolizji z LoRa VSPI: IO5/18/19/23/27.
#define BTN_VALVE_A 13   // bistabilny: ON=OPEN, OFF=CLOSE
#define BTN_VALVE_B 14   // bistabilny: ON=OPEN, OFF=CLOSE
#define BTN_ARM     25   // bistabilny: ON=ARM,  OFF=DISARM
#define BTN_START   15   // chwilowy:  zbocze naciśnięcia wyzwala START

// ======= Logika =======
const char* AP_SSID = "Zawory-LoRa";
const char* AP_PASS = "misio1234";

const char*  PSK = "sekret";
const uint32_t OPEN_TTL_MS      = 0;        // brak TTL
const uint32_t PING_INTERVAL_MS = 2000;     // keep-alive: 2 s

WebServer server(80);

uint32_t seq = 1;
String   lastStatus = "Init";
int      lastAckRSSI = 0;
unsigned long lastPing = 0;

// Stan UI (startowo zamknięte/rozbrojone)
bool isOpenA = false;
bool isOpenB = false;
bool armActive = false;

// Muteks dla warstwy radiowej (eliminuje reentrancję)
volatile bool loraBusy = false;

// Stan poprzedni przycisków (do wykrywania zboczy)
bool lastValveA = true;  // bo INPUT_PULLUP → spoczynkowo HIGH
bool lastValveB = true;
bool lastArm    = true;
bool lastStartB = true;

// ======= OLED helper =======
void oled(const String& l1, const String& l2="", const String& l3="", const String& l4="") {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0,0);  display.println(l1);
  display.setCursor(0,16); display.println(l2);
  display.setCursor(0,32); display.println(l3);
  display.setCursor(0,48); display.println(l4);
  display.display();
}

String makeCmdNoInc(const String& cmd, const String& valve, uint32_t ttl_ms) {
  return String(PSK) + "|" + String(seq) + "|" + cmd + "|" + valve + "|" + String(ttl_ms);
}

void sendLoRa(const String& payload) {
#ifdef RADIO_CTRL
  digitalWrite(RADIO_CTRL, LOW);      // TX (PA ON)
  delayMicroseconds(2000);            // settle toru RF
#endif
  LoRa.idle();
  LoRa.beginPacket();
  LoRa.print(payload);
  LoRa.endPacket();                   // BLOKUJĄCO
#ifdef RADIO_CTRL
  digitalWrite(RADIO_CTRL, HIGH);     // RX (LNA ON)
  delayMicroseconds(2000);
#endif
  LoRa.receive();                     // na ACK
}

bool extractABState(const String& msg, String& outAB) {
  if (msg.startsWith("REPLAY|")) {
    String s = msg.substring(7);
    if (s.length()==4 && s[0]=='A' && s[2]=='B' &&
        (s[1]=='0'||s[1]=='1') && (s[3]=='0'||s[3]=='1')) { outAB = s; return true; }
    return false;
  }
  if (msg.length()==4 && msg[0]=='A' && msg[2]=='B' &&
      (msg[1]=='0'||msg[1]=='1') && (msg[3]=='0'||msg[3]=='1')) { outAB = msg; return true; }
  return false;
}

// Czeka na ACK dla danego SEQ.
// requireState=true: sukces tylko, gdy OK + stan A?B? (zawory/PING).
// requireState=false: sukces przy OK niezależnie od treści (ARM/START/DISARM).
bool waitAck(uint32_t expectSeq, bool requireState, uint16_t timeoutMs = 2000) {
  unsigned long t0 = millis();
  while ((uint16_t)(millis() - t0) < timeoutMs) {
    int sz = LoRa.parsePacket();
    if (sz) {
      String r; r.reserve(sz);
      while (LoRa.available()) r += (char)LoRa.read();

      int p1=r.indexOf('|'); if (p1<0) continue;
      int p2=r.indexOf('|', p1+1); if (p2<0) continue;
      int p3=r.indexOf('|', p2+1); if (p3<0) continue;

      String hdr = r.substring(0, p1);
      if (hdr != "ACK") continue;

      uint32_t s = r.substring(p1+1, p2).toInt();
      if (s != expectSeq) continue;

      String ok  = r.substring(p2+1, p3);
      String msg = r.substring(p3+1);

      lastAckRSSI = LoRa.packetRssi();
      Serial.print("ACK rx: "); Serial.println(r);

      if (ok == "ERR") { lastStatus = "ERR:" + msg; return true; }

      if (ok == "OK") {
        if (requireState) {
          String st;
          if (extractABState(msg, st)) {
            isOpenA = (st[1]=='1');
            isOpenB = (st[3]=='1');
            lastStatus = "OK";
            return true;
          }
          continue; // „wczesne” OK – czekamy dalej na stan
        } else {
          lastStatus = "OK";
          return true;
        }
      }
    }
    // brak server.handleClient() – zgodnie z Twoją działającą wersją (zero zmian w Wi-Fi/WWW)
    yield();
    esp_task_wdt_reset();
    delay(2);
  }
  lastStatus = "ACK TIMEOUT";
  return false;
}

bool sendWithRetryEx(const String& cmd, const String& valve, uint32_t ttl_ms, bool requireState, int retries=2) {
  if (loraBusy) return false;
  loraBusy = true;

  bool ok = false;
  for (int i=0; i<=retries; ++i) {
    String pkt = makeCmdNoInc(cmd, valve, ttl_ms);
    sendLoRa(pkt);
    if (waitAck(seq, requireState)) {
      ok = (lastStatus == "OK");
      seq++;
      break;
    }
    // timeout – kolejna próba z tym samym SEQ
  }

  loraBusy = false;
  return ok;
}

// Zawory/ PING – wymagamy stanu
inline bool sendWithRetryValve(const String& cmd, const String& valve, uint32_t ttl_ms, int retries=2) {
  return sendWithRetryEx(cmd, valve, ttl_ms, /*requireState=*/true, retries);
}

// ARM/START – nie wymagamy stanu
inline bool sendWithRetrySimple(const String& cmd, const String& valve="-", uint32_t ttl_ms=0, int retries=2) {
  return sendWithRetryEx(cmd, valve, ttl_ms, /*requireState=*/false, retries);
}

void sendCmdWeb(const String& c) {
  if (loraBusy) {
    lastStatus = "BUSY";
    oled("TX " + c, "ACK: BUSY", "AP: " + WiFi.softAPIP().toString());
    return;
  }

  // --- systemowe ---
  if (c=="ARM") {
    bool ok = sendWithRetrySimple("ARM");
    if (ok) armActive = true;
    oled("TX ARM", "ACK: " + lastStatus, "RSSI: " + String(lastAckRSSI));
    return;
  }
  if (c=="DISARM") {
    bool ok = sendWithRetrySimple("DISARM");
    if (ok) armActive = false;
    oled("TX DISARM", "ACK: " + lastStatus, "RSSI: " + String(lastAckRSSI));
    return;
  }
  if (c=="START") {
    if (!armActive) { lastStatus="NO ARM"; oled("TX START", "ACK: NO ARM"); return; }
    (void)sendWithRetrySimple("START");
    oled("TX START", "ACK: " + lastStatus, "RSSI: " + String(lastAckRSSI));
    return;
  }

  // --- zawory ---
  String valve  = (c.startsWith("A")) ? "A" : "B";
  String action = (c.endsWith("OPEN")) ? "OPEN" : "CLOSE";

  // Lokalna blokada duplikatów (po stronie UI)
  if ((valve=="A" && action=="OPEN"  && isOpenA) ||
      (valve=="A" && action=="CLOSE" && !isOpenA) ||
      (valve=="B" && action=="OPEN"  && isOpenB) ||
      (valve=="B" && action=="CLOSE" && !isOpenB)) {
    lastStatus = "ALREADY";
    oled("TX " + c, "ACK: ALREADY", "AP: " + WiFi.softAPIP().toString());
    return;
  }

  uint32_t ttl  = (action=="OPEN") ? OPEN_TTL_MS : 0;
  (void)sendWithRetryValve(action, valve, ttl, 2);

  String l2 = "ACK: " + lastStatus + " RSSI:" + String(lastAckRSSI);
  oled("TX " + c, l2, "AP: " + WiFi.softAPIP().toString());
}

String htmlPage() {
  String s;
  s.reserve(2600);
  s += "<!doctype html><meta name=viewport content='width=device-width,initial-scale=1'>";
  s += "<style>body{font-family:sans-serif;max-width:420px;margin:24px auto}";
  s += "button{width:100%;padding:16px;margin:8px 0;font-size:18px}";
  s += "button[disabled]{opacity:.5;cursor:not-allowed}</style>";
  s += "<h2>Sterowanie zaworami</h2>";
  s += "<p>Status ACK: <b>" + lastStatus + "</b>";
  s += " &nbsp; LoRa RSSI: " + String(lastAckRSSI) + " dBm</p>";

  s += "<h3>Zawór A</h3><form action='/cmd'>";
  s += String("<button name='c' value='A_OPEN' ")  + (isOpenA ? "disabled" : "") + ">A – Open</button>";
  s += String("<button name='c' value='A_CLOSE' ") + (!isOpenA ? "disabled" : "") + ">A – Close</button>";
  s += "</form>";

  s += "<h3>Zawór B</h3><form action='/cmd'>";
  s += String("<button name='c' value='B_OPEN' ")  + (isOpenB ? "disabled" : "") + ">B – Open</button>";
  s += String("<button name='c' value='B_CLOSE' ") + (!isOpenB ? "disabled" : "") + ">B – Close</button>";
  s += "</form>";

  s += "<h3>System</h3><form action='/cmd'>";
  s += String("<button name='c' value='ARM' ")    + (armActive ? "disabled" : "") + ">ARM ON</button>";
  s += String("<button name='c' value='DISARM' ") + (!armActive ? "disabled" : "") + ">ARM OFF</button>";
  s += String("<button name='c' value='START' ")  + (!armActive ? "disabled" : "") + ">START (MOSFETs)</button>";
  s += "</form>";

  s += "<p>AP IP: " + WiFi.softAPIP().toString() + "</p>";
  return s;
}

void handleRoot() { server.send(200, "text/html", htmlPage()); }

void handleCmd()  {
  if (!server.hasArg("c")) { server.sendHeader("Location","/"); server.send(302); return; }
  if (loraBusy) { lastStatus = "BUSY"; handleRoot(); return; }
  sendCmdWeb(server.arg("c"));
  handleRoot();
}

void setup() {
  Serial.begin(115200);

  setupBoards(true);

#ifdef  RADIO_TCXO_ENABLE
  pinMode(RADIO_TCXO_ENABLE, OUTPUT);
  digitalWrite(RADIO_TCXO_ENABLE, HIGH);
  delay(10);
#endif
#ifdef RADIO_CTRL
  pinMode(RADIO_CTRL, OUTPUT);
  digitalWrite(RADIO_CTRL, HIGH); // RX
#endif

  // LoRa
  LoRa.setPins(RADIO_CS_PIN, RADIO_RST_PIN, RADIO_DIO0_PIN);
  if (!LoRa.begin(868E6)) {
    oled("LoRa init FAIL");
  } else {
    LoRa.setSpreadingFactor(9);
    LoRa.setSignalBandwidth(125E3);
    LoRa.setCodingRate4(5);
    LoRa.setPreambleLength(12);
    LoRa.setSyncWord(0xAB);
    LoRa.enableCrc();
    LoRa.disableInvertIQ();
    LoRa.setTxPower(17);
    LoRa.receive();
  }

  // OLED
  Wire.begin(OLED_SDA, OLED_SCL);
  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  oled("Start...");

  // Wi-Fi AP (identycznie jak w działającym szkicu)
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  server.on("/",     handleRoot);
  server.on("/cmd",  handleCmd);
  server.begin();
  oled("AP: " + String(AP_SSID), WiFi.softAPIP().toString(), "Ready");

  // Przyciski funkcji
  pinMode(BTN_VALVE_A, INPUT_PULLUP);
  pinMode(BTN_VALVE_B, INPUT_PULLUP);
  pinMode(BTN_ARM,     INPUT_PULLUP);
  pinMode(BTN_START,   INPUT_PULLUP);

  // ZAPAMIĘTAJ STANY STARTOWE (żeby nie wyzwolić akcji przy włączeniu)
  lastValveA = digitalRead(BTN_VALVE_A);
  lastValveB = digitalRead(BTN_VALVE_B);
  lastArm    = digitalRead(BTN_ARM);
  lastStartB = digitalRead(BTN_START);

  // WDT
#if ESP_IDF_VERSION_MAJOR >= 5
  esp_task_wdt_config_t wdt_config = {};
  wdt_config.timeout_ms     = 8000;
  wdt_config.idle_core_mask = 0;
  wdt_config.trigger_panic  = true;
  esp_task_wdt_init(&wdt_config);
#else
  esp_task_wdt_init(8, true);
#endif
  esp_task_wdt_add(NULL);
}

void loop() {
  server.handleClient();

  // --- Zawór A: zbocza ---
  bool nowA = digitalRead(BTN_VALVE_A);
  if (nowA != lastValveA && !loraBusy) {
    if (nowA == LOW && !isOpenA)  { (void)sendWithRetryValve("OPEN","A",OPEN_TTL_MS,2); }
    if (nowA == HIGH && isOpenA)  { (void)sendWithRetryValve("CLOSE","A",0,2); }
  }
  lastValveA = nowA;

  // --- Zawór B: zbocza ---
  bool nowB = digitalRead(BTN_VALVE_B);
  if (nowB != lastValveB && !loraBusy) {
    if (nowB == LOW && !isOpenB)  { (void)sendWithRetryValve("OPEN","B",OPEN_TTL_MS,2); }
    if (nowB == HIGH && isOpenB)  { (void)sendWithRetryValve("CLOSE","B",0,2); }
  }
  lastValveB = nowB;

  // --- ARM/DISARM: zbocza ---
  bool nowArm = digitalRead(BTN_ARM);
  if (nowArm != lastArm && !loraBusy) {
    if (nowArm == LOW  && !armActive) { (void)sendWithRetrySimple("ARM");    if (lastStatus=="OK") armActive = true;  }
    if (nowArm == HIGH &&  armActive) { (void)sendWithRetrySimple("DISARM"); if (lastStatus=="OK") armActive = false; }
  }
  lastArm = nowArm;

  // --- START: zbocze naciśnięcia (LOW) ---
  bool nowStart = digitalRead(BTN_START);
  if ((nowStart == LOW) && (lastStartB == HIGH) && !loraBusy) {
    if (armActive) (void)sendWithRetrySimple("START");
    else { lastStatus="NO ARM"; oled("TX START", "ACK: NO ARM"); }
  }
  lastStartB = nowStart;

  // PING co 2 s — tylko gdy radio wolne
  if (PING_INTERVAL_MS && (millis() - lastPing > PING_INTERVAL_MS) && !loraBusy) {
    (void)sendWithRetryValve("PING","-",0,1);  // oczekujemy stanu A?B?
    lastPing = millis();
  }

  esp_task_wdt_reset();
}
