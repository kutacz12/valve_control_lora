/* RX — LilyGO T-Beam v1.2 (SX1276) + Serwa + MOSFET-y + Przekaźnik
 * ARM/DISARM -> przekaźnik (GPIO4, aktywne HIGH)
 * START -> impuls na MOSFET-ach (GPIO33)
 * MOSFET: low-side N-MOSFET (np. IRLZ44N), HIGH=ON, LOW=OFF
 */

#include <LoRa.h>
#include "LoRaBoards.h"
#include <ESP32Servo.h>
#include "esp_task_wdt.h"
#include "esp_idf_version.h"

// ====== USTAWIENIA ======
#define START_PULSE_MS 1000         // czas impulsu START (ms)
// #define ENABLE_START_DEBUG      // odkomentuj, by włączyć START_HOLD/START_OFF

// ---------- SERWA ----------
#define SERVO_A_PIN     25
#define SERVO_B_PIN     32
#define SERVO_DIR_A     (-1)
#define SERVO_DIR_B     (-1)
#define STEP_DEG        4
#define STEP_DELAY_MS   6
#define SERVO_MIN_ANG   0
#define SERVO_MAX_ANG   180

// ---------- DODATKOWE WYJŚCIA ----------
#define PIN_START 14   // MOSFET-y (low-side N-MOSFET), HIGH=ON
#define PIN_ARM   4    // Przekaźnik Grove (HIGH = ON)

// ---------- LINK ----------
static const char* PSK = "sekret";
#define LINK_LOSS_CLOSE_MS 10000   // 10 s

// ---------- STAN ----------
Servo sA, sB;
int posA = 90, posB = 90;
bool isOpenA = false, isOpenB = false;
unsigned long lastLink = 0;
bool linkLossClosed = false;
uint32_t lastSeq  = 0;

// START pulse
bool startActive = false;
unsigned long startTime = 0;

// ---------- SERWO HELPERS ----------
static inline void servoWrite(char v, int ang) {
  ang = constrain(ang, SERVO_MIN_ANG, SERVO_MAX_ANG);
  if (v=='A') { posA = ang; sA.write(ang); }
  else        { posB = ang; sB.write(ang); }
}

void moveRelative(char v, int delta) {
  int &ps = (v=='A') ? posA : posB;
  const int target = constrain(ps + delta, SERVO_MIN_ANG, SERVO_MAX_ANG);
  const int step   = (delta >= 0) ? STEP_DEG : -STEP_DEG;
  for (int a = ps; (step>0 ? a<target : a>target); a += step) {
    servoWrite(v, a);
    delay(STEP_DELAY_MS);
  }
  servoWrite(v, target);
}

void close90(char v) { int dir = (v=='A') ? SERVO_DIR_A : SERVO_DIR_B; moveRelative(v, +90*dir); }
void open90 (char v) { int dir = (v=='A') ? SERVO_DIR_A : SERVO_DIR_B; moveRelative(v, -90*dir); }

void ack(uint32_t seq, const char* ok, const String& msg = String("")) {
  String r = "ACK|" + String(seq) + "|" + String(ok) + "|" + msg;
  LoRa.idle(); LoRa.beginPacket(); LoRa.print(r); LoRa.endPacket();
  LoRa.receive();
}

bool parsePacket(String& m, String& psk, uint32_t& seq, String& cmd, char& valve, uint32_t& ttl) {
  int p1=m.indexOf('|'); if (p1<0) return false;
  int p2=m.indexOf('|',p1+1); if (p2<0) return false;
  int p3=m.indexOf('|',p2+1); if (p3<0) return false;
  int p4=m.indexOf('|',p3+1); if (p4<0) return false;
  psk   = m.substring(0,p1);
  seq   = m.substring(p1+1,p2).toInt();
  cmd   = m.substring(p2+1,p3);
  valve = m.substring(p3+1,p4).charAt(0);
  ttl   = m.substring(p4+1).toInt();
  return true;
}

static inline String stateStr() {
  return String("A") + (isOpenA?"1":"0") + "B" + (isOpenB?"1":"0");
}

// ---------- SETUP ----------
void setup()
{
  Serial.begin(115200);
  setupBoards();

  LoRa.setPins(RADIO_CS_PIN, RADIO_RST_PIN, RADIO_DIO0_PIN);
  if (!LoRa.begin(868E6)) { while(1) delay(1000); }
  LoRa.setSpreadingFactor(9);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.setPreambleLength(12);
  LoRa.setSyncWord(0xAB);
  LoRa.enableCrc();
  LoRa.receive();

  pinMode(SERVO_A_PIN, OUTPUT); digitalWrite(SERVO_A_PIN, LOW);
  pinMode(SERVO_B_PIN, OUTPUT); digitalWrite(SERVO_B_PIN, LOW);

  ESP32PWM::allocateTimer(0); ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2); ESP32PWM::allocateTimer(3);
  sA.setPeriodHertz(50); sB.setPeriodHertz(50);
  sA.attach(SERVO_A_PIN, 500, 2500);
  sB.attach(SERVO_B_PIN, 500, 2500);

  close90('A'); close90('B');
  isOpenA = false; isOpenB = false;

  pinMode(PIN_START, OUTPUT); digitalWrite(PIN_START, LOW);   // LOW=OFF (low-side)
  pinMode(PIN_ARM, OUTPUT);   digitalWrite(PIN_ARM, LOW);     // ARM OFF

  lastLink = millis();
  linkLossClosed = false;
}

// ---------- LOOP ----------
void loop()
{
  int n = LoRa.parsePacket();
  if (n) {
    linkLossClosed = false;
    String msg; msg.reserve(n);
    while (LoRa.available()) msg += (char)LoRa.read();
    lastLink = millis();

    String psk, cmd; uint32_t seq=0, ttl=0; char valve='-';
    if (!parsePacket(msg, psk, seq, cmd, valve, ttl)) { ack(0,"ERR","PARSE"); return; }

    if (psk != PSK) {
      ack(seq,"ERR","PSK");
    } else if (seq == lastSeq) {
      // REPLAY zwraca stan A?B?
      ack(seq,"OK","REPLAY|" + stateStr());
    } else {
      lastSeq = seq;

      if (cmd=="PING") {
        ack(seq,"OK", stateStr());

      } else if (cmd=="CLOSE" || cmd=="OPEN") {
        bool* flag = (valve=='A') ? &isOpenA : (valve=='B') ? &isOpenB : nullptr;
        if (!flag) { ack(seq,"ERR","VALVE"); }
        else if (cmd=="CLOSE") { if (*flag) { close90(valve); *flag=false; } ack(seq,"OK", stateStr()); }
        else if (cmd=="OPEN")  { if (!*flag) { open90(valve); *flag=true; }  ack(seq,"OK", stateStr()); }

      } else if (cmd=="START") {
        // START tylko gdy ARM=ON
        if (digitalRead(PIN_ARM)==HIGH) {
          digitalWrite(PIN_START, HIGH);      // włącz MOSFET (low-side)
          startActive = true;
          startTime = millis();
          ack(seq,"OK","START_PULSE");
        } else {
          ack(seq,"ERR","NO_ARM");
        }

#ifdef ENABLE_START_DEBUG
      } else if (cmd=="START_HOLD") {
        if (digitalRead(PIN_ARM)==HIGH) {
          digitalWrite(PIN_START, HIGH);      // trzymaj włączone (test)
          startActive = false;
          ack(seq,"OK","START_HOLD");
        } else {
          ack(seq,"ERR","NO_ARM");
        }
      } else if (cmd=="START_OFF") {
        digitalWrite(PIN_START, LOW);         // wyłącz (test)
        startActive = false;
        ack(seq,"OK","START_OFF");
#endif

      } else if (cmd=="ARM") {
        digitalWrite(PIN_ARM, HIGH);
        ack(seq,"OK","ARM_ON");

      } else if (cmd=="DISARM") {
        digitalWrite(PIN_ARM, LOW);
        ack(seq,"OK","ARM_OFF");

      } else {
        ack(seq,"ERR","CMD");
      }
    }
    LoRa.receive();
  }

  // --- impuls START ---
  if (startActive && (millis() - startTime >= START_PULSE_MS)) {
    digitalWrite(PIN_START, LOW);   // wyłącz MOSFET
    startActive = false;
  }

  // --- Auto-close zaworów po utracie linku ---
  if (!linkLossClosed && (millis() - lastLink > LINK_LOSS_CLOSE_MS)) {
    if (isOpenA) { close90('A'); isOpenA=false; }
    if (isOpenB) { close90('B'); isOpenB=false; }
    linkLossClosed = true;
  }
}
