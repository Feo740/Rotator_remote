#include <Arduino.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <Preferences.h>


// ===== Пины =====
#define ENC_A    4
#define ENC_B    5
#define ENC_BTN  6
#define BTN_HOLD 7
#define BTN_SCAN 13
#define BAT_PIN  1     // АЦП батареи; нужен делитель 100к/100к от плюса АКБ!

// Отсчётов таблицы на один щелчок энкодера. EC11 обычно 4.
// Если за щелчок меню прыгает на 2 строки — поставь 2; если полшага — 2→4.
#define ENC_DIV  4

// ===== Шрифты =====
#define FONT_BAR     u8g2_font_5x8_t_cyrillic
#define FONT_RUS     u8g2_font_6x12_t_cyrillic
#define FONT_RUS_BIG u8g2_font_9x15_t_cyrillic
#define FONT_NUM     u8g2_font_logisoso28_tn
#define FONT_VAL     u8g2_font_logisoso16_tn

#define FW_VERSION "0.4.1"

bool bindDone = false;      // привязка в этом сеансе прошла успешно
uint32_t bindTx = 0;        // время последнего широковещательного пакета
volatile bool bindOkFlag = false;
uint8_t bindOkMac[6];
// ===== Экран =====
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

// ===== Состояние, приходящее от основного блока =====
volatile float peerAzimuth = 0;
volatile bool  peerHold = false, peerScan = false, peerSeen = false;
uint32_t lastRx = 0;
uint8_t peerMac[6] = {0};
bool paired = false;

// ===== Параметры =====
float stepAngle = 10.0f;
float scanSpeed = 5.0f;
float scanAngle = 45.0f;
float tiltAngle = 0.0f;
float holdAdj   = 0.0f;

// ===== UI =====
enum UiState { SCR_MAIN, SCR_MENU, SCR_TURN, SCR_HOLD, SCR_SCAN,
               SCR_PERSP, SCR_EDIT_SPEED, SCR_EDIT_SCANANG,
               SCR_EDIT_STEP, SCR_BIND, SCR_INFO };
UiState ui = SCR_MAIN;

const char* menuItems[] = {
  "Поворот", "HOLD", "SCAN", "Perspektiva",
  "SCAN угол", "SCAN скорость", "Шаг поворота",
  "Привязка", "Инфо"
};
const int MENU_N = 9;
int menuSel = 0;

// ===== Энкодер: прерывания =====
volatile int encTotal = 0;               // сырые отсчёты (по 4 на щелчок)

void IRAM_ATTR encIsr() {
  static uint8_t last = 0;
  static const int8_t tbl[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
  uint8_t cur = ((uint8_t)digitalRead(ENC_A) << 1) | (uint8_t)digitalRead(ENC_B);
  encTotal += tbl[(last << 2) | cur];
  last = cur;
}

int8_t encTake() {                       // забрать целые щелчки, остаток хранить
  noInterrupts();
  int total = encTotal;
  int8_t steps = total / ENC_DIV;
  encTotal = total % ENC_DIV;
  interrupts();
  return steps;
}

// ===== ESP-NOW =====
void onRecv(const uint8_t* mac, const uint8_t* data, int len) {
  char buf[64]; int n = min(len, 63); memcpy(buf, data, n); buf[n] = 0;
  float az; int h, s;
  if (sscanf(buf, "{\"az\":%f,\"h\":%d,\"s\":%d}", &az, &h, &s) == 3) {
    peerAzimuth = az; peerHold = h; peerScan = s;
    peerSeen = true; lastRx = millis();
    return;
  }
  if (strstr(buf, "bindOk") && ui == SCR_BIND) {
    memcpy(bindOkMac, mac, 6);
    bindOkFlag = true;
  }
}

// Обёртка под новый API (ESP-IDF 5): добавление пира через структуру
void addPeer(const uint8_t* mac) {
  esp_now_del_peer(mac);                 // если уже добавлен — просто перезапишем
  esp_now_peer_info_t p;
  memset(&p, 0, sizeof(p));
  memcpy(p.peer_addr, mac, 6);
  p.channel = 1;
  p.ifidx = WIFI_IF_STA;
  p.encrypt = false;
  if (esp_now_add_peer(&p) != ESP_OK) Serial.println("[NOW] add_peer fail");
}

void espNowInit() {
  WiFi.mode(WIFI_STA);
  WiFi.channel(1);
  if (esp_now_init() == ESP_OK) Serial.println("[NOW] init ok");
   esp_now_register_recv_cb(onRecv);
  uint8_t bcast[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
  addPeer(bcast);
}

void sendCmd(const char* cmd, float val) {
  if (!paired) return;
  char buf[48];
  snprintf(buf, sizeof(buf), "{\"cmd\":\"%s\",\"val\":%.1f}", cmd, val);
  esp_now_send(peerMac, (const uint8_t*)buf, strlen(buf) + 1);
}

// ===== Кнопки с антидребезгом =====
bool btnPressed(int pin, bool& stable, uint32_t& lastCh) {
  bool now = !digitalRead(pin);
  if (now != stable && millis() - lastCh > 30) { stable = now; lastCh = millis(); }
  return stable;
}
bool encBtnS = false, holdS = false, scanS = false;
uint32_t encBtnT = 0, holdT = 0, scanT = 0;

// ===== Действия =====
// d — сколько щелчков накопилось, angle — суммарный угол на них
void doJog(int8_t d, float angle) {
  if (d == 0 || angle <= 0) return;
  sendCmd(d > 0 ? "cw" : "ccw", angle);
}

// ===== Батарея =====
int batPercent() {
  static long avg = -1;
  int raw = analogRead(BAT_PIN);
  if (avg < 0) avg = raw;
  avg = (avg * 3 + raw) / 4;
  float v = avg * 3.3f / 4095.0f * 2.0f;
  return (int)constrain((v - 3.2f) / 1.0f * 100.0f, 0, 100);
}

void drawBatteryIcon(int x, int y, int p) {
  u8g2.drawFrame(x, y, 12, 7);
  u8g2.drawBox(x + 12, y + 2, 2, 3);
  int w = map(p, 0, 100, 0, 10);
  if (w > 0) u8g2.drawBox(x + 1, y + 1, w, 5);
}

// ===== Статусная строка =====
void drawStatus() {
  u8g2.setFont(FONT_BAR);
  u8g2.drawUTF8(0, 8, peerSeen ? "Связь есть" : "Нет связи");
  int p = batPercent();
  char buf[8];
  snprintf(buf, sizeof(buf), "%d%%", p);
  u8g2.drawStr(128 - u8g2.getStrWidth(buf) - 20, 8, buf);
  drawBatteryIcon(128 - 16, 1, p);
  u8g2.drawHLine(0, 15, 128);
}

// ===== Экраны =====
void drawMain() {
  u8g2.clearBuffer();
  drawStatus();
  char buf[16];
  u8g2.setFont(FONT_NUM);
  snprintf(buf, sizeof(buf), "%d", (int)(peerAzimuth + 0.5f));
  u8g2.drawStr(8, 52, buf);
  u8g2.drawCircle(10 + u8g2.getStrWidth(buf), 32, 2);
  u8g2.setFont(FONT_RUS);
  if (peerHold) u8g2.drawUTF8(70, 62, "HOLD");
  if (peerScan) u8g2.drawUTF8(102, 62, "SCAN");
  u8g2.sendBuffer();
}

void drawMenu() {
  u8g2.clearBuffer();
  drawStatus();
  u8g2.setFont(FONT_RUS);
  int top = menuSel - 1;
  if (top < 0) top = 0;
  if (top > MENU_N - 3) top = MENU_N - 3;
  for (int i = 0; i < 3; i++) {
    int idx = top + i;
    if (idx >= MENU_N) break;
    int y = 28 + i * 13;
    if (idx == menuSel) { u8g2.drawBox(0, y - 10, 126, 12); u8g2.setDrawColor(0); }
    u8g2.drawUTF8(6, y, menuItems[idx]);
    u8g2.setDrawColor(1);
  }
  u8g2.drawBox(126, 16 + map(menuSel, 0, MENU_N - 1, 0, 42), 2, 6);
  u8g2.sendBuffer();
}

void drawEditor(const char* title, float val, bool showVal = true,
                const char* hint = "кнопка = сохранить") {
  u8g2.clearBuffer();
  drawStatus();
  u8g2.setFont(FONT_RUS_BIG);
  u8g2.drawUTF8(0, 28, title);
  u8g2.setFont(FONT_VAL);
  char buf[24];
  if (showVal) snprintf(buf, sizeof(buf), "%.1f", val);
  else         snprintf(buf, sizeof(buf), "...");
  u8g2.drawStr(34, 50, buf);
  u8g2.setFont(FONT_RUS);
  u8g2.drawUTF8(0, 63, hint);
  u8g2.sendBuffer();
}


void drawTurn() {
  u8g2.clearBuffer();
  drawStatus();
  u8g2.setFont(FONT_RUS_BIG);
  u8g2.drawUTF8(0, 28, "Поворот");
  u8g2.setFont(FONT_VAL);
  char buf[16];
  snprintf(buf, sizeof(buf), "%d", (int)(peerAzimuth + 0.5f));
  u8g2.drawStr(34, 50, buf);
  u8g2.setFont(FONT_RUS);
  u8g2.drawUTF8(0, 63, "кнопка = выход");
  u8g2.sendBuffer();
}

void drawScan() {
  u8g2.clearBuffer();
  drawStatus();
  u8g2.setFont(FONT_NUM);
  char buf[16];
  snprintf(buf, sizeof(buf), "%d", (int)(peerAzimuth + 0.5f));
  u8g2.drawStr(8, 48, buf);
  u8g2.drawCircle(10 + u8g2.getStrWidth(buf), 28, 2);
  u8g2.setFont(FONT_RUS);
  snprintf(buf, sizeof(buf), "уг.%.0f  скор.%.1f", scanAngle, scanSpeed);
  u8g2.drawUTF8(0, 62, buf);
  u8g2.sendBuffer();
}

void drawInfo() {
  u8g2.clearBuffer();
  drawStatus();
  u8g2.setFont(FONT_RUS_BIG);
  u8g2.drawUTF8(0, 30, "Пульт ротатора");
  u8g2.setFont(FONT_RUS);
  char buf[24];
  snprintf(buf, sizeof(buf), "ПО: v%s", FW_VERSION);
  u8g2.drawUTF8(0, 48, buf);
  u8g2.sendBuffer();
}

// ===== Перерисовка только при изменении =====
int  lastUi = -1, lastSel = -1, lastVal = -1, lastAz = -1, lastBat = -1;
bool lastH = false, lastS = false, lastSeen = true;
bool lastBind = false;

void drawIfChanged() {
  int az = (int)(peerAzimuth + 0.5f);
  int bat = batPercent();
  int val;
  switch (ui) {
    case SCR_EDIT_STEP:    val = (int)(stepAngle * 10); break;
    case SCR_EDIT_SPEED:   val = (int)(scanSpeed * 10); break;
    case SCR_EDIT_SCANANG: val = (int)scanAngle;        break;
    case SCR_PERSP:        val = (int)(tiltAngle * 2);  break;
    case SCR_HOLD:         val = (int)(holdAdj * 2);    break;
    default:               val = menuSel;               break;
  }
  bool dirty = (ui != lastUi) || (val != lastVal) || (bat != lastBat)
            || (ui == SCR_MENU && menuSel != lastSel)
            || (ui == SCR_MAIN && (az != lastAz || peerHold != lastH ||
                                   peerScan != lastS || peerSeen != lastSeen))
            || (ui == SCR_SCAN && az != lastAz);
  if (!dirty) return;



  lastUi = ui; lastSel = menuSel; lastVal = val; lastAz = az; lastBat = bat;
  lastH = peerHold; lastS = peerScan; lastSeen = peerSeen;  lastBind = bindDone;

  switch (ui) {
    case SCR_MAIN:        drawMain();  break;
    case SCR_MENU:        drawMenu();  break;
    case SCR_TURN:        drawTurn();  break;
    case SCR_HOLD:        drawEditor("HOLD коррекция", holdAdj); break;
    case SCR_SCAN:        drawScan();  break;
    case SCR_PERSP:       drawEditor("Наклон", tiltAngle); break;
    case SCR_EDIT_SPEED:  drawEditor("Скорость скан.", scanSpeed); break;
    case SCR_EDIT_SCANANG:drawEditor("Угол скан.", scanAngle); break;
    case SCR_EDIT_STEP:   drawEditor("Шаг поворота", stepAngle); break;
    case SCR_BIND:        drawEditor(bindDone ? "Привязано!" : "Привязка...", 0, false, "кнопка = выход"); break;
    case SCR_INFO:        drawInfo();  break;
  }
}

// ===== Настройка =====
void setup() {
  Serial.begin(115200);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(ENC_BTN, INPUT_PULLUP);
  pinMode(BTN_HOLD, INPUT_PULLUP);
  pinMode(BTN_SCAN, INPUT_PULLUP);
  analogReadResolution(12);

  attachInterrupt(digitalPinToInterrupt(ENC_A), encIsr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), encIsr, CHANGE);

  u8g2.begin();
  u8g2.setBusClock(400000);
  espNowInit();
   {
    Preferences p; p.begin("rem", true);
    if (p.getBytesLength("mac") == 6) {
      p.getBytes("mac", peerMac, 6);
      paired = true;
      addPeer(peerMac);
      char m[18];
      snprintf(m, sizeof(m), "%02X:%02X:%02X:%02X:%02X:%02X",
               peerMac[0], peerMac[1], peerMac[2],
               peerMac[3], peerMac[4], peerMac[5]);
      Serial.printf("[NOW] сохранён MAC основного блока: %s\n", m);
    }
    p.end();
  }
  Serial.println("=== Rotator_remote v" FW_VERSION " ===");
}

// ===== Главный цикл =====
void loop() {
  int8_t d = encTake();
  bool btn = btnPressed(ENC_BTN, encBtnS, encBtnT);
  static bool btnPrev = false;
  bool btnClick = btn && !btnPrev;
  btnPrev = btn;

  static uint32_t lastJog = 0, lastAdjTx = 0;

  switch (ui) {
    case SCR_MAIN:
      if (d && millis() - lastJog > 120) { lastJog = millis(); doJog(d, fabs((float)d) * stepAngle); }
      if (btnClick) { ui = SCR_MENU; menuSel = 0; }
      break;

    case SCR_MENU:
      if (d) menuSel = (menuSel + d + MENU_N) % MENU_N;
      if (btnClick) {
        switch (menuSel) {
          case 0: ui = SCR_TURN; break;
          case 1: ui = SCR_HOLD; sendCmd("holdSet", 1); break;
          case 2: ui = SCR_SCAN; sendCmd("scanSet", 1); break;
          case 3: ui = SCR_PERSP;        break;
          case 4: ui = SCR_EDIT_SCANANG; break;
          case 5: ui = SCR_EDIT_SPEED;   break;
          case 6: ui = SCR_EDIT_STEP;    break;
          case 7: bindDone = false; ui = SCR_BIND; break;
          case 8: ui = SCR_INFO;         break;
        }
      }
      break;

    case SCR_TURN:
      if (d && millis() - lastJog > 100) { lastJog = millis(); doJog(d, fabs((float)d) * stepAngle); }
      if (btnClick) ui = SCR_MENU;
      break;

    case SCR_HOLD:
      if (d) {
        holdAdj = constrain(holdAdj + d * 0.5f, -30.0f, 30.0f);
        if (millis() - lastAdjTx > 300) { lastAdjTx = millis(); sendCmd("holdAdj", holdAdj); }
      }
      if (btnClick) { sendCmd("holdAdj", holdAdj); sendCmd("holdSet", 0); ui = SCR_MENU; }
      break;

    case SCR_SCAN:
      if (btnClick) { sendCmd("scanSet", 0); ui = SCR_MENU; }
      break;

    case SCR_PERSP:
      tiltAngle = constrain(tiltAngle + d * 0.5f, 0.0f, 90.0f);
      if (btnClick) { sendCmd("tiltSet", tiltAngle); ui = SCR_MENU; }
      break;

    case SCR_EDIT_SPEED:
      scanSpeed = constrain(scanSpeed + d * 0.5f, 1.0f, 60.0f);
      if (btnClick) { sendCmd("setScan", scanSpeed); ui = SCR_MENU; }
      break;

    case SCR_EDIT_SCANANG:
      scanAngle = constrain(scanAngle + d, 45.0f, 270.0f);
      if (btnClick) { sendCmd("setScanAng", scanAngle); ui = SCR_MENU; }
      break;

    case SCR_EDIT_STEP:
      stepAngle = constrain(stepAngle + d * 0.5f, 3.0f, 15.0f);
      if (btnClick) { sendCmd("setStep", stepAngle); ui = SCR_MENU; }
      break;

    case SCR_BIND:
      if (!bindDone && bindOkFlag) {
        bindOkFlag = false;
           memcpy(peerMac, bindOkMac, 6);
        addPeer(peerMac);
        paired = true;
        bindDone = true;
        Preferences p; p.begin("rem", false);
        p.putBytes("mac", peerMac, 6);
        p.end();
        Serial.println("[NOW] привязка завершена");
      }
      if (!bindDone && millis() - bindTx > 1000) {
        bindTx = millis();
        uint8_t bcast[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
        const char* msg = "{\"cmd\":\"bind\"}";
        esp_now_send(bcast, (const uint8_t*)msg, strlen(msg) + 1);
      }
      if (btnClick) ui = SCR_MENU;
      break;


    case SCR_INFO:
      if (btnClick) ui = SCR_MENU;
      break;
  }

  // быстрые клавиши HOLD/SCAN — по фронту
  static bool holdPrev = false, scanPrev = false;
  bool holdNow = btnPressed(BTN_HOLD, holdS, holdT);
  if (holdNow && !holdPrev) sendCmd("hold", 0);
  holdPrev = holdNow;

  bool scanNow = btnPressed(BTN_SCAN, scanS, scanT);
  if (scanNow && !scanPrev) sendCmd("scan", 0);
  scanPrev = scanNow;

  if (peerSeen && millis() - lastRx > 5000) peerSeen = false;

  drawIfChanged();
}
