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
#define VBAT_CAL  1.00f   // калибровочный множитель: покажет вольтметр / покажет пульт

// ===== Определение режима зарядки =====
#define CHRG_PIN  2    // CHRG: низкий = идёт зарядка
#define STDBY_PIN 3    // STDBY: низкий = заряд завершён

// Отсчётов таблицы на один щелчок энкодера. EC11 обычно 4.
// Если за щелчок меню прыгает на 2 строки — поставь 2; если полшага — 2→4.
#define ENC_DIV  4

// ===== Шрифты =====
#define FONT_BAR     u8g2_font_5x8_t_cyrillic
#define FONT_RUS     u8g2_font_6x12_t_cyrillic
#define FONT_RUS_BIG u8g2_font_9x15_t_cyrillic
#define FONT_NUM     u8g2_font_logisoso28_tn
#define FONT_NUM_S u8g2_font_logisoso22_tn   // цифры и минус — только числа
#define FONT_VAL     u8g2_font_logisoso16_tn

#define FW_VERSION "0.4.2"

bool isCharging = false;
bool chargeDone = false;

float peerAdj = 0.0f;   // доворот в HOLD с основного блока
volatile float peerTilt = 0.0f;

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

// ===== Энергосбережение экрана =====
uint32_t lastActivity = 0;
bool dispOn = true;
const uint32_t DISPLAY_OFF_MS = 20000;   // гасим экран через 20 с простоя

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

void chrgInit() {
  pinMode(CHRG_PIN, INPUT_PULLUP);
  pinMode(STDBY_PIN, INPUT_PULLUP);
}

void chrgUpdate() {
  isCharging = (digitalRead(CHRG_PIN) == LOW);
  chargeDone = (digitalRead(STDBY_PIN) == LOW);
}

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
    char buf[100]; int n = min(len, 99); memcpy(buf, data, n); buf[n] = 0;
  float az; int h, s;
    if (sscanf(buf, "{\"az\":%f,\"h\":%d,\"s\":%d}", &az, &h, &s) == 3) {
      peerAzimuth = az; peerHold = h; peerScan = s;
      const char* a = strstr(buf, "\"adj\":");
      if (a) peerAdj = atof(a + 6);
      // параметры блока — только вне экранов редактирования,
      // иначе входящий пакет собьёт значение под рукой энкодера
      if (ui != SCR_EDIT_SPEED && ui != SCR_EDIT_SCANANG && ui != SCR_EDIT_STEP) {
        const char* q;
        if ((q = strstr(buf, "\"sp\":"))) scanSpeed = atof(q + 5);
        if ((q = strstr(buf, "\"sa\":"))) scanAngle = atof(q + 5);
        if ((q = strstr(buf, "\"st\":"))) stepAngle  = atof(q + 5);
      }
      
            const char* t;
      if ((t = strstr(buf, "\"tl\":"))) peerTilt = atof(t + 5);
      if (ui != SCR_PERSP) tiltAngle = peerTilt;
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

// ===== АКБ: измерение с усреднением и гистерезисом =====
static int batPercentCached = -1;          // показанный процент, -1 = ещё не измеряли
static uint32_t batLastMs = 0;
const uint32_t BAT_PERIOD_MS = 10000;      // пересчёт раз в 10 с
const int BAT_HYST = 2;                    // гистерезис в процентах

float batVoltage() {
  long sum = 0;
  for (int i = 0; i < 16; i++) {           // 16 отсчётов подряд — шум осредняется
    sum += analogRead(BAT_PIN);
    delay(2);
  }
  float raw = sum / 16.0f;
  // масштаб под свою калибровку: (измеренное_вольтметром / показанное) — оставь свой коэффициент
  return raw * (3.3f / 4095.0f) * 2.0f * VBAT_CAL;   // делитель /2, калибровочный множитель
}

int batPercent() {
  uint32_t now = millis();
  if (batPercentCached >= 0 && now - batLastMs < BAT_PERIOD_MS)
    return batPercentCached;               // в течение периода — показываем кэш, не мельтешим

  float v = batVoltage();
  // кусочная шкала лития: примерно честнее линейной
  int p;
  if      (v >= 4.10f) p = 100;
  else if (v >= 4.00f) p = 90 + (int)((v - 4.00f) / 0.10f * 10);
  else if (v >= 3.85f) p = 70 + (int)((v - 3.85f) / 0.15f * 20);
  else if (v >= 3.70f) p = 40 + (int)((v - 3.70f) / 0.15f * 30);
  else if (v >= 3.55f) p = 15 + (int)((v - 3.55f) / 0.15f * 25);
  else if (v >= 3.30f) p = 5  + (int)((v - 3.30f) / 0.25f * 10);
  else                 p = (v > 3.10f) ? 3 : 0;

  // гистерезис: меняем показание, только если сдвиг >= BAT_HYST
  if (batPercentCached >= 0 && abs(p - batPercentCached) < BAT_HYST)
    p = batPercentCached;

  batPercentCached = p;
  batLastMs = now;
  return p;
}


// ===== Прогноз времени работы от АКБ =====
// Оценка по напряжению, точность +-15..20%. Уточните константы по факту:
// замерьте реальный ток USB-тестером и подставьте свои значения.
#define BAT_CAPACITY_MAH   2200.0f  // ёмкость вашей 18650 — подставьте свою!
#define CURRENT_BASE_MA     90.0f   // радиомодуль + MCU при погашенном экране
#define CURRENT_DISPLAY_MA  22.0f   // добавка при включённом OLED

int estRuntimeMinutes() {
  int p = batPercent();
  if (p <= 0) return 0;
  float remaining = BAT_CAPACITY_MAH * p / 100.0f;
  float ma = CURRENT_BASE_MA + (dispOn ? CURRENT_DISPLAY_MA : 0.0f);
  return (int)(remaining / ma * 60.0f);
}

void drawBatteryIcon(int x, int y, int p) {
  u8g2.drawFrame(x, y, 12, 7);
  u8g2.drawBox(x + 12, y + 2, 2, 3);
  int w = map(p, 0, 100, 0, 10);
  if (w > 0) u8g2.drawBox(x + 1, y + 1, w, 5);
}

void drawBolt(int x, int y) {          // молния ~8 px высотой
  u8g2.drawLine(x,   y - 8, x + 3, y - 2);
  u8g2.drawLine(x + 3, y - 2, x - 1, y - 2);
  u8g2.drawLine(x - 1, y - 2, x + 2, y);
}

// ===== Статусная строка =====
void drawStatus() {
  u8g2.setFont(FONT_BAR);
  u8g2.drawUTF8(0, 8, peerSeen ? "Связь есть" : "Нет связи");
  int p = batPercent();
  char buf[8];
  snprintf(buf, sizeof(buf), "%d%%", p);
  int px = 128 - u8g2.getStrWidth(buf) - 26;     // сдвинули влево, освободили место под молнию
  u8g2.drawStr(px, 8, buf);
  if (isCharging) drawBolt(px + u8g2.getStrWidth(buf) + 4, 9);
  drawBatteryIcon(128 - 16, 1, p);
  u8g2.drawHLine(0, 15, 128);
}


// метка режима: активная — инверсией, коробка подгоняется по ширине текста
void drawModeLabel(int x, int y, const char* txt, bool active) {
  u8g2.setFont(FONT_RUS);
  int w = u8g2.getStrWidth(txt);
  if (active) {
    u8g2.drawBox(x - 2, y - u8g2.getAscent() - 1, w + 4,
                 u8g2.getAscent() - u8g2.getDescent() + 2);
    u8g2.setDrawColor(0);
    u8g2.drawUTF8(x, y, txt);
    u8g2.setDrawColor(1);
  } else {
    u8g2.drawUTF8(x, y, txt);
  }
}

// ===== Экраны =====
void drawMain() {
  u8g2.clearBuffer();
  drawStatus();
  char buf[16];

  // --- левая половина: крупный азимут ---
  snprintf(buf, sizeof(buf), "%d", (int)(peerAzimuth + 0.5f));
  u8g2.setFont(FONT_NUM);
  if (u8g2.getStrWidth(buf) > 54) u8g2.setFont(FONT_NUM_S);
  u8g2.drawStr(2, 52, buf);
  int w = u8g2.getStrWidth(buf);
  u8g2.drawCircle(2 + w + 5, 32, 2);
  u8g2.drawVLine(63, 0, 64);

  // --- правая половина: сводка ---
  u8g2.setFont(FONT_RUS);
  snprintf(buf, sizeof(buf), "накл. %.1f", peerTilt);
  u8g2.drawUTF8(68, 28, buf);
  snprintf(buf, sizeof(buf), "шаг  %.0f", stepAngle);
  u8g2.drawUTF8(68, 42, buf);

  drawModeLabel(68, 55, "HOLD", peerHold);
  drawModeLabel(100, 55, "SCAN", peerScan);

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
  char buf[30];
  snprintf(buf, sizeof(buf), "ПО: v%s", FW_VERSION);
  u8g2.drawUTF8(0, 46, buf);
  float v = batVoltage();          // свежий замер, ~32 мс — для экрана «Инфо» нормально
  int p = batPercent();
  int mins = estRuntimeMinutes();
  if (isCharging)
    snprintf(buf, sizeof(buf), "АКБ %.2fВ %d%% ЗАРЯД", v, p);
  else if (chargeDone)
    snprintf(buf, sizeof(buf), "АКБ %.2fВ %d%% ПОЛН", v, p);
  else
    snprintf(buf, sizeof(buf), "АКБ %.2fВ %d%% ~%dч%02d", v, p, mins / 60, mins % 60);
  u8g2.drawUTF8(0, 62, buf);
  u8g2.sendBuffer();
}


// ===== Перерисовка только при изменении =====
int  lastUi = -1, lastSel = -1, lastVal = -1, lastAz = -1, lastBat = -1;
bool lastH = false, lastS = false, lastSeen = true;
bool lastBind = false;

void drawIfChanged() {
  if (!dispOn) return;   // экран спит — рисовать некому; при пробуждении lastUi = -1 всё перерисует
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

bool lastChg = false, lastFull = false;
float lastTilt = -999.0f;
  bool dirty = (ui != lastUi) || (val != lastVal) || (bat != lastBat)
            || (ui == SCR_MENU && menuSel != lastSel)
            || (ui == SCR_MAIN && (az != lastAz || peerHold != lastH ||
                                   peerScan != lastS || peerSeen != lastSeen))
            || (ui == SCR_SCAN && az != lastAz) || (ui == SCR_TURN && az != lastAz)            || (ui == SCR_INFO && (isCharging != lastChg || chargeDone != lastFull))
            || (ui == SCR_MAIN && peerTilt != lastTilt);
  if (!dirty) return;



  lastUi = ui; lastSel = menuSel; lastVal = val; lastAz = az; lastBat = bat;
  lastH = peerHold; lastS = peerScan; lastSeen = peerSeen;  lastBind = bindDone;
  lastChg = isCharging; lastFull = chargeDone; lastTilt = peerTilt;

  switch (ui) {
    case SCR_MAIN:        drawMain();  break;
    case SCR_MENU:        drawMenu();  break;
    case SCR_TURN:        drawTurn();  break;
    case SCR_HOLD:        drawEditor("Доворот", holdAdj, true, "кнопка = выход"); break;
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
  chrgInit();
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
  static uint32_t btnDownAt = 0;
  static bool longFired = false;
  bool btnLong = false;
  if (btn && !btnPrev) { btnDownAt = millis(); longFired = false; }
  if (btn && !longFired && millis() - btnDownAt > 900) { longFired = true; btnLong = true; }
  bool btnClick = !btn && btnPrev && !longFired;   // короткое = отпустил, не передержав
  btnPrev = btn;

  // долгое нажатие — возврат на главный экран (кроме экрана привязки)
  if (btnLong && ui != SCR_MAIN && ui != SCR_BIND) ui = SCR_MAIN;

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
          case 1: ui = SCR_HOLD; holdAdj = peerAdj; sendCmd("holdSet", 1); break;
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
      stepAngle = constrain(stepAngle + d, 3.0f, 15.0f);   // целые градусы, как на странице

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
  bool holdClick = holdNow && !holdPrev;
  if (holdClick) sendCmd("holdSet", peerHold ? 0 : 1);
  holdPrev = holdNow;

  bool scanNow = btnPressed(BTN_SCAN, scanS, scanT);
  bool scanClick = scanNow && !scanPrev;
  if (scanClick) sendCmd("scanSet", peerScan ? 0 : 1);
  scanPrev = scanNow;

  // пульс жизни для веб-индикатора пульта
  static uint32_t lastPing = 0;
  if (millis() - lastPing > 1000) { lastPing = millis(); sendCmd("ping", 0); }

  // энергосбережение: экран гаснет при простое, оживает от любой активности
  bool active = (d != 0) || btnClick || holdClick || scanClick;
  if (active) lastActivity = millis();
  bool wantOn = active || (millis() - lastActivity < DISPLAY_OFF_MS)
             || (ui == SCR_BIND);        // при привязке экран не гасим — там всё по таймингам
  if (wantOn != dispOn) {
    dispOn = wantOn;
    u8g2.setPowerSave(dispOn ? 0 : 1);   // 1 — контроллер SSD1306 в сон
    if (dispOn) lastUi = -1;             // при пробуждении — перерисовать принудительно
  }

  if (peerSeen && millis() - lastRx > 5000) peerSeen = false;
  chrgUpdate();
  drawIfChanged();
}
