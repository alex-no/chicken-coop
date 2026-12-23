/*
 * Контроллер курятника — NodeMCU ESP8266.
 *
 * Этап 3: полная программа по chicken-coop-algorithm.md.
 *   - 6 режимов меню; в режимах 2–6 — редактирование настроек (п. 2, 5–8);
 *   - установка времени DS3231 в режиме 4 (п. 7);
 *   - автоматика: вентилятор по влажности, обогрев по температуре, две линии света по окнам
 *     времени и датчику освещённости BH1750 (п. 4, 8);
 *   - ручное управление нагрузками и его автоматическое окончание (п. 4.4);
 *   - реакция на отказы DHT22, BH1750 и часов (п. 9);
 *   - настройки во flash с контрольной суммой (п. 1).
 * Реле включаются только при RELAYS_ENABLED = true (см. константу ниже).
 *
 * Структура loop() (подробно — в комментарии над ней):
 *   1. beforeMode()  — общие операции до режима: датчики, кнопки, тайм-ауты, выбор режима;
 *   2. serveXxx()    — обслуживание текущего режима: его кнопки и его экран;
 *   3. afterMode()   — общие операции после режима: автоматика, ручные режимы, реле.
 *
 * Документы: chicken-coop-algorithm.md (режимы, кнопки, экраны), chicken-coop-netlist.md
 * (подключение). Номера пунктов в комментариях — пункты алгоритма.
 *
 * Подключение:
 *   I²C SDA — D2 (GPIO4), SCL — D1 (GPIO5); LCD (0x27, запасной 0x3F) и PCF8575 (0x20) —
 *   на стороне 5 В через модуль BSS138.
 *   DS3231 (0x68) и BH1750 (0x23, запасной 0x5C) — на стороне 3,3 В.
 *   DHT22 DATA — D5 (GPIO14), подтяжка R13 к 3,3 В.
 *   Кнопки — PCF8575: P04 MODE, P05 SET, P06 UP, P07 DOWN (нажата = 0).
 *
 * Без подключённых кнопок их можно нажимать из Serial Monitor (115200, «Новая строка»):
 *   m — MODE, s — SET, S — удержание SET 2 с, u — UP, d — DOWN.
 *
 * Библиотеки (Arduino IDE → Library Manager):
 *   - "LiquidCrystal I2C" (Frank de Brabander)
 *   - "DHT sensor library" (Adafruit) + "Adafruit Unified Sensor"
 * EEPROM.h входит в пакет платы esp8266.
 */

#include <Wire.h>
#include <EEPROM.h>
#include <stddef.h>
#include <LiquidCrystal_I2C.h>
#include <DHT.h>

// =====================================================================================
// Константы
// =====================================================================================

// ---------- Выводы и адреса ----------

const uint8_t PIN_SDA = 4;   // D2
const uint8_t PIN_SCL = 5;   // D1
const uint8_t PIN_DHT = 14;  // D5

const uint8_t LCD_ADDR_MAIN    = 0x27;  // PCF8574T, A0–A2 не запаяны
const uint8_t LCD_ADDR_ALT     = 0x3F;  // PCF8574AT
const uint8_t PCF8575_ADDR     = 0x20;  // реле и кнопки
const uint8_t DS3231_ADDR      = 0x68;  // часы
const uint8_t BH1750_ADDR_MAIN = 0x23;  // ADDR = GND (J4.5, netlist)
const uint8_t BH1750_ADDR_ALT  = 0x5C;  // ADDR = VCC

// false — в PCF8575 всегда пишется «все выкл.», что бы ни решила автоматика или ручное
// управление: на экране всё видно, но реле не щёлкают (режим отладки без нагрузок).
const bool RELAYS_ENABLED = true;

// ---------- Периоды (п. 1.1) ----------

const uint32_t BUTTON_PERIOD_MS  = 25;
const uint32_t DHT_PERIOD_MS     = 2500;
const uint32_t RTC_PERIOD_MS     = 500;   // чтение DS3231 — чтобы секунды на экране не пропускались
const uint32_t BH1750_PERIOD_MS  = 1000;
const uint32_t DISPLAY_PERIOD_MS = 500;   // перерисовка и фаза мигания
const uint32_t RELAY_PERIOD_MS   = 1000;  // повтор записи реле, даже если ничего не менялось (п. 9)

// ---------- Кнопки и тайм-ауты (п. 2, 4.4) ----------

const uint32_t REPEAT_DELAY_MS      = 600;   // UP/DOWN: автоповтор после удержания 0,6 с
const uint32_t REPEAT_SLOW_MS       = 200;   //   5 раз/с
const uint32_t REPEAT_FAST_AFTER_MS = 3000;  //   после 3 с —
const uint32_t REPEAT_FAST_MS       = 50;    //   20 раз/с
const uint32_t LONG_PRESS_MS        = 2000;  // удержание SET — все нагрузки в авто
const uint32_t MENU_TIMEOUT_MS      = 30000;            // режимы 2–6 → режим 1
const uint32_t BACKLIGHT_TIMEOUT_MS = 2UL * 60 * 1000;  // подсветка гаснет
const uint32_t SELECT_TIMEOUT_MS    = 10000;            // выбор нагрузки снимается сам
const uint32_t MANUAL_LIMIT_MS      = 60UL * 60 * 1000; // ручной режим вентилятора и обогрева
const uint32_t MESSAGE_MS           = 1000;             // SAVED / CANCEL / ERR

const uint32_t LIGHT_PAGE_MS = 2000;  // режимы 5, 6: смена экранов в просмотре (п. 8.5)

// ---------- Автоматика (п. 4, 8, 9) ----------

const uint32_t FAN_MIN_TIME_MS    = 2UL * 60 * 1000;   // вентилятор: мин. работа и пауза
const uint32_t HEAT_MIN_PAUSE_MS  = 1UL * 60 * 1000;   // обогрев: мин. пауза
const uint32_t FAN_FAIL_PERIOD_MS = 30UL * 60 * 1000;  // нет DHT22: вентилятор 5 мин
const uint32_t FAN_FAIL_RUN_MS    = 5UL * 60 * 1000;   //   каждые 30 мин
const uint32_t DARK_DELAY_MS      = 3UL * 60 * 1000;   // «темно» / «светло» — непрерывно 3 мин
const uint32_t LIGHT_OFF_DELAY_MS = 5UL * 60 * 1000;   // окно 'S': ≥ L_dark 5 мин — свет гаснет

// После стольких неудачных чтений подряд датчик считается отказавшим (п. 9).
const uint8_t DHT_FAIL_LIMIT    = 4;  // ~10 с
const uint8_t BH1750_FAIL_LIMIT = 3;

// ---------- Пределы настроек (п. 5, 6, 8.5) ----------

const int HUM_ON_MIN  = 40;
const int HUM_ON_MAX  = 95;
const int HUM_OFF_MIN = 30;
const int HUM_GAP     = 5;    // ΔH

const int TEMP_ON_MIN  = -100;  // десятые °C
const int TEMP_ON_MAX  = 250;
const int TEMP_OFF_MAX = 300;
const int TEMP_STEP    = 5;
const int TEMP_GAP     = 10;    // ΔT

const int DARK_LUX_MIN = 1;
const int DARK_LUX_MAX = 200;

// ---------- Хранение настроек ----------

const uint32_t SETTINGS_MAGIC = 0xC0C05E73;  // поменять, если меняется структура Settings

// Символ «°» в знакогенераторе A00 HD44780.
const char DEGREE = (char)0xDF;

// =====================================================================================
// Типы
// =====================================================================================

// Режимы меню (п. 2). MODE переключает их по кругу.
enum Mode : uint8_t {
  MODE_MAIN = 1,     // основной экран
  MODE_HUMIDITY,     // пороги влажности
  MODE_TEMPERATURE,  // пороги температуры
  MODE_CLOCK,        // текущее время
  MODE_LIGHT1,       // линия освещения 1
  MODE_LIGHT2,       // линия освещения 2
};

enum Button : uint8_t { BTN_NONE, BTN_MODE, BTN_SET, BTN_UP, BTN_DOWN, BTN_COUNT };

enum EventType : uint8_t {
  EV_PRESS,   // короткое нажатие (у SET — по отпусканию, чтобы отличить от удержания)
  EV_REPEAT,  // автоповтор UP/DOWN
  EV_LONG,    // удержание SET 2 с
};

struct ButtonEvent {
  Button btn;
  EventType type;
};

const ButtonEvent NO_EVENT = {BTN_NONE, EV_PRESS};

// Нагрузки — в порядке битов PCF8575 P00–P03 и надписей на основном экране.
enum Load : uint8_t { LOAD_FAN, LOAD_HEAT, LOAD_L1, LOAD_L2, LOAD_COUNT };
const int8_t NO_LOAD = -1;
const char *const LOAD_NAMES[LOAD_COUNT] = {"FAN", "HT", "L1", "L2"};

// Режим нагрузки (п. 4.4) — не путать с режимом меню.
enum LoadMode : uint8_t { LM_AUTO, LM_ON, LM_OFF };

// Настройки (п. 5–8). Температура — в десятых долях градуса, время — минуты от полуночи.
enum LightSource : uint8_t { SRC_OFF, SRC_TIMER, SRC_SENSOR };

struct LightWindow {
  LightSource source;
  uint16_t start;
  uint16_t stop;
};

struct LightLine {
  LightWindow window[2];
  uint16_t darkLux;
};

struct Settings {
  uint8_t humOn;    // %
  uint8_t humOff;   // %
  int16_t tempOn;   // десятые °C
  int16_t tempOff;  // десятые °C
  LightLine light[2];
};

// Значения по умолчанию (п. 5, 6, 8.5).
const Settings DEFAULT_SETTINGS = {
  75, 65,
  80, 120,
  {
    {{{SRC_SENSOR, 5 * 60, 8 * 60}, {SRC_SENSOR, 16 * 60, 21 * 60}}, 10},
    {{{SRC_SENSOR, 5 * 60, 8 * 60}, {SRC_SENSOR, 16 * 60, 21 * 60}}, 5},
  },
};

// Запись во flash: настройки + контрольная сумма (п. 1).
struct StoredSettings {
  uint32_t magic;
  Settings data;
  uint32_t crc;
};

// Медиана трёх последних корректных показаний DHT22 (п. 1.1).
struct Median3 {
  float v[3];
  uint8_t count = 0;  // сколько значений накоплено (до 3)
  uint8_t next = 0;   // куда писать следующее

  void add(float x) {
    v[next] = x;
    next = (next + 1) % 3;
    if (count < 3) count++;
  }

  float get() const {
    if (count == 1) return v[0];
    if (count == 2) return (v[0] + v[1]) / 2;
    float a = v[0], b = v[1], c = v[2];
    return max(min(a, b), min(max(a, b), c));
  }
};

// Время, прочитанное из DS3231. Дата в этой версии не нужна (п. 7).
struct ClockTime {
  uint8_t hour, minute, second;
};

// Состояние одной кнопки для антидребезга, автоповтора и удержания.
struct ButtonState {
  bool pressed = false;     // устойчивое состояние после антидребезга
  bool lastSample = false;  // предыдущий опрос
  bool swallowed = false;   // нажатие только включило подсветку — до отпускания не считается
  bool longSent = false;
  uint32_t pressedAt = 0;
  uint32_t lastRepeat = 0;
};

// «Темно» / «светло» для одной линии света (п. 8.2, 9).
struct Darkness {
  bool below = false;       // сейчас освещённость < L_dark
  uint32_t belowSince = 0;
  bool above = false;       // сейчас освещённость > 2 × L_dark
  uint32_t aboveSince = 0;
  bool notBelow = false;    // сейчас освещённость ≥ L_dark
  uint32_t notBelowSince = 0;
  bool dark = false;        // < L_dark непрерывно 3 мин
  bool light = false;       // ≥ L_dark непрерывно 5 мин — окно 'S' гасит свет
  bool night = false;       // без часов: темно 3 мин → true, светло 3 мин → false
};

// =====================================================================================
// Глобальное состояние
// =====================================================================================

LiquidCrystal_I2C *lcd = nullptr;
DHT dht(PIN_DHT, DHT22);

// ---------- Режим и экран ----------

Mode mode = MODE_MAIN;
uint32_t modeEnteredAt = 0;
uint32_t lastActivity = 0;   // последнее нажатие любой кнопки
bool backlightOn = true;
bool redraw = true;          // экран пора перерисовать
bool blinkOn = true;         // фаза мигания: true — мигающий элемент виден
uint32_t blinkAt = 0;        // когда фаза мигания менялась в последний раз

const char *message = nullptr;  // SAVED / CANCEL / ERR поверх экрана режима
uint32_t messageAt = 0;

// ---------- Редактирование (режимы 2–6) ----------

const int8_t ITEM_END = 100;         // элементов больше нет — сохранять
const int8_t LIGHT_ITEM_DARK = 10;   // режимы 5, 6: элементы 0–9 — окна, 10 — порог

bool editing = false;
int8_t editItem = 0;      // мигающий элемент
Settings draft;           // редактируемая копия настроек
uint8_t editHour = 0;     // режим 4: редактируемое время
uint8_t editMinute = 0;

// ---------- Настройки ----------

Settings settings = DEFAULT_SETTINGS;

// ---------- Датчики ----------

Median3 tempMedian;
Median3 humMedian;
uint8_t dhtFailCount = 0;

ClockTime clockNow;
bool clockOk = false;    // время прочитано и похоже на правду
bool clockLost = false;  // флаг OSF: генератор останавливался, время недостоверно (п. 9)

uint8_t bhAddr = BH1750_ADDR_MAIN;
bool bhNeedsStart = true;  // BH1750 надо (снова) включить и запустить измерение
uint8_t bhFailCount = 0;
bool luxValid = false;     // есть свежее корректное показание
float lux = 0;

Darkness darkness[2];

// ---------- Кнопки ----------

ButtonState buttons[BTN_COUNT];                    // индекс — Button, [0] не используется
const uint8_t BUTTON_BIT[BTN_COUNT] = {0, 4, 5, 6, 7};  // бит младшего байта PCF8575

const uint8_t EVENT_QUEUE_SIZE = 8;
ButtonEvent eventQueue[EVENT_QUEUE_SIZE];
uint8_t queueHead = 0;
uint8_t queueTail = 0;

// ---------- Нагрузки ----------

LoadMode loadMode[LOAD_COUNT] = {LM_AUTO, LM_AUTO, LM_AUTO, LM_AUTO};
bool autoState[LOAD_COUNT] = {false, false, false, false};  // решение автоматики
uint32_t manualSince[LOAD_COUNT] = {0, 0, 0, 0};
int8_t selectedLoad = NO_LOAD;   // режим 1: нагрузка, выбранная SET
uint32_t selectedAt = 0;

bool lightLatched[2][2];  // [линия][окно]: окно затребовало свет и держит (п. 8.1)

// =====================================================================================
// setup / loop
// =====================================================================================

void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println("Chicken coop controller — stage 3 (full program)");

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);  // 100 кГц: шина идёт через преобразователь уровней

  writeRelayBits(0x0F);  // при старте все реле выключены (п. 1)
  i2cScan();
  if (!i2cPresent(PCF8575_ADDR)) {
    Serial.printf("WARNING: PCF8575 not found at 0x%02X - buttons and relays will not work\n",
                  PCF8575_ADDR);
  }
  initLcd();
  loadSettings();
  initBh1750();

  dht.begin();
  // Первое корректное показание DHT22 — через ~2 с после подачи питания.
  delay(2000);
  readDht();
  readRtc();
  logStatus();

  lcd->clear();
  lastActivity = millis();
  setMode(MODE_MAIN);
}

// Каждый проход loop() — три макро-шага:
//
//   1. beforeMode()  общие для всех режимов операции до режима:
//                      - опрос датчиков;
//                      - опрос кнопок, первое событие из очереди;
//                      - тайм-ауты (возврат в режим 1, подсветка);
//                      - MODE — выбор следующего режима;
//                    возвращает событие кнопки, которое осталось режиму (или BTN_NONE).
//   2. serveXxx()    обслуживание текущего режима — каждый устроен одинаково:
//                      - xxxButtons(ev) — что делают кнопки в этом режиме;
//                      - xxxDraw()      — экран этого режима (если пора перерисовать).
//   3. afterMode()   общие операции после режима:
//                      - решения автоматики;
//                      - окончание ручных режимов;
//                      - запись реле.
void loop() {
  uint32_t now = millis();

  ButtonEvent ev = beforeMode(now);

  switch (mode) {
    case MODE_MAIN:        serveMain(ev, now);        break;
    case MODE_HUMIDITY:    serveHumidity(ev, now);    break;
    case MODE_TEMPERATURE: serveTemperature(ev, now); break;
    case MODE_CLOCK:       serveClock(ev, now);       break;
    case MODE_LIGHT1:      serveLight(0, ev, now);    break;
    case MODE_LIGHT2:      serveLight(1, ev, now);    break;
  }

  afterMode(now);
}

// =====================================================================================
// 1. Общие операции до режима
// =====================================================================================

ButtonEvent beforeMode(uint32_t now) {
  readSensors(now);
  pollButtons(now);
  pollSerialButtons(now);

  ButtonEvent ev = popEvent();
  if (ev.btn != BTN_NONE) {
    redraw = true;
    message = nullptr;  // любое нажатие убирает SAVED / CANCEL / ERR
    resetBlink(now);    // элемент, который сейчас меняют, должен быть виден
  }

  checkTimeouts(now);
  ev = selectMode(ev);
  updateBlink(now);
  return ev;
}

void readSensors(uint32_t now) {
  static uint32_t lastDht = 0;
  static uint32_t lastRtc = 0;
  static uint32_t lastBh = 0;

  if (now - lastRtc >= RTC_PERIOD_MS) {
    lastRtc = now;
    readRtc();
  }
  if (now - lastBh >= BH1750_PERIOD_MS) {
    lastBh = now;
    readBh1750();
  }
  if (now - lastDht >= DHT_PERIOD_MS) {
    lastDht = now;
    readDht();
    logStatus();
  }
}

void checkTimeouts(uint32_t now) {
  // 30 с без нажатий в режимах 2–6 — в режим 1, несохранённые изменения отбрасываются.
  if (mode != MODE_MAIN && now - lastActivity >= MENU_TIMEOUT_MS) {
    setMode(MODE_MAIN);
  }
  // 2 мин без нажатий — подсветка гаснет.
  if (backlightOn && now - lastActivity >= BACKLIGHT_TIMEOUT_MS) {
    lcd->noBacklight();
    backlightOn = false;
  }
}

// MODE — следующий режим (6 → 1). Два случая MODE остаются самому режиму (п. 2):
// при редактировании это отмена, а в режиме 1 с выбранной нагрузкой — снятие выбора.
ButtonEvent selectMode(ButtonEvent ev) {
  if (ev.btn != BTN_MODE) return ev;
  if (editing || selectedLoad != NO_LOAD) return ev;

  setMode(mode == MODE_LIGHT2 ? MODE_MAIN : Mode(mode + 1));
  return NO_EVENT;
}

void setMode(Mode m) {
  mode = m;
  editing = false;
  message = nullptr;
  modeEnteredAt = millis();
  resetBlink(modeEnteredAt);
  redraw = true;
  Serial.printf("Mode %u\n", m);
}

// Фаза мигания меняется раз в 0,5 с — заодно это и плановая перерисовка экрана.
void updateBlink(uint32_t now) {
  if (now - blinkAt >= DISPLAY_PERIOD_MS) {
    blinkAt = now;
    blinkOn = !blinkOn;
    redraw = true;
  }
}

void resetBlink(uint32_t now) {
  blinkOn = true;
  blinkAt = now;
}

// =====================================================================================
// 2. Режимы
// =====================================================================================

// ---------- Режим 1 — основной экран (п. 3.1, 4) ----------

void serveMain(ButtonEvent ev, uint32_t now) {
  mainButtons(ev, now);
  mainSelectionTimeout(now);
  if (redraw) {
    mainDraw();
    redraw = false;
  }
}

// SET выбирает нагрузку, UP/DOWN меняют её режим, удержание SET — всё в авто (п. 4.4).
void mainButtons(ButtonEvent ev, uint32_t now) {
  if (ev.btn == BTN_NONE) return;
  selectedAt = now;

  switch (ev.btn) {
    case BTN_MODE:
      // Сюда MODE попадает только при выбранной нагрузке: сначала снимаем выбор.
      selectedLoad = NO_LOAD;
      break;

    case BTN_SET:
      if (ev.type == EV_LONG) {
        allLoadsAuto();
        selectedLoad = NO_LOAD;
      } else {
        // FAN → HT → L1 → L2 → выбор снят
        selectedLoad = (selectedLoad + 1 == LOAD_COUNT) ? NO_LOAD : selectedLoad + 1;
      }
      break;

    case BTN_UP:
    case BTN_DOWN:
      // Без автоповтора: режим нагрузки меняется на один шаг за нажатие.
      if (ev.type != EV_PRESS || selectedLoad == NO_LOAD) break;
      setLoadMode(selectedLoad, nextLoadMode(loadMode[selectedLoad], ev.btn == BTN_UP), now);
      break;

    default:
      break;
  }
}

// Выбор снимается сам через 10 с без нажатий; режим нагрузки при этом остаётся.
void mainSelectionTimeout(uint32_t now) {
  if (selectedLoad != NO_LOAD && now - selectedAt >= SELECT_TIMEOUT_MS) {
    selectedLoad = NO_LOAD;
    redraw = true;
  }
}

void mainDraw() {
  mainDrawLine1();
  mainDrawLine2();
}

// Строка 1: "12:34  23.5° 65%". Температура — 5 позиций со знаком (" 23.5", "-12.3"),
// влажность — 2 цифры (100 % показываем как 99, чтобы строка не вылезала за 16 символов).
// Двоеточие мигает раз в секунду. Часы не отвечают — мигает "--:--"; время недостоверно
// (OSF) — мигает само время.
void mainDrawLine1() {
  char buf[17];
  char timeStr[6];
  if (!clockOk) {
    snprintf(timeStr, sizeof(timeStr), "--:--");
  } else {
    char colon = (clockValid() && !blinkOn) ? ' ' : ':';
    snprintf(timeStr, sizeof(timeStr), "%02u%c%02u", clockNow.hour, colon, clockNow.minute);
  }
  if (!clockValid() && !blinkOn) snprintf(timeStr, sizeof(timeStr), "     ");

  if (dhtValid()) {
    int h = (int)lround(humMedian.get());
    if (h > 99) h = 99;
    snprintf(buf, sizeof(buf), "%s %5.1f%c %2d%%", timeStr, tempMedian.get(), DEGREE, h);
  } else {
    snprintf(buf, sizeof(buf), "%s  --.-%c --%%", timeStr, DEGREE);
  }
  printRow(0, buf);
}

// Строка 2: "FAN* HT- L1# L2_". Выбранная нагрузка мигает — название вместе с символом.
void mainDrawLine2() {
  char buf[17];
  uint8_t pos = 0;

  for (uint8_t i = 0; i < LOAD_COUNT; i++) {
    if (i > 0) buf[pos++] = ' ';
    bool hidden = (i == selectedLoad && !blinkOn);
    for (const char *p = LOAD_NAMES[i]; *p; p++) buf[pos++] = hidden ? ' ' : *p;
    buf[pos++] = hidden ? ' ' : loadSymbol(Load(i));
  }
  buf[pos] = '\0';
  printRow(1, buf);
}

// '*' / '-' — вкл./выкл. автоматикой, '#' / '_' — вручную, 'E' — нет данных датчика (п. 3.1).
char loadSymbol(Load load) {
  switch (loadMode[load]) {
    case LM_ON:  return '#';
    case LM_OFF: return '_';
    default:     break;
  }
  if ((load == LOAD_FAN || load == LOAD_HEAT) && !dhtValid()) return 'E';
  if ((load == LOAD_L1 || load == LOAD_L2) && bhFailed() &&
      lineHasSensor(settings.light[load - LOAD_L1])) return 'E';
  return autoState[load] ? '*' : '-';
}

// ---------- Режим 2 — пороги влажности (п. 5) ----------

void serveHumidity(ButtonEvent ev, uint32_t now) {
  editButtons(ev, now);
  if (redraw) {
    if (!drawMessage(now)) humidityDraw();
    redraw = false;
  }
}

// "ON>75%  OFF<65%": H_on — позиции 3–4, H_off — 12–13.
void humidityDraw() {
  const Settings &s = editing ? draft : settings;
  char buf[17];
  snprintf(buf, sizeof(buf), "ON>%2u%%  OFF<%2u%%", s.humOn, s.humOff);
  if (editing) blinkField(buf, editItem == 0 ? 3 : 12, 2);
  printRow(0, "2 HUMIDITY");
  printRow(1, buf);
}

// ---------- Режим 3 — пороги температуры (п. 6) ----------

void serveTemperature(ButtonEvent ev, uint32_t now) {
  editButtons(ev, now);
  if (redraw) {
    if (!drawMessage(now)) temperatureDraw();
    redraw = false;
  }
}

// "ON  8.0 OFF 12.0" — по 5 позиций на число, иначе "-10.0" не помещается в 16 символов.
// T_on — позиции 2–6, T_off — 11–15.
void temperatureDraw() {
  const Settings &s = editing ? draft : settings;
  char buf[17];
  snprintf(buf, sizeof(buf), "ON%5.1f OFF%5.1f", s.tempOn / 10.0, s.tempOff / 10.0);
  if (editing) blinkField(buf, editItem == 0 ? 2 : 11, 5);
  printRow(0, "3 TEMPERATURE");
  printRow(1, buf);
}

// ---------- Режим 4 — текущее время (п. 7) ----------

void serveClock(ButtonEvent ev, uint32_t now) {
  editButtons(ev, now);
  if (redraw) {
    if (!drawMessage(now)) clockDraw();
    redraw = false;
  }
}

// Просмотр: "12:34:56" (нет часов — мигает "--:--", время недостоверно — мигает само время).
// Редактирование: "12:34", мигают часы или минуты.
void clockDraw() {
  char buf[17];
  printRow(0, "4 CLOCK");
  if (editing) {
    snprintf(buf, sizeof(buf), "%02u:%02u", editHour, editMinute);
    blinkField(buf, editItem == 0 ? 0 : 3, 2);
    printRow(1, buf);
  } else if (!clockOk) {
    printRow(1, blinkOn ? "--:--" : "");
  } else {
    snprintf(buf, sizeof(buf), "%02u:%02u:%02u", clockNow.hour, clockNow.minute, clockNow.second);
    printRow(1, (clockLost && !blinkOn) ? "" : buf);
  }
}

// ---------- Режимы 5 и 6 — линии освещения 1 и 2 (п. 8) ----------

void serveLight(uint8_t line, ButtonEvent ev, uint32_t now) {
  editButtons(ev, now);
  if (redraw) {
    if (!drawMessage(now)) lightDraw(line, now);
    redraw = false;
  }
}

// Окна и порог на 16×2 сразу не помещаются — в просмотре экраны чередуются каждые 2 с,
// при редактировании показывается экран мигающего элемента (п. 8.5).
void lightDraw(uint8_t line, uint32_t now) {
  // Позиции полей в "1:S 05:00-08:00": источник, часы и минуты начала, часы и минуты конца.
  static const uint8_t FIELD_POS[5] = {2, 4, 7, 10, 13};

  const LightLine &l = (editing ? draft : settings).light[line];
  bool windowsPage = editing ? editItem < LIGHT_ITEM_DARK
                             : ((now - modeEnteredAt) / LIGHT_PAGE_MS) % 2 == 1;
  char buf[17];

  if (windowsPage) {
    for (uint8_t w = 0; w < 2; w++) {
      formatWindow(buf, w, l.window[w]);
      if (editing && editItem / 5 == w) {
        uint8_t k = editItem % 5;
        blinkField(buf, FIELD_POS[k], k == 0 ? 1 : 2);
      }
      printRow(w, buf);
    }
  } else {
    snprintf(buf, sizeof(buf), "%u LIGHT%u", line + 5, line + 1);
    printRow(0, buf);
    int len = snprintf(buf, sizeof(buf), "DARK<%ulx", l.darkLux);
    if (editing) blinkField(buf, 5, len - 7);  // цифры между "DARK<" и "lx"
    printRow(1, buf);
  }
}

// "1:S 05:00-08:00"; неиспользуемое окно — "1:-".
void formatWindow(char *buf, uint8_t index, const LightWindow &w) {
  static const char SOURCE_CHAR[] = {'-', 'T', 'S'};
  if (w.source == SRC_OFF) {
    snprintf(buf, 17, "%u:-", index + 1);
    return;
  }
  snprintf(buf, 17, "%u:%c %02u:%02u-%02u:%02u", index + 1, SOURCE_CHAR[w.source],
           w.start / 60, w.start % 60, w.stop / 60, w.stop % 60);
}

// ---------- Режимы 2–6: общее для экранов ----------

// Мигающий элемент: в «тёмной» фазе его символы заменяются пробелами.
void blinkField(char *buf, uint8_t pos, uint8_t len) {
  if (blinkOn) return;
  for (uint8_t i = 0; i < len && buf[pos + i]; i++) buf[pos + i] = ' ';
}

void modeTitle(char *buf) {
  switch (mode) {
    case MODE_HUMIDITY:    snprintf(buf, 17, "2 HUMIDITY");    break;
    case MODE_TEMPERATURE: snprintf(buf, 17, "3 TEMPERATURE"); break;
    case MODE_CLOCK:       snprintf(buf, 17, "4 CLOCK");       break;
    case MODE_LIGHT1:
    case MODE_LIGHT2:      snprintf(buf, 17, "%u LIGHT%u", mode, mode - MODE_LIGHT1 + 1); break;
    default:               buf[0] = '\0'; break;
  }
}

void showMessage(const char *text, uint32_t now) {
  message = text;
  messageAt = now;
  redraw = true;
}

// SAVED / CANCEL / ERR на 1 с (п. 2): название режима и сообщение. false — сообщения нет.
bool drawMessage(uint32_t now) {
  if (message == nullptr) return false;
  if (now - messageAt >= MESSAGE_MS) {
    message = nullptr;
    return false;
  }
  char title[17];
  modeTitle(title);
  printRow(0, title);
  printRow(1, message);
  return true;
}

// ---------- Режимы 2–6: кнопки и редактирование (п. 2) ----------

// Просмотр: SET — начать редактирование. Редактирование: SET — следующий элемент
// (на последнем — сохранить), UP/DOWN — изменить мигающий элемент, MODE — отмена.
void editButtons(ButtonEvent ev, uint32_t now) {
  if (ev.btn == BTN_NONE) return;

  if (!editing) {
    if (ev.btn == BTN_SET && ev.type == EV_PRESS) startEdit();
    return;
  }

  switch (ev.btn) {
    case BTN_MODE:
      editing = false;
      modeEnteredAt = now;
      showMessage("CANCEL", now);
      Serial.println("Edit cancelled");
      break;

    case BTN_SET: {
      if (ev.type != EV_PRESS) break;  // удержание SET здесь ничего не делает
      int8_t next = nextItem(editItem);
      if (next == ITEM_END) finishEdit(now);
      else                  enterItem(next);
      break;
    }

    case BTN_UP:
    case BTN_DOWN:
      adjustItem(ev.btn == BTN_UP, ev.type == EV_REPEAT);
      break;

    default:
      break;
  }
}

void startEdit() {
  draft = settings;
  editHour   = clockOk ? clockNow.hour : 0;
  editMinute = clockOk ? clockNow.minute : 0;
  editing = true;
  enterItem(nextItem(-1));
  Serial.println("Edit started");
}

uint8_t editLine() {
  return mode - MODE_LIGHT1;
}

int8_t lastItem() {
  return (mode == MODE_LIGHT1 || mode == MODE_LIGHT2) ? LIGHT_ITEM_DARK : 1;
}

// Режимы 5, 6: времена окна с источником '-' пропускаются; L_dark пропускается, если
// ни одно окно не работает по датчику (п. 8.5).
bool itemUsed(int8_t item) {
  if (mode != MODE_LIGHT1 && mode != MODE_LIGHT2) return true;
  const LightLine &l = draft.light[editLine()];
  if (item == LIGHT_ITEM_DARK) return lineHasSensor(l);
  return item % 5 == 0 || l.window[item / 5].source != SRC_OFF;
}

int8_t nextItem(int8_t from) {
  for (int8_t i = from + 1; i <= lastItem(); i++) {
    if (itemUsed(i)) return i;
  }
  return ITEM_END;
}

// Переход к элементу. Если верхний порог сдвинули так, что старый нижний оказался ближе
// допустимого зазора, нижний сразу показывается уже сдвинутым (п. 5, 6).
void enterItem(int8_t item) {
  editItem = item;
  if (mode == MODE_HUMIDITY && item == 1) {
    draft.humOff = clampInt(draft.humOff, HUM_OFF_MIN, draft.humOn - HUM_GAP);
  }
  if (mode == MODE_TEMPERATURE && item == 1) {
    draft.tempOff = clampInt(draft.tempOff, draft.tempOn + TEMP_GAP, TEMP_OFF_MAX);
  }
}

void adjustItem(bool up, bool repeat) {
  int d = up ? 1 : -1;
  switch (mode) {
    case MODE_HUMIDITY:
      if (editItem == 0) draft.humOn  = clampInt(draft.humOn + d, HUM_ON_MIN, HUM_ON_MAX);
      else               draft.humOff = clampInt(draft.humOff + d, HUM_OFF_MIN, draft.humOn - HUM_GAP);
      break;

    case MODE_TEMPERATURE:
      if (editItem == 0) draft.tempOn  = clampInt(draft.tempOn + d * TEMP_STEP, TEMP_ON_MIN, TEMP_ON_MAX);
      else               draft.tempOff = clampInt(draft.tempOff + d * TEMP_STEP,
                                                  draft.tempOn + TEMP_GAP, TEMP_OFF_MAX);
      break;

    case MODE_CLOCK:
      if (editItem == 0) editHour   = wrapInt(editHour + d, 24);
      else               editMinute = wrapInt(editMinute + d, 60);
      break;

    case MODE_LIGHT1:
    case MODE_LIGHT2:
      adjustLightItem(draft.light[editLine()], up, repeat);
      break;

    default:
      break;
  }
}

void adjustLightItem(LightLine &l, bool up, bool repeat) {
  int d = up ? 1 : -1;
  if (editItem == LIGHT_ITEM_DARK) {
    l.darkLux = stepDarkLux(l.darkLux, up);
    return;
  }
  LightWindow &w = l.window[editItem / 5];
  switch (editItem % 5) {
    case 0:  // источник: '-' → T → S → '-'; без автоповтора, как режим нагрузки
      if (!repeat) w.source = LightSource((w.source + (up ? 1 : 2)) % 3);
      break;
    case 1: w.start = addHours(w.start, d);   break;
    case 2: w.start = addMinutes(w.start, d); break;
    case 3: w.stop  = addHours(w.stop, d);    break;
    case 4: w.stop  = addMinutes(w.stop, d);  break;
  }
}

// L_dark: шаг 1 лк до 20, дальше 5 лк (п. 8.5).
uint16_t stepDarkLux(uint16_t v, bool up) {
  int n = up ? (v < 20 ? v + 1 : v + 5) : (v > 20 ? v - 5 : v - 1);
  return clampInt(n, DARK_LUX_MIN, DARK_LUX_MAX);
}

// SET на последнем элементе: проверить и сохранить.
void finishEdit(uint32_t now) {
  switch (mode) {
    case MODE_CLOCK:
      if (!writeRtcTime(editHour, editMinute)) {
        editing = false;
        showMessage("ERR", now);
        Serial.println("DS3231: write failed");
        return;
      }
      break;

    case MODE_LIGHT1:
    case MODE_LIGHT2: {
      // T_start = T_stop недопустимо: ERR, остаёмся в редактировании этого окна (п. 8.3).
      int8_t bad = badWindow(draft.light[editLine()]);
      if (bad >= 0) {
        showMessage("ERR", now);
        enterItem(bad * 5 + 1);
        return;
      }
      settings = draft;
      saveSettings();
      break;
    }

    default:
      settings = draft;
      saveSettings();
      break;
  }
  editing = false;
  modeEnteredAt = now;
  showMessage("SAVED", now);
}

// Номер окна с T_start = T_stop или -1.
int8_t badWindow(const LightLine &l) {
  for (uint8_t w = 0; w < 2; w++) {
    if (l.window[w].source != SRC_OFF && l.window[w].start == l.window[w].stop) return w;
  }
  return -1;
}

// =====================================================================================
// 3. Общие операции после режима
// =====================================================================================

void afterMode(uint32_t now) {
  updateAutomation(now);
  expireManualModes(now);
  writeRelays(now);
}

void updateAutomation(uint32_t now) {
  updateDarkness(now);
  updateFan(now);
  updateHeat(now);
  updateLights();
}

// Вентилятор по влажности с гистерезисом, мин. работа и пауза 2 мин (п. 4.1).
// Нет DHT22 — 5 мин работы каждые 30 мин (п. 9). До первого показания — выключен (п. 1).
void updateFan(uint32_t now) {
  static bool changed = false;
  static uint32_t changedAt = 0;
  bool want = autoState[LOAD_FAN];

  if (dhtFailed()) {
    want = (now % FAN_FAIL_PERIOD_MS) < FAN_FAIL_RUN_MS;
  } else if (dhtValid()) {
    float h = humMedian.get();
    if (h >= settings.humOn)       want = true;
    else if (h <= settings.humOff) want = false;
    if (want != autoState[LOAD_FAN] && changed && now - changedAt < FAN_MIN_TIME_MS) {
      want = autoState[LOAD_FAN];
    }
  } else {
    want = false;
  }

  if (want != autoState[LOAD_FAN]) {
    changed = true;
    changedAt = now;
    setAuto(LOAD_FAN, want);
  }
}

// Обогрев по температуре с гистерезисом, мин. пауза 1 мин (п. 4.2).
// Нет DHT22 или ещё нет показаний — выключен (п. 1, 9).
void updateHeat(uint32_t now) {
  static bool wasOff = false;
  static uint32_t offAt = 0;
  bool want = autoState[LOAD_HEAT];

  if (dhtValid()) {
    float t = tempMedian.get();
    if (t <= settings.tempOn / 10.0f)       want = true;
    else if (t >= settings.tempOff / 10.0f) want = false;
    if (want && !autoState[LOAD_HEAT] && wasOff && now - offAt < HEAT_MIN_PAUSE_MS) want = false;
  } else {
    want = false;
  }

  if (want != autoState[LOAD_HEAT]) {
    if (!want) {
      wasOff = true;
      offAt = now;
    }
    setAuto(LOAD_HEAT, want);
  }
}

// Освещение (п. 8.1): линия горит, если свет требует хоть одно окно. Окно требует свет,
// если сейчас внутри окна и (таймер или темно). Окно 'T' держит свет до T_stop, окно 'S' —
// до T_stop или пока освещённость не продержится ≥ L_dark 5 мин подряд.
// Нет BH1750 — окна 'S' работают как 'T'. Нет часов — линия с окном 'S' работает только
// по датчику, остальные выключены (п. 9).
void updateLights() {
  uint16_t t = clockNow.hour * 60 + clockNow.minute;

  for (uint8_t line = 0; line < 2; line++) {
    const LightLine &l = settings.light[line];
    bool want = false;

    if (!clockValid()) {
      lightLatched[line][0] = lightLatched[line][1] = false;
      want = lineHasSensor(l) && luxValid && darkness[line].night;
    } else {
      for (uint8_t w = 0; w < 2; w++) {
        const LightWindow &win = l.window[w];
        bool &latched = lightLatched[line][w];
        if (win.source == SRC_OFF || !inWindow(t, win)) {
          latched = false;
          continue;
        }
        if (win.source == SRC_TIMER || bhFailed() || darkness[line].dark) latched = true;
        else if (darkness[line].light) latched = false;  // 'S': светло 5 мин — гасим
        want = want || latched;
      }
    }
    setAuto(Load(LOAD_L1 + line), want);
  }
}

// Внутри окна. T_start > T_stop — окно через полночь (п. 8.3).
bool inWindow(uint16_t t, const LightWindow &w) {
  if (w.start == w.stop) return false;
  if (w.start < w.stop)  return t >= w.start && t < w.stop;
  return t >= w.start || t < w.stop;
}

// «Темно» — < L_dark непрерывно 3 мин (п. 8.2). Для работы без часов ещё и «светло» —
// > 2 × L_dark непрерывно 3 мин (п. 9).
void updateDarkness(uint32_t now) {
  for (uint8_t line = 0; line < 2; line++) {
    Darkness &d = darkness[line];
    if (!luxValid) {
      d.below = d.above = d.notBelow = d.dark = d.light = d.night = false;
      continue;
    }
    uint16_t th = settings.light[line].darkLux;

    bool below = lux < th;
    if (below && !d.below) d.belowSince = now;
    d.below = below;

    bool notBelow = !below;
    if (notBelow && !d.notBelow) d.notBelowSince = now;
    d.notBelow = notBelow;
    d.light = d.notBelow && now - d.notBelowSince >= LIGHT_OFF_DELAY_MS;

    bool above = lux > 2.0f * th;
    if (above && !d.above) d.aboveSince = now;
    d.above = above;

    d.dark = d.below && now - d.belowSince >= DARK_DELAY_MS;
    if (d.dark) d.night = true;
    if (d.above && now - d.aboveSince >= DARK_DELAY_MS) d.night = false;
  }
}

void setAuto(Load load, bool on) {
  if (autoState[load] == on) return;
  autoState[load] = on;
  redraw = true;
  Serial.printf("Auto %s -> %s\n", LOAD_NAMES[load], on ? "on" : "off");
}

// Ручной режим заканчивается сам (п. 4.4): вентилятор и обогрев — через 60 мин,
// линии света — на ближайшей границе любого из двух окон этой линии. Без часов граница
// не определяется — ручной режим света держится до SET 2 с или перезагрузки.
void expireManualModes(uint32_t now) {
  const Load timed[] = {LOAD_FAN, LOAD_HEAT};
  for (Load load : timed) {
    if (loadMode[load] != LM_AUTO && now - manualSince[load] >= MANUAL_LIMIT_MS) {
      setLoadMode(load, LM_AUTO, now);
      redraw = true;
    }
  }

  static int16_t lastMinute = -1;
  if (!clockValid()) {
    lastMinute = -1;
    return;
  }
  int16_t t = clockNow.hour * 60 + clockNow.minute;
  if (t == lastMinute) return;
  bool firstTick = (lastMinute < 0);
  lastMinute = t;
  if (firstTick) return;

  for (uint8_t line = 0; line < 2; line++) {
    Load load = Load(LOAD_L1 + line);
    if (loadMode[load] != LM_AUTO && isWindowBoundary(settings.light[line], t)) {
      setLoadMode(load, LM_AUTO, now);
      redraw = true;
    }
  }
}

bool isWindowBoundary(const LightLine &l, uint16_t t) {
  for (uint8_t w = 0; w < 2; w++) {
    const LightWindow &win = l.window[w];
    if (win.source != SRC_OFF && (win.start == t || win.stop == t)) return true;
  }
  return false;
}

// Пишем, когда состояние изменилось, и повторяем раз в секунду — на случай, если
// расширитель перезапустился или запись не прошла (п. 9).
void writeRelays(uint32_t now) {
  static uint8_t lastBits = 0xFF;
  static uint32_t lastWrite = 0;

  uint8_t bits = 0x0F;  // 1 = выкл.
  if (RELAYS_ENABLED) {
    for (uint8_t i = 0; i < LOAD_COUNT; i++) {
      if (relayOn(Load(i))) bits &= ~(1 << i);
    }
  }

  if (bits == lastBits && now - lastWrite < RELAY_PERIOD_MS) return;
  lastBits = bits;
  lastWrite = now;
  writeRelayBits(bits);
}

// =====================================================================================
// Нагрузки
// =====================================================================================

bool relayOn(Load load) {
  switch (loadMode[load]) {
    case LM_ON:  return true;
    case LM_OFF: return false;
    default:     return autoState[load];
  }
}

// UP: авто → вкл → выкл → авто; DOWN — в обратном порядке.
LoadMode nextLoadMode(LoadMode m, bool up) {
  return LoadMode(up ? (m + 1) % 3 : (m + 2) % 3);
}

void setLoadMode(uint8_t load, LoadMode m, uint32_t now) {
  static const char *const NAMES[] = {"auto", "on", "off"};
  loadMode[load] = m;
  manualSince[load] = now;
  Serial.printf("Load %s -> %s\n", LOAD_NAMES[load], NAMES[m]);
}

void allLoadsAuto() {
  for (uint8_t i = 0; i < LOAD_COUNT; i++) loadMode[i] = LM_AUTO;
  Serial.println("All loads -> auto");
}

bool lineHasSensor(const LightLine &l) {
  return l.window[0].source == SRC_SENSOR || l.window[1].source == SRC_SENSOR;
}

// =====================================================================================
// Кнопки
// =====================================================================================

// Опрос раз в 25 мс. Антидребезг — два одинаковых опроса подряд.
void pollButtons(uint32_t now) {
  static uint32_t lastPoll = 0;
  if (now - lastPoll < BUTTON_PERIOD_MS) return;
  lastPoll = now;

  static bool pcfFailed = false;
  uint8_t low;
  if (!readPcfLow(low)) {
    low = 0xFF;  // расширитель не отвечает — считаем, что ничего не нажато
    if (!pcfFailed) Serial.printf("PCF8575 (0x%02X): no answer, buttons disabled\n", PCF8575_ADDR);
    pcfFailed = true;
  } else if (pcfFailed) {
    Serial.println("PCF8575: answering again");
    pcfFailed = false;
  }

  for (uint8_t b = BTN_MODE; b <= BTN_DOWN; b++) {
    bool sample = !(low & (1 << BUTTON_BIT[b]));
    ButtonState &s = buttons[b];
    bool stable = (sample == s.lastSample);
    s.lastSample = sample;
    if (!stable) continue;

    if (sample && !s.pressed)      onButtonPress(Button(b), s, now);
    else if (!sample && s.pressed) onButtonRelease(Button(b), s);
    else if (sample)               onButtonHold(Button(b), s, now);
  }
}

void onButtonPress(Button b, ButtonState &s, uint32_t now) {
  s.pressed = true;
  s.pressedAt = now;
  s.lastRepeat = now;
  s.longSent = false;
  lastActivity = now;

  // Первое нажатие при погашенной подсветке только включает её (п. 2).
  s.swallowed = wakeBacklight();
  if (s.swallowed) return;

  if (b != BTN_SET) pushEvent(b, EV_PRESS);  // SET — по отпусканию, см. onButtonRelease
}

void onButtonRelease(Button b, ButtonState &s) {
  s.pressed = false;
  if (s.swallowed) return;
  if (b == BTN_SET && !s.longSent) pushEvent(BTN_SET, EV_PRESS);
}

void onButtonHold(Button b, ButtonState &s, uint32_t now) {
  if (s.swallowed) return;
  lastActivity = now;  // пока кнопку держат, тайм-ауты не срабатывают
  uint32_t held = now - s.pressedAt;

  if (b == BTN_SET && !s.longSent && held >= LONG_PRESS_MS) {
    s.longSent = true;
    pushEvent(BTN_SET, EV_LONG);
  }

  if ((b == BTN_UP || b == BTN_DOWN) && held >= REPEAT_DELAY_MS) {
    uint32_t period = held >= REPEAT_FAST_AFTER_MS ? REPEAT_FAST_MS : REPEAT_SLOW_MS;
    if (now - s.lastRepeat >= period) {
      s.lastRepeat = now;
      pushEvent(b, EV_REPEAT);
    }
  }
}

// Нажатия из Serial Monitor — для проверки без подключённых кнопок.
void pollSerialButtons(uint32_t now) {
  while (Serial.available()) {
    char c = Serial.read();
    Button b = BTN_NONE;
    EventType type = EV_PRESS;
    switch (c) {
      case 'm': b = BTN_MODE; break;
      case 's': b = BTN_SET;  break;
      case 'S': b = BTN_SET;  type = EV_LONG; break;
      case 'u': b = BTN_UP;   break;
      case 'd': b = BTN_DOWN; break;
      default:  continue;
    }
    lastActivity = now;
    wakeBacklight();
    pushEvent(b, type);
  }
}

bool wakeBacklight() {
  if (backlightOn) return false;
  lcd->backlight();
  backlightOn = true;
  return true;
}

void pushEvent(Button b, EventType type) {
  uint8_t next = (queueTail + 1) % EVENT_QUEUE_SIZE;
  if (next == queueHead) return;  // очередь полна — нажатие теряется
  eventQueue[queueTail] = {b, type};
  queueTail = next;
}

ButtonEvent popEvent() {
  if (queueHead == queueTail) return NO_EVENT;
  ButtonEvent ev = eventQueue[queueHead];
  queueHead = (queueHead + 1) % EVENT_QUEUE_SIZE;
  return ev;
}

// =====================================================================================
// DHT22
// =====================================================================================

// Есть показания и датчик не отказал.
bool dhtValid() {
  return tempMedian.count > 0 && !dhtFailed();
}

bool dhtFailed() {
  return dhtFailCount >= DHT_FAIL_LIMIT;
}

void readDht() {
  float h = dht.readHumidity();
  float t = dht.readTemperature();

  // Отбрасываем ошибки чтения и физически невозможные значения.
  if (isnan(h) || isnan(t) || t < -40 || t > 80 || h < 0 || h > 100) {
    if (dhtFailCount < 255) dhtFailCount++;
    Serial.printf("DHT22: read error (%u in a row)\n", dhtFailCount);
    return;
  }

  dhtFailCount = 0;
  tempMedian.add(t);
  humMedian.add(h);
  Serial.printf("DHT22: %.1f C, %.1f %%  -> median %.1f C, %.1f %%\n",
                t, h, tempMedian.get(), humMedian.get());
}

// =====================================================================================
// BH1750
// =====================================================================================

bool bhFailed() {
  return bhFailCount >= BH1750_FAIL_LIMIT;
}

void initBh1750() {
  if (!i2cPresent(BH1750_ADDR_MAIN) && i2cPresent(BH1750_ADDR_ALT)) bhAddr = BH1750_ADDR_ALT;
  Serial.printf("BH1750 at 0x%02X%s\n", bhAddr, i2cPresent(bhAddr) ? "" : " - not found");
  bhNeedsStart = !bh1750Start();
}

// Power On (0x01) + непрерывное измерение с высоким разрешением (0x10, ~120 мс, 1 лк).
bool bh1750Start() {
  return bh1750Command(0x01) && bh1750Command(0x10);
}

bool bh1750Command(uint8_t cmd) {
  Wire.beginTransmission(bhAddr);
  Wire.write(cmd);
  return Wire.endTransmission() == 0;
}

// Раз в секунду. После ошибки датчик запускается заново — на случай, если его отключали.
void readBh1750() {
  bool ok = false;

  if (bhNeedsStart) {
    bhNeedsStart = !bh1750Start();  // первое значение — на следующем чтении
  } else if (Wire.requestFrom((int)bhAddr, 2) == 2) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    uint16_t raw = (uint16_t(hi) << 8) | lo;
    lux = raw / 1.2f;
    ok = true;
  } else {
    while (Wire.available()) Wire.read();
    bhNeedsStart = true;
  }

  if (ok) {
    if (bhFailed()) Serial.println("BH1750: answering again");
    bhFailCount = 0;
    luxValid = true;
  } else {
    if (bhFailCount < 255) bhFailCount++;
    if (bhFailCount == BH1750_FAIL_LIMIT) Serial.println("BH1750: no answer - 'S' windows work as 'T'");
    if (bhFailed()) luxValid = false;
  }
}

// =====================================================================================
// DS3231
// =====================================================================================

uint8_t bcdToDec(uint8_t v) {
  return (v >> 4) * 10 + (v & 0x0F);
}

uint8_t decToBcd(uint8_t v) {
  return ((v / 10) << 4) | (v % 10);
}

// Время прочитано и генератор не останавливался — можно работать по расписанию.
bool clockValid() {
  return clockOk && !clockLost;
}

// Читает регистры 0x00–0x02 (секунды, минуты, часы) и флаг OSF (бит 7 регистра 0x0F).
void readRtc() {
  uint8_t r[3];
  uint8_t status;
  bool ok = readRtcRegs(0x00, r, 3) && readRtcRegs(0x0F, &status, 1);

  if (ok) {
    ClockTime t;
    t.second = bcdToDec(r[0] & 0x7F);
    t.minute = bcdToDec(r[1] & 0x7F);
    if (r[2] & 0x40) {  // 12-часовой формат (если кто-то так выставил): бит 5 — PM
      t.hour = bcdToDec(r[2] & 0x1F) % 12 + ((r[2] & 0x20) ? 12 : 0);
    } else {
      t.hour = bcdToDec(r[2] & 0x3F);
    }

    ok = t.hour < 24 && t.minute < 60 && t.second < 60;
    if (ok) {
      clockNow = t;
      clockLost = status & 0x80;
    }
  }
  clockOk = ok;
}

// Установка времени (п. 7): секунды = 00, 24-часовой формат, сброс флага OSF.
// Заодно сбрасывается EOSC (бит 7 регистра 0x0E) — генератор должен идти и от батарейки.
bool writeRtcTime(uint8_t hour, uint8_t minute) {
  Wire.beginTransmission(DS3231_ADDR);
  Wire.write(0x00);
  Wire.write(0x00);              // секунды
  Wire.write(decToBcd(minute));
  Wire.write(decToBcd(hour));    // бит 6 = 0 — 24-часовой формат
  if (Wire.endTransmission() != 0) return false;

  uint8_t control, status;
  if (!readRtcRegs(0x0E, &control, 1) || !readRtcRegs(0x0F, &status, 1)) return false;
  if (!writeRtcReg(0x0E, control & ~0x80) || !writeRtcReg(0x0F, status & ~0x80)) return false;

  readRtc();
  Serial.printf("DS3231: time set to %02u:%02u:00\n", hour, minute);
  return clockValid();
}

bool readRtcRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(DS3231_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom((int)DS3231_ADDR, (int)len) != len) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool writeRtcReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(DS3231_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// Строка состояния в Serial Monitor раз в 2,5 с: часы и освещённость.
void logStatus() {
  if (!clockOk) {
    Serial.print("DS3231: no answer");
  } else {
    Serial.printf("DS3231: %02u:%02u:%02u%s", clockNow.hour, clockNow.minute, clockNow.second,
                  clockLost ? " (OSF: oscillator was stopped, set the time in mode 4)" : "");
  }
  if (luxValid) Serial.printf("   BH1750: %.0f lx\n", lux);
  else          Serial.println("   BH1750: no data");
}

// =====================================================================================
// Настройки во flash (п. 1)
// =====================================================================================

uint32_t settingsCrc(const uint8_t *data, size_t len) {
  uint32_t crc = 0xFFFFFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) crc = (crc >> 1) ^ (0xEDB88320 & (0 - (crc & 1)));
  }
  return ~crc;
}

void loadSettings() {
  EEPROM.begin(sizeof(StoredSettings));
  StoredSettings st;
  EEPROM.get(0, st);

  bool ok = st.magic == SETTINGS_MAGIC &&
            st.crc == settingsCrc((const uint8_t *)&st, offsetof(StoredSettings, crc)) &&
            settingsValid(st.data);
  if (ok) {
    memcpy(&settings, &st.data, sizeof(Settings));
    Serial.println("Settings loaded from flash");
  } else {
    settings = DEFAULT_SETTINGS;
    Serial.println("Settings: flash empty or damaged - defaults loaded");
  }
}

void saveSettings() {
  StoredSettings st;
  memset(&st, 0, sizeof(st));
  st.magic = SETTINGS_MAGIC;
  memcpy(&st.data, &settings, sizeof(Settings));
  st.crc = settingsCrc((const uint8_t *)&st, offsetof(StoredSettings, crc));
  EEPROM.put(0, st);
  Serial.println(EEPROM.commit() ? "Settings saved" : "Settings: flash write FAILED");
}

// Значения в допустимых пределах — на случай, если контрольная сумма совпала случайно
// или формат поменялся без смены SETTINGS_MAGIC.
bool settingsValid(const Settings &s) {
  if (s.humOn < HUM_ON_MIN || s.humOn > HUM_ON_MAX) return false;
  if (s.humOff < HUM_OFF_MIN || s.humOff > s.humOn - HUM_GAP) return false;
  if (s.tempOn < TEMP_ON_MIN || s.tempOn > TEMP_ON_MAX) return false;
  if (s.tempOff < s.tempOn + TEMP_GAP || s.tempOff > TEMP_OFF_MAX) return false;
  for (uint8_t line = 0; line < 2; line++) {
    const LightLine &l = s.light[line];
    if (l.darkLux < DARK_LUX_MIN || l.darkLux > DARK_LUX_MAX) return false;
    for (uint8_t w = 0; w < 2; w++) {
      const LightWindow &win = l.window[w];
      if (win.source > SRC_SENSOR || win.start >= 24 * 60 || win.stop >= 24 * 60) return false;
    }
    if (badWindow(l) >= 0) return false;
  }
  return true;
}

// =====================================================================================
// I²C: PCF8575, сканер
// =====================================================================================

// Обмен с PCF8575 — всегда 2 байта (п. 1). Биты кнопок P04–P07 и весь старший байт
// пишутся единицами, иначе они перестанут работать как входы.
void writeRelayBits(uint8_t bits) {
  Wire.beginTransmission(PCF8575_ADDR);
  Wire.write((bits & 0x0F) | 0xF0);  // P00–P07
  Wire.write(0xFF);                  // P10–P17
  Wire.endTransmission();
}

bool readPcfLow(uint8_t &low) {
  if (Wire.requestFrom((int)PCF8575_ADDR, 2) != 2) {
    while (Wire.available()) Wire.read();
    return false;
  }
  low = Wire.read();  // P00–P07
  Wire.read();        // P10–P17 — резерв
  return true;
}

bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void i2cScan() {
  Serial.print("I2C devices:");
  uint8_t found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    if (i2cPresent(a)) {
      Serial.printf(" 0x%02X", a);
      found++;
    }
  }
  Serial.println(found ? "" : " none");
}

// =====================================================================================
// Индикатор
// =====================================================================================

void initLcd() {
  uint8_t addr = i2cPresent(LCD_ADDR_MAIN) ? LCD_ADDR_MAIN
               : i2cPresent(LCD_ADDR_ALT)  ? LCD_ADDR_ALT
               : LCD_ADDR_MAIN;  // не нашли — всё равно пробуем 0x27
  Serial.printf("LCD at 0x%02X\n", addr);

  lcd = new LiquidCrystal_I2C(addr, 16, 2);
  lcd->init();
  lcd->backlight();
  printRow(0, "Chicken coop");
  printRow(1, "Starting...");
}

// Строка всегда дополняется пробелами до 16 символов: экран не очищается при смене
// режима, и хвост прежнего текста должен затираться.
void printRow(uint8_t row, const char *text) {
  char buf[17];
  snprintf(buf, sizeof(buf), "%-16s", text);
  lcd->setCursor(0, row);
  lcd->print(buf);
}

// =====================================================================================
// Мелочи
// =====================================================================================

int clampInt(int v, int lo, int hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// Время крутится по кругу: 23 → 0, 0 → 23.
int wrapInt(int v, int n) {
  return ((v % n) + n) % n;
}

uint16_t addHours(uint16_t t, int d) {
  return wrapInt(t / 60 + d, 24) * 60 + t % 60;
}

uint16_t addMinutes(uint16_t t, int d) {
  return (t / 60) * 60 + wrapInt(t % 60 + d, 60);
}
