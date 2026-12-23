#include <LiquidCrystal.h>

/*
 * Проверка кнопок на PCF8575 — контроллер курятника.
 * Плата: NodeMCU 1.0 (ESP-12E Module). Serial Monitor: 115200.
 * Внешний БП 5 В должен быть включён (от одного USB шина +5V не питается).
 *
 * Что делает:
 *   1. При старте сканирует шину I²C и печатает все адреса.
 *   2. Ищет PCF8575: сначала 0x20, потом любой другой ответивший адрес 0x20–0x27,
 *      кроме адреса индикатора. Если не нашёл — пишет об этом на экран и в порт
 *      и повторяет поиск раз в 2 с.
 *   3. Пишет в PCF8575 0xFF 0xFF (все 16 линий — входы с подтяжкой), затем каждые 50 мс
 *      читает два байта и:
 *        - в Serial Monitor печатает строку при каждом изменении;
 *        - на индикаторе показывает:
 *            строка 1: "PCF 0x20 P0:F0"   — адрес и младший байт (P07…P00) в hex;
 *            строка 2: "MODE SET UP DN"   — нажатая кнопка показывается заглавными,
 *                                           отпущенная — точками.
 *   Кнопки: P04 MODE, P05 SET, P06 UP, P07 DOWN, нажата = 0.
 *
 * Чего ожидать: в покое младший байт = FF. При нажатии бит кнопки сбрасывается:
 * MODE → EF, SET → DF, UP → BF, DOWN → 7F.
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>

const uint8_t PIN_SDA = 4;  // D2
const uint8_t PIN_SCL = 5;  // D1

const uint8_t LCD_ADDR_MAIN = 0x27;
const uint8_t LCD_ADDR_ALT  = 0x3F;

const char *const BTN_NAME[4] = {"MODE", "SET", "UP", "DOWN"};
const uint8_t BTN_BIT[4] = {4, 5, 6, 7};

LiquidCrystal_I2C *lcd = nullptr;
uint8_t lcdAddr = 0;
uint8_t pcfAddr = 0;

bool present(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

void scan() {
  Serial.print("I2C devices:");
  uint8_t n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    if (present(a)) {
      Serial.printf(" 0x%02X", a);
      n++;
    }
  }
  Serial.println(n ? "" : " none");
}

void row(uint8_t r, const char *text) {
  char buf[17];
  snprintf(buf, sizeof(buf), "%-16s", text);
  lcd->setCursor(0, r);
  lcd->print(buf);
}

bool pcfWriteAllHigh(uint8_t a) {
  Wire.beginTransmission(a);
  Wire.write(0xFF);
  Wire.write(0xFF);
  return Wire.endTransmission() == 0;
}

bool pcfRead(uint8_t a, uint8_t &lo, uint8_t &hi) {
  if (Wire.requestFrom((int)a, 2) != 2) {
    while (Wire.available()) Wire.read();
    return false;
  }
  lo = Wire.read();
  hi = Wire.read();
  return true;
}

// 0x20 — штатный адрес. Если его нет — пробуем остальные 0x20–0x27 (вдруг на модуле
// перемычки адреса не замкнуты на GND), кроме адреса индикатора.
uint8_t findPcf() {
  if (present(0x20) && 0x20 != lcdAddr) return 0x20;
  for (uint8_t a = 0x21; a <= 0x27; a++) {
    if (a != lcdAddr && present(a)) return a;
  }
  return 0;
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("=== Buttons test (PCF8575) ===");

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  scan();

  lcdAddr = present(LCD_ADDR_MAIN) ? LCD_ADDR_MAIN
          : present(LCD_ADDR_ALT)  ? LCD_ADDR_ALT
          : LCD_ADDR_MAIN;
  Serial.printf("LCD at 0x%02X\n", lcdAddr);
  lcd = new LiquidCrystal_I2C(lcdAddr, 16, 2);
  lcd->init();
  lcd->backlight();
  row(0, "Buttons test");
  row(1, "");
}

void loop() {
  static uint32_t lastSearch = 0;
  static int lastLo = -1, lastHi = -1;
  static uint32_t errors = 0;

  if (!pcfAddr) {
    if (millis() - lastSearch < 2000 && lastSearch != 0) return;
    lastSearch = millis();
    pcfAddr = findPcf();
    if (!pcfAddr) {
      Serial.println("PCF8575 not found (expected 0x20) - check power, SDA/SCL, A0-A2");
      row(0, "PCF8575 NOT");
      row(1, "FOUND (0x20?)");
      return;
    }
    Serial.printf("PCF8575 at 0x%02X%s\n", pcfAddr,
                  pcfAddr == 0x20 ? "" : "  <-- NOT 0x20! main sketch expects 0x20");
    if (!pcfWriteAllHigh(pcfAddr)) Serial.println("Write 0xFFFF failed");
    lastLo = lastHi = -1;
  }

  uint8_t lo, hi;
  if (!pcfRead(pcfAddr, lo, hi)) {
    errors++;
    if (errors % 20 == 1) Serial.printf("Read error #%u\n", errors);
    row(0, "PCF read error");
    delay(50);
    return;
  }

  if (lo != lastLo || hi != lastHi) {
    lastLo = lo;
    lastHi = hi;

    Serial.printf("P0=%02X P1=%02X  bits P07..P00: ", lo, hi);
    for (int b = 7; b >= 0; b--) Serial.print((lo >> b) & 1);
    Serial.print("  pressed:");
    bool any = false;
    for (uint8_t i = 0; i < 4; i++) {
      if (!(lo & (1 << BTN_BIT[i]))) {
        Serial.printf(" %s", BTN_NAME[i]);
        any = true;
      }
    }
    Serial.println(any ? "" : " -");

    char buf[17];
    snprintf(buf, sizeof(buf), "PCF %02X P0:%02X", pcfAddr, lo);
    row(0, buf);
    snprintf(buf, sizeof(buf), "%s %s %s %s",
             (lo & 0x10) ? "...." : "MODE",
             (lo & 0x20) ? "..."  : "SET",
             (lo & 0x40) ? ".."   : "UP",
             (lo & 0x80) ? ".."   : "DN");
    row(1, buf);
  }
  delay(50);
}
