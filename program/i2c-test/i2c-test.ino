// Диагностика шины I2C, индикатора LCD1602 (PCF8574) и датчика DHT22.
// Плата: NodeMCU 1.0 (ESP-12E Module). Serial Monitor: 115200.
//
// Шаги (повторяются каждые 10 с):
//   1. Уровни SDA/SCL до запуска Wire — есть ли подтяжки к питанию.
//   2. Сканирование шины — какие адреса отвечают.
//   3. Мигание подсветкой по каждому найденному адресу 0x20..0x27 / 0x38..0x3F
//      (3 раза) — если подсветка мигает, связь с платой индикатора есть.
//   4. Инициализация LCD и вывод тестового текста.
//   5. Чтение DHT22.

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <DHT.h>

const uint8_t PIN_SDA = 4;   // D2
const uint8_t PIN_SCL = 5;   // D1
const uint8_t PIN_DHT = 14;  // D5

DHT dht(PIN_DHT, DHT22);

uint8_t lcdAddr = 0;
uint32_t pass = 0;

void checkLines() {
  pinMode(PIN_SDA, INPUT);
  pinMode(PIN_SCL, INPUT);
  delay(5);
  int sda = digitalRead(PIN_SDA);
  int scl = digitalRead(PIN_SCL);
  Serial.printf("[1] Уровни: SDA(D2)=%d  SCL(D1)=%d  ", sda, scl);
  if (sda && scl) {
    Serial.println("— OK, подтяжки есть");
  } else {
    Serial.println("— ОШИБКА: линия прижата к земле или нет подтяжки");
  }
}

int scanBus() {
  Serial.print("[2] Скан I2C: ");
  int found = 0;
  lcdAddr = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    uint8_t err = Wire.endTransmission();
    if (err == 0) {
      Serial.printf("0x%02X ", a);
      found++;
      if ((a >= 0x27 - 7 && a <= 0x27) || (a >= 0x38 && a <= 0x3F)) {
        if (a != 0x20 || lcdAddr == 0) lcdAddr = a;  // 0x20 может быть PCF8575
      }
    } else if (err == 4) {
      Serial.printf("(0x%02X: ошибка шины) ", a);
    }
  }
  if (found == 0) Serial.print("никто не ответил");
  Serial.println();
  return found;
}

void blinkBacklight(uint8_t a) {
  Serial.printf("[3] Мигаю подсветкой по адресу 0x%02X — смотрите на индикатор\n", a);
  for (int i = 0; i < 3; i++) {
    Wire.beginTransmission(a); Wire.write(0x00); Wire.endTransmission();  // подсветка выкл
    delay(400);
    Wire.beginTransmission(a); Wire.write(0x08); Wire.endTransmission();  // подсветка вкл
    delay(400);
  }
}

void testLcd(uint8_t a) {
  Serial.printf("[4] Инициализация LCD по адресу 0x%02X\n", a);
  LiquidCrystal_I2C lcd(a, 16, 2);
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("I2C test  0x");
  lcd.print(a, HEX);
  lcd.setCursor(0, 1);
  lcd.print("pass ");
  lcd.print(pass);
  Serial.println("    На индикаторе должно быть: \"I2C test  0x..\" / \"pass N\"");
  Serial.println("    Если подсветка мигала, а текста нет — крутите подстроечник контраста");
}

void testDht() {
  float t = dht.readTemperature();
  float h = dht.readHumidity();
  if (isnan(t) || isnan(h)) {
    Serial.println("[5] DHT22: нет ответа (проверьте DATA на D5, питание, резистор 10 кОм к 3,3 В)");
  } else {
    Serial.printf("[5] DHT22: %.1f °C, %.1f %%\n", t, h);
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("=== Тест I2C / LCD / DHT22 ===");
  dht.begin();
}

void loop() {
  pass++;
  Serial.printf("\n--- Проход %u ---\n", pass);
  checkLines();
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  scanBus();
  if (lcdAddr) {
    blinkBacklight(lcdAddr);
    testLcd(lcdAddr);
  } else {
    Serial.println("[3] Индикатор не найден — пропускаю мигание и вывод");
  }
  testDht();
  delay(10000);
}
