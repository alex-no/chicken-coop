# Chicken-coop — блок управления курятником

Автономный контроллер микроклимата и освещения на ESP8266 (NodeMCU V3).

## Возможности

- Вентилятор по влажности и обогреватель по температуре, с гистерезисом (DHT22).
- Две независимые линии освещения: по расписанию (часы DS3231) и по датчику освещённости (BH1750).
- Ручное управление любой нагрузкой с автоматическим возвратом в авторежим.
- LCD 1602 и четыре кнопки для настроек. Настройки хранятся во flash.
- Работает без сети; Wi-Fi оставлен в резерве (NTP, веб-страница, OTA).

Сборка на макетной плате навесным монтажом, печатная плата не планируется.

## Структура

| Путь | Что это |
|---|---|
| `hardware/chicken-coop.eprj2` | Схема (EasyEDA Pro) |
| `program/chicken-coop/` | Прошивка |
| `program/buttons-test/`, `program/i2c-test/` | Тестовые скетчи |
| `document/` | Документация |

## Документация

- [chicken-coop.md](document/chicken-coop.md) — общее описание: состав, функции, выводы
- [chicken-coop-algorithm.md](document/chicken-coop-algorithm.md) — алгоритм работы
- [chicken-coop-netlist.md](document/chicken-coop-netlist.md) — таблица соединений
- [chicken-coop-layout.md](document/chicken-coop-layout.md) — расстановка на макетной плате
- [chicken-coop-manual.md](document/chicken-coop-manual.md) — инструкция пользователя
- [program/README.md](program/README.md) — настройка Arduino IDE и этапы прошивки
