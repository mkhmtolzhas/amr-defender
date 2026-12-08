# Implementation Plan: прошивка ESP32 — исполнитель колёс Defender

**Branch**: `002-esp32-wheel-firmware` | **Date**: 2026-12-08 | **Spec**: [spec.md](spec.md)

**Input**: Feature specification from `specs/002-esp32-wheel-firmware/spec.md`

## Summary

Тонкая прошивка ESP32 Dev Module в `firmware/`: принимает 4 значения ШИМ от ноутбука (micro-ROS по Wi-Fi — 4 подписки `Int32`; запасной путь — UDP-датаграммы `D <seq> …`), сводит их по таблице каналов в 2 канала одного двухканального драйвера (пары перёд/зад со встречным включением → робот едет вбок и крутится) и выставляет ШИМ на входах IN. Безопасность держит отдельная FreeRTOS-задача моторов — единственный писатель выходов: она просыпается на каждую команду и каждые 5 мс, гасит колёса старше 250 мс и не зависит от сетевого стека. Чистая логика (сведение, свежесть, разбор пакетов, `seq`) вынесена в библиотеку без Arduino и проверяется хостовыми тестами. Python-часть фичи 001 не меняется.

## Technical Context

**Language/Version**: C++17 (Arduino core 2.0.x из `espressif32@6.5.0`, xtensa-gcc из платформы); хостовые тесты — системный g++

**Primary Dependencies**: `micro_ros_platformio` (git `main`, `board_microros_distro = jazzy`, транспорт `wifi`), Arduino-ESP32 (`WiFi`, `WiFiUDP`, LEDC 2.x API), FreeRTOS (в составе ESP-IDF); на ноутбуке — Docker-образ `microros/micro-ros-agent:jazzy`

**Storage**: нет; секреты сети — `firmware/include/secrets.h` вне git

**Testing**: PlatformIO Unity, `pio test -e native` (чистое ядро `lib/wheel_core`); остальное — на железе по [quickstart.md](quickstart.md)

**Target Platform**: ESP32-WROOM-32 (ESP32 Dev Module, 2 ядра, 240 МГц), Wi-Fi 2.4 ГГц; сборка на Arch-хосте с `pio` 6.2.0

**Project Type**: встраиваемая прошивка (PlatformIO-проект) внутри Python-репозитория

**Performance Goals**: приём → ШИМ < 5 мс (FR-018); 30 команд/с × 4 значения без потерь; проверка свежести каждые 5 мс

**Constraints**: watchdog 250 мс независимо от сети (FR-016); нули на моторах с подачи питания (FR-014); контракт `esp32-command.md` и `config/defender.yaml` не меняются (FR-001); один двухканальный драйвер без EN

**Scale/Scope**: ~600–900 строк C++ (ядро ~250, адаптеры ~400, тесты ~250), 2 PlatformIO-окружения (`esp32dev`, `native`)

Неизвестных не осталось: решения — в [research.md](research.md). Совместимость `micro_ros_platformio` с `espressif32@6.5.0` подтверждена пробной сборкой: 4 подписки, wifi, jazzy, RAM 19,6 %, Flash 59,1 % (research, «Статус проверки»); на железе остаются тормоз драйвера и задержка (quickstart шаги 3, 7).

## Constitution Check

*GATE: Must pass before Phase 0 research. Re-check after Phase 1 design.*

Конституция написана для Python-пакета `defender`. Прошивка — отдельный артефакт на другом языке; принципы применены по смыслу, неприменимое отмечено.

| # | Принцип | Как выполняется в прошивке | До | После |
|---|---|---|---|---|
| I | Слои, зависимости внутрь | `lib/wheel_core` (чистое ядро: без Arduino, FreeRTOS, ROS) ← `src/` (адаптеры: моторы, транспорты, лог) ← `main.cpp` (сборка). Ядро не включает ни одного заголовка адаптеров | ✅ | ✅ |
| II | Конфиг в composition root | Всё настраиваемое — `include/config.h` (пины, таблица каналов, константы) и `secrets.h`; их включает только `main.cpp`, модули получают значения параметрами. Валидация таблицы — `static_assert` при компиляции (аналог «отклонить при загрузке») | ✅ | ✅ |
| III | Швы = ABC + фабрики | Отступление, см. Complexity Tracking. Неприменимо в буквальном виде (нет Python). Шов один — ядро ↔ адаптеры, он проходит по чистым функциям с явными аргументами; виртуальные интерфейсы ради одной реализации не вводятся | ⚠️ | ⚠️ |
| IV | Объект, а не набор полей; время явно | Функции ядра принимают `CommandState`/`ChannelTable` и `now_ms`; часов внутри ядра нет → хостовые тесты детерминированы | ✅ | ✅ |
| V | Безопасный отказ (NON-NEGOTIABLE) | Нули до первой команды, с первых строк `setup()`; задача моторов гасит колёса старше 250 мс каждые 5 мс независимо от сети; потеря агента/Wi-Fi обнуляет колёса сразу | ✅ | ✅ |
| VI | Ресурсами владеет жизненный цикл | Сущности micro-ROS создаёт и уничтожает автомат подключения (R5); сокет UDP открывается после Wi-Fi и не закрывается (процесс не завершается). Выходы LEDC пишет только задача моторов | ✅ | ✅ |
| Log | Логи — одна JSON-строка на событие | Серийный лог прошивки — JSON-объект на строку (`contracts/diagnostics.md`), пишется только из сетевой петли | ✅ | ✅ |
| VII | Комментарии редки | То же правило для C++: без поясняющих `//`, причины — в doc-комментариях функций и в `firmware/README.md` | ✅ | ✅ |
| VIII | Исправлять причину, проверять запуском | Ядро — `pio test -e native`; сборка — `pio run`; поведение — quickstart на железе. Отчёты различают наблюдаемое и выведенное (research «Статус проверки») | ✅ | ✅ |
| Tech | Стек Python 3.12, uv | Отклонение: прошивка — C++/PlatformIO (ESP32 не исполняет Python в нужном режиме). Python-часть и её гейты (`ruff`, `ty`, `pytest`) не затрагиваются | ⚠️ | ⚠️ см. Complexity Tracking |
| Flow | Гейты готовности | Для `firmware/` добавляются `pio test -e native` и `pio run -e esp32dev`; Python-гейты остаются как есть | ✅ | ✅ |

## Project Structure

### Documentation (this feature)

```text
specs/002-esp32-wheel-firmware/
├── spec.md
├── plan.md              # этот файл
├── research.md          # Phase 0
├── data-model.md        # Phase 1
├── quickstart.md        # Phase 1
├── contracts/
│   ├── wiring.md        # пины, таблица каналов, правило проводки, проверка chassis-test
│   └── diagnostics.md   # светодиод, формат серийного лога
├── checklists/requirements.md
└── tasks.md             # /speckit-tasks
```

Интерфейс с ноутбуком — существующий [`001-defender-goalkeeper/contracts/esp32-command.md`](../001-defender-goalkeeper/contracts/esp32-command.md), не дублируется.

### Source Code (repository root)

```text
amr-final/
├── .gitignore                       # + firmware/.pio/, firmware/include/secrets.h
├── firmware/
│   ├── platformio.ini               # env:esp32dev (espressif32@6.5.0, arduino, micro-ROS jazzy wifi); env:native (Unity)
│   ├── README.md                    # сборка, секреты, агент, проводка, chassis-test, светодиод, второй драйвер
│   ├── include/
│   │   ├── config.h                 # пины, ChannelTable, константы, static_assert; подключает secrets.h
│   │   └── secrets.example.h        # шаблон сетевого конфига
│   ├── lib/wheel_core/              # чистое ядро, C++17, без Arduino
│   │   ├── library.json
│   │   ├── include/wheel_core/
│   │   │   ├── types.h              # Wheel, Source, WheelSlot, CommandState, ChannelTerm/Spec/Table, UdpState, UdpPacket, LinkState
│   │   │   ├── command.h            # clamp, set, drop, fresh, snapshot-структуры
│   │   │   ├── mixer.h              # mix(table, state, now) → каналы; out → (IN_a, IN_b)
│   │   │   ├── udp_packet.h         # parse, accept(seq)
│   │   │   └── led.h                # led_on(link, now)
│   │   └── src/                     # реализации .cpp
│   ├── src/
│   │   ├── main.cpp                 # setup(): нули на пины → задача моторов → Wi-Fi → транспорты; loop(): сетевая петля + лог
│   │   ├── motors.{h,cpp}           # LEDC 2.x, задача моторов (notify/5 мс), запись IN_a/IN_b, светодиод
│   │   ├── shared_state.{h,cpp}     # CommandState + спинлок + уведомление задачи моторов
│   │   ├── ros_link.{h,cpp}         # автомат micro-ROS: ping → create → spin → destroy; 4 подписки best-effort
│   │   ├── udp_link.{h,cpp}         # WiFiUDP :4210, вычитывание очереди, parse/accept
│   │   └── diag.{h,cpp}             # JSON-строки событий и status раз в секунду (только из loop)
│   └── test/                        # Unity, pio test -e native; одна папка = один тестовый бинарник
│       ├── test_mixer/test_main.cpp     # clamp, сведение по таблице, ChannelOutput
│       ├── test_command/test_main.cpp   # свежесть, drop, watchdog
│       ├── test_udp/test_main.cpp       # parse, accept(seq)
│       └── test_led/test_main.cpp       # led_on
└── (src/defender, tests, config — без изменений)
```

**Structure Decision**: один PlatformIO-проект в `firmware/` рядом с Python-пакетом. Слои повторяют идею конституции: `lib/wheel_core` — ядро без платформы (тестируется на хосте), `src/` — адаптеры к Arduino/FreeRTOS/micro-ROS, `include/config.h` — единственное место конфигурации. Корневой `.gitignore` дополняется артефактами сборки и секретами.

## Ключевые потоки

**Старт** (`setup()`):
1. `pinMode(OUTPUT)` + `LOW` на GPIO 26, 27, 33, 25; светодиод OFF.
2. LEDC: 4 канала, 1 кГц, 8 бит, все в «тормоз» (255/255).
3. Задача моторов создана (ядро 1, приоритет выше `loop`) — с этого момента работают watchdog и светодиод.
4. `Serial` 115200, событие `boot`.
5. Wi-Fi (статический IP, если задан) и `set_microros_wifi_transports(...)` — блокирует до подключения; задача моторов держит нули и мигает 5 Гц.
6. `WiFiUDP.begin(4210)`; автомат micro-ROS в `WAITING_AGENT`.

**Сетевая петля** (`loop()`, каждые ~1 мс):
1. Wi-Fi упал → `drop(ROS)`, `drop(UDP)`, событие `wifi_down`, ждать.
2. Шаг автомата micro-ROS; в `AGENT_CONNECTED` — `spin_some`: колбэки делают `set(wheel, data, ROS, now)` + notify.
3. Все UDP-пакеты из очереди: `parse` → `accept(seq)` → `set` ×4 + notify; иначе счётчики `drop_*`.
4. Раз в секунду — строка `status`; события watchdog, выставленные задачей моторов.

**Задача моторов** (notify или 5 мс):
1. Снимок `CommandState` под спинлоком.
2. `mix(table, snapshot, now)` → команды каналов (несвежие колёса = 0).
3. Канал перешёл из ≠0 в 0 из-за устаревания → `watchdog_trips++` + флаг события.
4. Для изменившихся каналов — `ledcWrite` на IN_a/IN_b по таблице `ChannelOutput`.
5. `led_on(link, now)` → GPIO2.

## Complexity Tracking

| Violation | Why Needed | Simpler Alternative Rejected Because |
|-----------|------------|-------------------------------------|
| Код на C++/PlatformIO при стеке конституции «Python 3.12 + uv» | ESP32 исполняет только нативный код; micro-ROS-клиент существует для C (rclc) | MicroPython: нет micro-ROS-клиента и жёстких сроков для watchdog; вынести логику на ноутбук нельзя — watchdog обязан работать при обрыве связи |
| Принцип III (ABC + `get_*`-фабрики) не применён | В C++-прошивке на каждом шве ровно одна реализация (LEDC, WiFiUDP, micro-ROS); подмена для тестов идёт на шве «чистое ядро ↔ адаптеры», где ядро принимает данные параметрами | Абстрактные классы с одной реализацией и фабрики-синглтоны добавили бы виртуальные вызовы в задачу моторов, а тестируемости не прибавили бы: адаптеры всё равно проверяются только на железе |
| Гейты `pio test`/`pio run` сверх `ruff`/`ty`/`pytest` | У прошивки свой тулчейн; Python-гейты к C++ не применимы | Проверять прошивку только на железе — противоречит принципу VIII (ядро проверяемо без железа) |
