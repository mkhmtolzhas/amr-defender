---

description: "Task list for 002-esp32-wheel-firmware"
---

# Tasks: прошивка ESP32 — исполнитель колёс Defender

**Input**: Design documents from `specs/002-esp32-wheel-firmware/`

**Prerequisites**: plan.md, spec.md, research.md, data-model.md, contracts/, quickstart.md

**Tests**: нужны для чистого ядра. Спека (Assumptions) просит покрыть разбор пакета и `seq` хостовыми тестами, plan/research R7 расширяет это на всё ядро `lib/wheel_core`. Тесты пишутся первыми (`pio test -e native`) и падают до реализации. Адаптеры (LEDC, Wi-Fi, micro-ROS, UDP) проверяются на железе по quickstart.md.

**Organization**: задачи сгруппированы по user story из spec.md: US1 (watchdog, P1), US2 (транспорт A, P1), US3 (транспорт B, P2), US4 (диагностика, P2).

## Format: `[ID] [P?] [Story] Description`

- **[P]**: можно делать параллельно (разные файлы, нет зависимости от незавершённых задач)
- **[Story]**: к какой истории относится задача (US1…US4)

## Path Conventions

Всё в `firmware/` (plan.md → Source Code):
- `lib/wheel_core/`: чистое ядро на C++17, только `<cstdint>`/`<cstddef>`, без Arduino и FreeRTOS. Время передаётся параметром `now_ms`.
- `src/`: адаптеры.
- `include/config.h`: единственное место конфигурации.
- `test/test_*/`: Unity, окружение `native`.

Правила кода:
- Без поясняющих `//`. Причины пишутся в doc-комментариях функций и в `firmware/README.md` (конституция VII).
- Сборка: `pio run -e esp32dev`, тесты: `pio test -e native`, обе команды из `firmware/`.

---

## Phase 1: Setup (Shared Infrastructure)

**Purpose**: PlatformIO-проект, секреты, игноры

- [X] T001 Создать `firmware/platformio.ini` с двумя окружениями:
  - `[env:esp32dev]`: `platform = espressif32@6.5.0`, `board = esp32dev`, `framework = arduino`, `monitor_speed = 115200`, `board_microros_distro = jazzy`, `board_microros_transport = wifi`, `lib_deps = https://github.com/micro-ROS/micro_ros_platformio`, `build_flags = -std=gnu++17`, `build_unflags = -std=gnu++11`;
  - `[env:native]`: `platform = native`, `test_framework = unity`, `build_flags = -std=c++17 -Wall -Wextra -Werror`, `lib_compat_mode = off`, без micro-ROS.

  Версии взяты из research R1.
- [X] T002 [P] Дописать в корневой `.gitignore` строки `firmware/.pio/` и `firmware/include/secrets.h` (research R9)
- [X] T003 [P] Создать `firmware/include/secrets.example.h` с заглушками `WIFI_SSID`, `WIFI_PASSWORD`, `AGENT_IP` (как `{192,168,43,1}`), `AGENT_PORT = 8888` и закомментированными `STATIC_IP`/`GATEWAY`/`SUBNET`. Пример `STATIC_IP` = `{192,168,43,50}` = `output.udp.host`. По research R9 и FR-021/FR-024.
- [X] T004 [P] Создать `firmware/lib/wheel_core/library.json` (имя `wheel_core`, `"platforms": "*"`, `build.flags: -std=c++17`) и каталоги `firmware/lib/wheel_core/{include/wheel_core,src}`, `firmware/src`, `firmware/test`

---

## Phase 2: Foundational (Blocking Prerequisites)

**Purpose**: типы ядра, ограничение диапазона и сведение колёс в каналы, конфиг с таблицей каналов, запись в драйвер. На этом стоят все истории.

**⚠️ CRITICAL**: истории начинаются после этой фазы

- [X] T005 Написать `firmware/lib/wheel_core/include/wheel_core/types.h` по data-model.md:
  - `Wheel` и `Source` — enum;
  - `WheelSlot` — поля `value`, `received_ms`, `source` (data-model.md `WheelSlot.value`, `WheelSlot.source`);
  - `CommandState` — `slots[4]` и счётчики из data-model.md `CommandState`;
  - `ChannelTerm`, `ChannelSpec`, `ChannelTable` (data-model.md `ChannelTerm.sign`, `ChannelSpec.n_terms`; `ChannelTable` шаблонный по `N`);
  - `UdpState`, `UdpPacket`, `LinkState` — пока только объявления;
  - константы `FRESH_MS = 250` и `PWM_MAX = 255` (data-model.md → Константы).
- [X] T006 [P] Тесты сведения в `firmware/test/test_mixer/test_main.cpp`:
  - `clamp`: −300 → −255, 999 → 255, 0 → 0 (US2-6, FR-002);
  - текущая таблица A ← `−fl,+fr`, B ← `+rl,−rr`:
    - сдвиг влево (−200, 200, 200, −200) → (200, 200);
    - поворот (−200, 200, −200, 200) → (200, −200);
    - вперёд (180×4) → (0, 0);
    - только `fl = 255` → A = −127 (округление к нулю);
  - таблица из 4 каналов по одному колесу: выход = значению колеса;
  - `ChannelOutput`: `v > 0` → (v, 0), `v < 0` → (0, |v|), `0` → (255, 255).

  Это US2 сценарии 1–6, FR-002a, FR-026.
- [X] T007 Реализовать `clamp`, `mix` и `channel_output` в `firmware/lib/wheel_core/include/wheel_core/mixer.h` + `firmware/lib/wheel_core/src/mixer.cpp`:
  - `mix(table, slots, now)` возвращает команды каналов; несвежий слот считается как 0. Пока `fresh` из T013 не готов, свежим считается любой слот с `source != NONE`.
  - `channel_output(v)` возвращает пару (IN_a, IN_b).

  Нормы — data-model.md `ChannelSpec`, `ChannelOutput`, `WheelSlot.value`. Готово, когда T006 зелёный (`pio test -e native -f test_mixer`).
- [X] T008 Написать `firmware/include/config.h`:
  - пины (data-model.md → Константы, contracts/wiring.md):
    - моторы: A = 26/27, B = 33/25;
    - `LED_PIN = 2`;
  - текущая `ChannelTable<2>` по contracts/wiring.md; закомментированный вариант с 4 каналами из wiring.md не добавлять, он описан в README;
  - константы `MOTOR_PERIOD_MS = 5`, `PWM_FREQ_HZ = 1000`, `PWM_BITS = 8`, `UDP_PORT = 4210`, `TOPIC_PREFIX`;
  - подключение секретов: `#if __has_include("secrets.h")`, иначе `#error "скопируйте include/secrets.example.h в include/secrets.h"`, плюс `static_assert` на непустой `WIFI_SSID` (FR-021);
  - `constexpr`-валидация таблицы через `static_assert` (data-model.md → ChannelTable → Валидация): каждое колесо ровно один раз (`ChannelTerm.wheel`), знак ±1 (`ChannelTerm.sign`), `ChannelSpec.n_terms` 1..2, `ChannelSpec.pin_a`/`ChannelSpec.pin_b` не повторяются ни между каналами, ни с `LED_PIN`.
  - Значения из `config.h` читает только `main.cpp` и передаёт модулям параметрами (plan → Constitution Check II); модули `src/*` не подключают `config.h`.
- [X] T009 [P] Реализовать `firmware/src/shared_state.{h,cpp}`:
  - `CommandState` под `portMUX_TYPE`, функции `with_state(fn)` и `snapshot()`;
  - хэндл задачи моторов и `notify_motors()` через `xTaskNotifyGive`.

  Это research R3.
- [X] T010 Реализовать `firmware/src/motors.{h,cpp}`, часть «драйвер»:
  - `motors_init_pins(const ChannelTable<N>& table)`: `pinMode(OUTPUT)` и `digitalWrite(LOW)` на все пины IN из таблицы;
  - `motors_init_pwm(uint32_t pwm_hz, uint8_t pwm_bits)`: на каждый IN свой канал LEDC через API 2.x `ledcSetup(ch, pwm_hz, pwm_bits)` + `ledcAttachPin`, старт в тормозе (255/255);
  - `apply_channel(i, v)`: пишет `channel_output(v)`, только если `v` изменилось.

  Это research R4, R8 и FR-026.
- [X] T011 Создать `firmware/src/main.cpp`:
  - каркас `setup()`, первые строки: `motors_init_pins(CHANNELS)`, затем `motors_init_pwm(PWM_FREQ_HZ, PWM_BITS)`, значения из `config.h`;
  - `Serial.begin(115200)`;
  - пустой `loop()`.

  Проверка: `pio run -e esp32dev` собирается.

**Checkpoint**: `pio test -e native` зелёный по `test_mixer`, `pio run -e esp32dev` собирается; на прошитой плате все IN в тормозе.

---

## Phase 3: User Story 1 — колёса стоят, пока нет живых команд (Priority: P1) 🎯 MVP

**Goal**: колёса остаются в нуле с подачи питания. Колесо, по которому команд нет дольше 250 мс, тормозит. Watchdog не зависит от сети. При потере Wi-Fi все колёса обнуляются сразу.

**Independent Test**: хостовые тесты `test_command`. На железе: прошить, ноутбук не запускать. Колёса стоят, 10 сбросов и 10 передёргиваний питания без рывков (quickstart шаг 3). Остановку за 250 мс после обрыва (шаг 5) можно проверить, когда будет транспорт из US2 или US3.

### Tests for User Story 1 ⚠️

- [X] T012 [P] [US1] Тесты свежести в `firmware/test/test_command/test_main.cpp`:
  - `set` пишет `clamp(raw)`, `received_ms` и `source`;
  - `fresh` на 250 мс — да, на 251 — нет, через переполнение `uint32` — корректно;
  - `drop(ROS)` сбрасывает только слоты с источником ROS;
  - последнее принятое значение побеждает независимо от транспорта (FR-013);
  - `mix` при устаревшем `fr` даёт A = `−fl/2`, при устаревших обоих колёсах канала даёт 0;
  - `stale_trips(prev_out, out, snapshot, now)` считает переход канала в 0 из-за устаревания, но не из-за пришедшего нуля.

  Это FR-015, data-model.md `WheelSlot`, `CommandState.watchdog_trips`.

### Implementation for User Story 1

- [X] T013 [US1] Реализовать `set`, `drop`, `fresh` и `stale_trips` в `firmware/lib/wheel_core/include/wheel_core/command.h` + `firmware/lib/wheel_core/src/command.cpp` (data-model.md `WheelSlot.received_ms`, `WheelSlot.source`, `CommandState.watchdog_trips`). Затем перевести `mix` из T007 на `fresh(slot, now)`. Готово, когда зелёные T012 и T006.
- [X] T014 [US1] Добавить в `firmware/src/motors.cpp` задачу моторов `motors_start(uint32_t period_ms)`:
  - `xTaskCreatePinnedToCore(…, core 1)` с приоритетом выше `loop()`;
  - цикл: `ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(period_ms))` → `snapshot()` → `mix(…, millis())` → `stale_trips` → `apply_channel` по каналам;
  - при срабатывании под спинлоком: `watchdog_trips++`, флаг события, маска устаревших колёс и возраст самого старого из них в мс (для события `watchdog` из contracts/diagnostics.md).

  Это research R3, FR-015, FR-016.
- [X] T015 [US1] Вызвать `motors_start(MOTOR_PERIOD_MS)` в `firmware/src/main.cpp` сразу после инициализации пинов и ШИМ, до `Serial` и Wi-Fi (plan → Старт, шаг 3).
- [X] T016 [US1] Добавить подключение к Wi-Fi в `firmware/src/main.cpp`:
  - `WiFi.mode(WIFI_STA)`;
  - `WiFi.config(STATIC_IP, GATEWAY, SUBNET)`, если `STATIC_IP` задан;
  - `WiFi.setAutoReconnect(true)`.

  В `loop()`: при `WiFi.status() != WL_CONNECTED` вызвать `drop(ROS)` и `drop(UDP)`, затем `notify_motors()`. Это FR-017, research R10. Подключение пока через `WiFi.begin(WIFI_SSID, WIFI_PASSWORD)`; в US2 его заменит `set_microros_wifi_transports`.
- [ ] T017 [US1] Прошить и пройти quickstart шаг 3 на железе: 10 сбросов кнопкой EN и 10 передёргиваний питания, робот на подставке. Если колесо дёргается — резисторы 10 кОм IN→GND по contracts/wiring.md. Результат записать в research.md → «Статус проверки» (SC-003, FR-014).

**Checkpoint**: `pio test -e native` зелёный; на плате колёса стоят при любых сбросах (quickstart шаг 3).

---

## Phase 4: User Story 2 — ноутбук крутит колёса по транспорту A (Priority: P1)

**Goal**: 4 подписки `std_msgs/Int32` через агента micro-ROS. Колёса сводятся в каналы, ESP32 сам переподключается к агенту. При потере агента колёса с источником A обнуляются.

**Independent Test**: quickstart шаг 4. Агент в Docker, `chassis-test` с паттернами `wheel:*`, `left`, `rotate` и `forward` даёт поведение по таблице contracts/wiring.md. Шаг 5: остановка ноды → колёса встают ≤ 250 мс, 10 из 10.

### Implementation for User Story 2

- [X] T018 [US2] Реализовать `firmware/src/ros_link.{h,cpp}`, автомат подключения из research R5. Префикс топиков приходит параметром `ros_link_init(const char* topic_prefix)` из `main.cpp`:
  - `WAITING_AGENT`: `rmw_uros_ping_agent(50, 1)` раз в 500 мс;
  - `AGENT_AVAILABLE`: `rclc_support_init`, нода `defender_wheels`, 4 подписки `rclc_subscription_init_best_effort` на `topic_prefix` + `fl|fr|rl|rr`, `rclc_executor_init` на 4 хэндла;
  - `AGENT_CONNECTED`: `rclc_executor_spin_some(…, RCL_MS_TO_NS(1))`, пинг раз в 1000 мс;
  - `AGENT_DISCONNECTED`: уничтожить сущности в обратном порядке, `drop(ROS)` + `notify_motors()` (FR-007);
  - колбэк колеса (по одному на колесо или общий с контекстом): `set(wheel, msg.data, ROS, millis())`, `ros_rx++`, `notify_motors()` (FR-005, FR-006).

  Наружу: `ros_link_step()` и `ros_link_state()`.
- [X] T019 [US2] В `firmware/src/main.cpp` заменить `WiFi.begin` из T016 на `set_microros_wifi_transports(WIFI_SSID, WIFI_PASSWORD, IPAddress(AGENT_IP), AGENT_PORT)`; `WiFi.config` для статического IP оставить до этого вызова (research R10). В `setup()` вызвать `ros_link_init(TOPIC_PREFIX)`. В `loop()` вызывать `ros_link_step()` только при поднятом Wi-Fi.
- [ ] T020 [US2] Собрать и прошить: `pio run -e esp32dev -t upload`. Пройти quickstart шаги 4 и 5:
  - записать, какой паттерн что делает;
  - поправить `wheels.*.invert` в `config/defender.yaml` по таблице симптомов из contracts/wiring.md, если нужно;
  - результат и ссылку на видео или замеры записать в research.md → «Статус проверки» (SC-001, SC-002, SC-006).

**Checkpoint**: MVP. Робот управляется с ноутбука и безопасно останавливается.

---

## Phase 5: User Story 3 — запасной транспорт UDP (Priority: P2)

**Goal**: датаграммы `D <seq> <fl> <fr> <rl> <rr>` на порт 4210. `seq` сравнивается с учётом переполнения; после 250 мс тишины принимается любой `seq`. Битые пакеты отбрасываются. Переключение на этот транспорт не требует перепрошивки.

**Independent Test**: хостовые тесты `test_udp`; quickstart шаг 6 (`output.transport: udp`, ручные пакеты через `nc`).

### Tests for User Story 3 ⚠️

- [X] T021 [P] [US3] Тесты разбора пакета в `firmware/test/test_udp/test_main.cpp`.
  - `parse` принимает:
    - `D 1042 180 -180 -180 180\n`;
    - тот же пакет без `\n`;
    - `D 4294967295 -255 0 0 255`.
  - `parse` отвергает:
    - пустую строку и строку длиннее 64 байт;
    - `X 1 2 3 4 5`;
    - 4 и 6 чисел;
    - двойной пробел;
    - `seq` = 4294967296;
    - значение вне `int32`;
    - `abc`;
    - мусор после `\n`.
  - `accept` по `seq`:
    - после 1042 значения 1042 и 1041 отвергаются, 1043 принимается;
    - после 4294967295 принимается 0;
    - если `!has_last`, принимается любой `seq`;
    - после 251 мс тишины принимается 1 (FR-010, FR-012).

  Это data-model.md `UdpPacket`, `UdpState.last_seq`, `UdpState.last_ms`, `UdpState.has_last`.

### Implementation for User Story 3

- [X] T022 [US3] Реализовать `parse` и `accept` в `firmware/lib/wheel_core/include/wheel_core/udp_packet.h` + `firmware/lib/wheel_core/src/udp_packet.cpp`. Числа разбирать вручную, без `sscanf` и `strtol` с локалью; запись идёт в `UdpPacket.seq` и `UdpPacket.values` (data-model.md `UdpPacket.seq`, `UdpPacket.values`). `accept` реализует правила data-model.md `UdpState.has_last`, `UdpState.last_seq`, `UdpState.last_ms`. Готово, когда T021 зелёный.
- [X] T023 [US3] Реализовать `firmware/src/udp_link.{h,cpp}`:
  - `udp_link_begin(uint16_t port)` вызывает `WiFiUDP.begin(port)` при каждом переходе Wi-Fi из «нет» в «есть» (FR-017), порт `UDP_PORT` передаёт `main.cpp`;
  - `udp_link_step()` вычитывает очередь `while (parsePacket())` в буфер на 65 байт; пакет длиннее 64 байт отбрасывается целиком;
  - `parse` + `accept` → `set` ×4 с источником UDP, `udp_rx++`, `notify_motors()`;
  - иначе `udp_dropped_bad++` или `udp_dropped_seq++` (FR-008, FR-009, FR-011).
- [X] T024 [US3] Вызывать `udp_link_step()` в `loop()` из `firmware/src/main.cpp` рядом с `ros_link_step()`. Оба транспорта активны одновременно (FR-013).
- [ ] T025 [US3] Пройти quickstart шаг 6 на железе и записать результат в research.md → «Статус проверки» (SC-007).

**Checkpoint**: `chassis-test` работает и при `output.transport: ros`, и при `udp` без перепрошивки.

---

## Phase 6: User Story 4 — видно, что происходит с ESP32 (Priority: P2)

**Goal**: светодиод с тремя состояниями и серийный лог по contracts/diagnostics.md. Лог не задерживает моторы.

**Independent Test**: хостовые тесты `test_led`; quickstart шаг 8 (сверка состояний с таблицей diagnostics.md) и строки `status` в мониторе.

### Tests for User Story 4 ⚠️

- [X] T026 [P] [US4] Тесты светодиода в `firmware/test/test_led/test_main.cpp`:
  - `NO_WIFI`: период 200 мс, при `now` = 0/99/100/199 светодиод вкл/вкл/выкл/выкл;
  - `WAITING`: период 1000 мс, половина периода горит;
  - `ACTIVE`: горит всегда;
  - `link_state(wifi_up, any_fresh)` выбирает одно из трёх состояний.

  Это data-model.md `LinkState`, FR-019.

### Implementation for User Story 4

- [X] T027 [US4] Реализовать `led_on` и `link_state` в `firmware/lib/wheel_core/include/wheel_core/led.h` + `firmware/lib/wheel_core/src/led.cpp`: значения и условия `LinkState` по data-model.md `LinkState` (`NO_WIFI`, `WAITING`, `ACTIVE`). Готово, когда T026 зелёный.
- [X] T028 [US4] Добавить светодиод в задачу моторов в `firmware/src/motors.cpp`:
  - пин светодиода приходит параметром: `motors_init_led(uint8_t led_pin)`, его вызывает `main.cpp` с `LED_PIN`;
  - флаг `wifi_up` в shared state выставляет `loop()`;
  - каждый проход задачи: `digitalWrite(led_pin, led_on(link_state(wifi_up, any_fresh), now))`.

  Светодиод должен мигать с 5 Гц, пока `set_microros_wifi_transports` блокирует `setup()` (research R3, R11).
- [X] T029 [US4] Реализовать `firmware/src/diag.{h,cpp}`: одна JSON-строка на событие (`{"t":…,"ev":…}`, конституция → Logging). События из contracts/diagnostics.md:
  - `boot`, `wifi_up` (ip, rssi), `wifi_down`;
  - `agent_up`, `agent_down` — по смене `ros_link_state()`;
  - `udp_first`;
  - `watchdog` — по флагу от задачи моторов, с маской колёс и возрастом из T014;
  - `both_transports`;
  - `status` раз в секунду: `link`, `ros_hz`, `udp_hz`, `wheels`, `ch`, `drop_seq`, `drop_bad`, `wd`. Перед выводом счётчики `ros_rx`/`udp_rx` под спинлоком копируются и обнуляются.

  Печатать только из `loop()` (FR-020).
- [ ] T030 [US4] Подключить `diag_step()` в `loop()` из `firmware/src/main.cpp`. Для `ch` каналы берутся из снимка, который хранит задача моторов (последние записанные `v`). Пройти quickstart шаг 8 и записать результат (SC-008). — *Код подключён (`diag_step` в `loop()`), осталась проверка на железе по шагу 8.*

**Checkpoint**: все истории работают; лог и светодиод совпадают с diagnostics.md.

---

## Phase 7: Polish & Cross-Cutting Concerns

- [ ] T031 [P] Добавить флаг `-D LATENCY_PROBE` в `firmware/src/ros_link.cpp`, `firmware/src/udp_link.cpp` и `firmware/src/motors.cpp`: при приёме команды поднимать GPIO 4, при `ledcWrite` опускать. Добавить окружение `[env:esp32dev_probe]` (`extends = env:esp32dev`) в `firmware/platformio.ini`. Пройти quickstart шаг 7 (SC-004, SC-005). — *Код и окружение готовы (флаг сделан как `-D LATENCY_PROBE_PIN=4`), `esp32dev_probe` собирается; осталось измерение на железе.*
- [X] T032 [P] Написать `firmware/README.md` по FR-023:
  - сборка: `espressif32@6.5.0`, симлинк `~/.platformio/penv` для PlatformIO из `uv tool`, `clean_microros`;
  - `secrets.h`;
  - агент в Docker;
  - схема проводки и правило полярности (ссылка на contracts/wiring.md);
  - порядок `chassis-test` и таблица симптомов;
  - светодиод и лог;
  - что поменять в `config.h` при втором драйвере;
  - резисторы 10 кОм на IN, если колёса дёргаются при сбросе.
- [X] T033 [P] Дополнить `CLAUDE.md` разделом про `firmware/`:
  - команды `pio test -e native`, `pio run -e esp32dev -t upload`;
  - ловушки: espressif32 8.0.0 ломает micro-ROS; `penv`; LEDC API 2.x; таблица каналов со знаками; `forward` на одном драйвере не едет.
- [X] T034 Финальная проверка:
  - `pio test -e native` и `pio run -e esp32dev` из `firmware/` зелёные;
  - Python-гейты не тронуты: `uv run pytest -q -m "not ros"`, `uv run ruff check .`, `uv run ruff format --check .`, `uv run ty check src tests` в distrobox;
  - `git status` не показывает `secrets.h` и `.pio/`;
  - отметить в research.md → «Статус проверки», что проверено на железе, а что нет.

---

## Dependencies & Execution Order

### Phase Dependencies

- **Setup (Phase 1)**: без зависимостей
- **Foundational (Phase 2)**: после Setup; блокирует всё остальное
- **US1 (Phase 3)**: после Foundational. Ядро и хостовые тесты не зависят от других историй. Шаг 5 quickstart (остановка за 250 мс) на железе требует транспорта, его проверяют вместе с US2.
- **US2 (Phase 4)**: после US1. Задача моторов (T014) должна существовать до того, как колбэки начнут её будить.
- **US3 (Phase 5)**: ядро (T021, T022) можно делать сразу после Foundational, параллельно с US1 и US2. Адаптер (T023–T025) — после US1.
- **US4 (Phase 6)**: ядро (T026, T027) — сразу после Foundational. Адаптеры (T028–T030) — после US2: события агента берутся из `ros_link_state()`.
- **Polish (Phase 7)**: после нужных историй; T031 — после US2 и US3.

### Story graph

```
Setup → Foundational ─┬─ US1 ─┬─ US2 ─┬─ US4 (адаптеры) ─ Polish
                      │       └───────┴─ US3 (адаптер) ──┘
                      ├─ US3 (ядро: T021, T022)
                      └─ US4 (ядро: T026, T027)
```

### Within Each User Story

- Сначала тест ядра (падает), потом реализация ядра, потом адаптер, потом проверка на железе
- `firmware/src/main.cpp` и `firmware/src/motors.cpp` — общие файлы: задачи разных историй в них не помечены [P] и выполняются по очереди

### Parallel Opportunities

- Setup: T002, T003, T004
- Foundational: T006 (тест) параллельно с T005; T009 параллельно с T007/T008
- Тесты ядра всех историй (T012, T021, T026) — разные папки `test/`, пишутся параллельно сразу после T005
- Реализации ядра T022 и T027 — параллельно друг с другом и с US1/US2
- Polish: T031, T032, T033

---

## Parallel Example: тесты и ядро после Foundational

```bash
Task: "Тесты свежести в firmware/test/test_command/test_main.cpp"
Task: "Тесты разбора и seq в firmware/test/test_udp/test_main.cpp"
Task: "Тесты светодиода в firmware/test/test_led/test_main.cpp"
Task: "parse/accept в firmware/lib/wheel_core/src/udp_packet.cpp"
Task: "led_on/link_state в firmware/lib/wheel_core/src/led.cpp"
```

## Parallel Example: Polish

```bash
Task: "LATENCY_PROBE и env esp32dev_probe"
Task: "firmware/README.md"
Task: "Раздел firmware в CLAUDE.md"
```

---

## Implementation Strategy

### MVP First (US1 + US2)

1. Phase 1–2: проект собирается, ядро сведения покрыто тестами.
2. US1: watchdog и безопасный старт. На железе проверить, что колёса не дёргаются при сбросах.
3. US2: micro-ROS. На этом шаге проверяются проводка (`chassis-test`) и остановка за 250 мс. Дальше робот уже играет.
4. **STOP and VALIDATE**: quickstart шаги 3–5.

### Incremental Delivery

1. MVP (US1 + US2): основной путь фичи 001 работает безопасно.
2. US3: подстраховка на случай, если агент не поднимется на матче.
3. US4: диагностика для отладки на поле; часть лога (`watchdog`) полезна уже в MVP, её можно забрать раньше.
4. Polish: замер задержки, документация.

### Второй драйвер (вне этой фичи)

Правка только `firmware/include/config.h` (таблица на 4 канала + пины 16–19 по contracts/wiring.md). Ядро и тесты уже покрывают таблицу из 4 каналов (T006).
