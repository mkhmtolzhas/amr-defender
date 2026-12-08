# Data Model: прошивка ESP32 — исполнитель колёс

Все типы живут в чистом ядре `firmware/lib/wheel_core/` (без Arduino и FreeRTOS), кроме карты пинов — она в `firmware/include/config.h`. Время — `uint32_t now_ms` (миллисекунды с запуска), передаётся параметром; разности считаются беззнаково, переполнение через 49 суток безопасно.

## Wheel

`enum class Wheel : uint8_t { FL, FR, RL, RR }` — порядок совпадает с датаграммой `D <seq> <fl> <fr> <rl> <rr>` и с топиками `cmd_pwm_{fl,fr,rl,rr}`.

## Source

`enum class Source : uint8_t { NONE, ROS, UDP }` — откуда пришло последнее значение колеса (FR-007, FR-013).

## WheelSlot

| Поле | Тип | Смысл |
|---|---|---|
| `value` | `int16_t` | последнее значение после `clamp` в `[-255, 255]` |
| `received_ms` | `uint32_t` | момент приёма |
| `source` | `Source` | транспорт; `NONE` — значения нет или оно сброшено |

**Правила**
- `fresh(now) = source != NONE && now − received_ms ≤ FRESH_MS` (250).
- Запись: `set(wheel, raw, source, now)` → `value = clamp(raw)`, `received_ms = now`, `source = source`. Последнее принятое побеждает независимо от транспорта (FR-013).
- `drop(source)` — всем слотам с этим источником `source = NONE` (потеря агента — FR-007; потеря Wi-Fi — `drop` для обоих, FR-017).
- В сведение несвежий слот входит как 0 (FR-002a, FR-015).

## CommandState

`WheelSlot slots[4]` + счётчики:

| Поле | Смысл |
|---|---|
| `ros_rx`, `udp_rx` | принятых значений/пакетов за текущую секунду (для частоты в логе) |
| `udp_dropped_seq`, `udp_dropped_bad` | отброшено по `seq` / по формату, всего |
| `watchdog_trips` | сколько раз канал перешёл в тормоз из-за устаревания, всего |

Общий объект между `loop()` и задачей моторов; доступ только под спинлоком, задача моторов берёт копию (`snapshot`).

## ChannelTerm / ChannelSpec / ChannelTable

| Тип | Поля | Смысл |
|---|---|---|
| `ChannelTerm` | `Wheel wheel`, `int8_t sign` (`±1`) | колесо на канале и его полярность по проводке |
| `ChannelSpec` | `uint8_t pin_a`, `uint8_t pin_b`, `ChannelTerm terms[2]`, `uint8_t n_terms` (1 или 2) | один мост драйвера |
| `ChannelTable` | `ChannelSpec channels[N]`, `N` = 2 (один драйвер) или 4 (два) | вся проводка |

**Текущая таблица** (`config.h`, см. [contracts/wiring.md](contracts/wiring.md)):

| Канал | pin_a | pin_b | terms |
|---|---|---|---|
| A | 26 (IN1) | 27 (IN2) | `−fl`, `+fr` |
| B | 33 (IN3) | 25 (IN4) | `+rl`, `−rr` |

**Сведение** `mix(table, snapshot, now) → int16_t out[N]`: `out[c] = trunc( Σ sign·v(wheel) / n_terms )`, где `v` = `value`, если слот свежий, иначе 0. Округление к нулю (деление целых в C++). Результат всегда в `[-255, 255]`.

**Валидация** (`static_assert` в `config.h`): каждое колесо встречается в таблице ровно один раз; `sign ∈ {−1, +1}`; `1 ≤ n_terms ≤ 2`; `pin_a`/`pin_b` не повторяются ни между каналами, ни с `LED_PIN`.

## ChannelOutput

Решение для одного моста по команде канала `v`:

| `v` | IN_a | IN_b |
|---|---|---|
| `> 0` | `v` | 0 |
| `< 0` | 0 | `|v|` |
| `0` | 255 | 255 (тормоз) |

Задача моторов хранит последнее записанное `v` по каналу и трогает LEDC только при изменении.

## UdpState

| Поле | Тип | Смысл |
|---|---|---|
| `has_last` | `bool` | был ли принят хоть один пакет |
| `last_seq` | `uint32_t` | `seq` последнего принятого |
| `last_ms` | `uint32_t` | момент последнего принятого |

**Приём пакета** `accept(state, seq, now) → bool`:
1. `!has_last` или `now − last_ms > FRESH_MS` → принять (FR-012).
2. Иначе принять, если `(int32_t)(seq − last_seq) > 0` (FR-010).
3. При приёме — `last_seq = seq`, `last_ms = now`, `has_last = true`.

## UdpPacket (результат разбора)

`parse(const char* buf, size_t len, UdpPacket& out) → bool`: `out.seq` (`uint32_t`), `out.values[4]` (`int32_t`, до `clamp`). `false`, если: длина 0 или > 64; первый символ не `D`; не ровно 5 чисел, разделённых одиночными пробелами; `seq` вне `uint32`; значение вне `int32`; хвост, кроме одного `\n`.

## LinkState и LedPattern

| LinkState | Условие | Светодиод |
|---|---|---|
| `NO_WIFI` | `WiFi.status() != WL_CONNECTED` | мигает 5 Гц |
| `WAITING` | Wi-Fi есть, ни одного свежего колеса | мигает 1 Гц |
| `ACTIVE` | хотя бы одно колесо свежее | горит |

`led_on(state, now) → bool` — чистая функция ядра (FR-019).

## Константы (`config.h`)

| Имя | Значение | Источник |
|---|---|---|
| `FRESH_MS` | 250 | контракт 001, watchdog |
| `MOTOR_PERIOD_MS` | 5 | FR-016 (≤ 10) |
| `PWM_MAX` | 255 | `wheels.pwm_max` |
| `PWM_FREQ_HZ` | 1000 | R4 |
| `PWM_BITS` | 8 | контракт 001 |
| `UDP_PORT` | 4210 | `output.udp.port` |
| `LED_PIN` | 2 | DevKit |
| `TOPIC_PREFIX` | `/defender/cmd_pwm_` | `output.topic_prefix` |
