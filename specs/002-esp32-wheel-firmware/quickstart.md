# Quickstart: проверка прошивки ESP32

Сценарии, которые доказывают, что фича работает. Проводка и ожидаемое поведение — [contracts/wiring.md](contracts/wiring.md), лог и светодиод — [contracts/diagnostics.md](contracts/diagnostics.md).

## Что нужно

- `pio` ≥ 6.1 на хосте (`~/.local/bin/pio`), `git`, `cmake`, `gcc` — для сборки micro-ROS и хостовых тестов.
- Docker — для агента micro-ROS.
- Ноутбук и ESP32 в одной сети 2.4 ГГц; адрес ESP32 = `output.udp.host` в `config/defender.yaml`.
- Моторы перекоммутированы по [contracts/wiring.md](contracts/wiring.md) (пары перёд/зад, встречно).

## Шаг 1. Хостовые тесты ядра (без железа)

```bash
cd firmware
pio test -e native
```

Ожидается: все тесты зелёные — сведение каналов, clamp, разбор датаграмм, `seq` с переполнением и после тишины, устаревание колёс, состояние светодиода.

## Шаг 2. Сборка и прошивка

```bash
cp include/secrets.example.h include/secrets.h   # вписать SSID, пароль, IP агента (IP ноутбука), статический IP ESP32
pio run -e esp32dev                              # первый раз дольше: собирается библиотека micro-ROS
pio run -e esp32dev -t upload
pio device monitor -b 115200
```

Ожидается: строка с `"ev":"boot"`, затем `"ev":"wifi_up"` с `"ip"` = `output.udp.host`; светодиод сначала мигает часто, после подключения — редко. Без `secrets.h` сборка падает с сообщением, что его нужно скопировать.

## Шаг 3. Старт без рывков (SC-003)

Робот на подставке. 10 раз нажать EN (сброс) и 10 раз передёрнуть питание.
Ожидается: ни одно колесо не проворачивается ни разу. Если дёргается — резисторы 10 кОм IN→GND (wiring.md).

## Шаг 4. Транспорт A и проводка (US2, SC-001)

```bash
docker run --rm --net=host microros/micro-ros-agent:jazzy udp4 --port 8888
# в другом терминале, в distrobox ros2-jazzy, output.transport: ros
uv run defender chassis-test --config config/defender.yaml --pattern wheel:fl --pwm 255
# и wheel:fr, wheel:rl, wheel:rr — на подставке; затем left, rotate, forward — на полу
```

Ожидается: в логе `"ev":"agent_up"`, светодиод горит во время теста; поведение — по таблице wiring.md. Несовпадения исправляются по таблице симптомов там же, без перепрошивки (кроме перестановки каналов).

## Шаг 5. Watchdog (US1, SC-002)

```bash
uv run defender chassis-test --config config/defender.yaml --pattern left --pwm 200 --duration 5
```

Через ~1 с после старта:
- 10 раз — `Ctrl+C` / `kill -9` процесса;
- 10 раз — выключить точку доступа.

Ожидается: колёса встают не позже 250 мс (видео 60 fps: ≤ 15 кадров), в логе `"ev":"watchdog"` с `age_ms` ≤ 260 или `"ev":"wifi_down"`. После возврата сети — `wifi_up`/`agent_up` ≤ 5 с и тест снова работает (SC-006).

## Шаг 6. Транспорт B (US3, SC-007)

`output.transport: udp` в конфиге, агент остановлен; повторить шаг 4. Затем вручную:

```bash
H=192.168.43.50
printf 'D 100 200 200 200 200\n' | nc -u -w0 $H 4210   # принят
printf 'D 100 0 0 0 0\n'         | nc -u -w0 $H 4210   # отброшен: seq не новее
printf 'D 4294967295 0 0 0 0\n'  | nc -u -w0 $H 4210   # принят, если прошло > 250 мс — любой seq
printf 'D 0 150 150 150 150\n'   | nc -u -w0 $H 4210   # принят: переполнение
printf 'X 1 2 3\n'               | nc -u -w0 $H 4210   # отброшен: формат
```

Ожидается: в `status` растут `drop_seq` и `drop_bad` ровно на отброшенных пакетах. Одиночные пакеты гасятся watchdog через 250 мс — это нормально.

## Шаг 7. Частота и задержка (SC-004, SC-005)

`defender run` (или `chassis-test --duration 60`) на 30 Гц — в `status` каждую секунду `ros_hz` = 30 ± 1 и `drop_*` не растут. Задержку от приёма до ШИМ измеряет отладочная сборка `-D LATENCY_PROBE` (переключает GPIO при приёме и при записи LEDC) — осциллограф или логический анализатор, ожидается < 5 мс.

## Шаг 8. Светодиод (SC-008)

Пройти: точка доступа выключена → включена → `chassis-test` → остановлен. Сверить с таблицей diagnostics.md.
