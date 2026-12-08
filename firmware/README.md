# Прошивка ESP32 — колёса Defender

ESP32 Dev Module принимает от ноутбука 4 значения ШИМ и крутит моторы. Логики игры здесь нет: прошивка сводит команды колёс в каналы драйвера и останавливает моторы, если команды не приходят дольше 250 мс.

- Интерфейс с ноутбуком: [`specs/001-defender-goalkeeper/contracts/esp32-command.md`](../specs/001-defender-goalkeeper/contracts/esp32-command.md).
- Проводка: [`specs/002-esp32-wheel-firmware/contracts/wiring.md`](../specs/002-esp32-wheel-firmware/contracts/wiring.md).
- Лог и светодиод: [`specs/002-esp32-wheel-firmware/contracts/diagnostics.md`](../specs/002-esp32-wheel-firmware/contracts/diagnostics.md).

## Сборка

Нужны `pio` ≥ 6.1, `git`, `cmake`, `gcc`.

```bash
cd firmware
cp include/secrets.example.h include/secrets.h   # SSID, пароль, IP агента (IP ноутбука), статический IP ESP32
pio test -e native                               # тесты ядра на хосте
pio run -e esp32dev -t upload                    # первая сборка дольше: собирается micro-ROS
pio device monitor
```

`include/secrets.h` в git не попадает. Без него сборка останавливается с сообщением, что файл нужно скопировать.

**Ловушки сборки:**
- **Платформа закреплена на `espressif32@6.5.0`** (Arduino core 2.0.14). С 8.0.0 библиотека `micro_ros_platformio` не собирается (upstream issue #194). Отсюда и API ШИМ 2.x: `ledcSetup`, `ledcAttachPin`, `ledcWrite(channel, …)`.
- **Если PlatformIO установлен через `uv tool`**, у него нет `~/.platformio/penv`, а скрипт micro-ROS делает `source ~/.platformio/penv/bin/activate`. Лечится так:
  ```bash
  ln -s ~/.local/share/uv/tools/platformio ~/.platformio/penv
  ```
- **cmake 4.x на хосте.** Сборки проверялись с `CMAKE_POLICY_VERSION_MINIMUM=3.5` в окружении. Нужен ли этот флаг, не проверялось.
- **После смены транспорта, дистрибутива или meta-файла micro-ROS** библиотеку надо пересобрать: `pio run -t clean_microros`.

## Агент micro-ROS на ноутбуке

```bash
docker run --rm --net=host microros/micro-ros-agent:jazzy udp4 --port 8888
```

`AGENT_IP` в `secrets.h` — адрес ноутбука в той же сети. Адрес ESP32 должен совпадать с `output.udp.host` в `config/defender.yaml`. Задайте `STATIC_IP` или зарезервируйте адрес в DHCP; фактический адрес печатается в лог (`wifi_up`).

## Транспорты

Оба слушаются одновременно, переключение — только `output.transport` в конфиге ноутбука:

- **A, micro-ROS**: нода `defender_wheels`, 4 best-effort подписки `std_msgs/Int32` на `/defender/cmd_pwm_{fl,fr,rl,rr}`.
- **B, UDP**: порт 4210, датаграмма `D <seq> <fl> <fr> <rl> <rr>\n`.
  - Пакет с не растущим `seq` отбрасывается; переполнение `uint32` учитывается.
  - После 250 мс тишины принимается любой `seq`, потому что ноутбук после перезапуска считает с 1.
  - Битый пакет отбрасывается целиком.

## Проводка: один драйвер, пары перёд/зад

| GPIO | Драйвер |
|---|---|
| 26 / 27 | IN1 / IN2: канал A, передние колёса |
| 33 / 25 | IN3 / IN4: канал B, задние колёса |
| 2 | встроенный светодиод |

Моторы каждой пары включены **встречно**:
- при плюсе на канале A `fr` крутится вперёд, `fl` назад;
- на канале B `rl` вперёд, `rr` назад.

Канал получает среднее (знак × значение) своих колёс, поэтому:

| Робот | Делает |
|---|---|
| едет вбок | да |
| крутится на месте | да |
| едет вперёд-назад | **нет**, команда «вперёд» гасится в ноль |

Ноль на канале — тормоз: оба входа в 1. ШИМ 1 кГц, 8 бит. Если частоту поднять, на ноутбуке нужно заново подобрать `wheels.deadzone`.

Если при сбросе ESP32 колесо дёргается, поставьте резистор 10 кОм от каждого IN к GND.

## Проверка проводки

Робот на подставке:

```bash
uv run defender chassis-test --config config/defender.yaml --pattern wheel:fl --pwm 255
```

Затем `wheel:fr`, `wheel:rl`, `wheel:rr`. На полу: `left`, `rotate`, `forward`.

| Паттерн | Ожидается |
|---|---|
| `wheel:fl` | `fl` вперёд, `fr` назад, задние стоят |
| `wheel:fr` | `fr` вперёд, `fl` назад |
| `wheel:rl` | `rl` вперёд, `rr` назад |
| `wheel:rr` | `rr` вперёд, `rl` назад |
| `left` | робот едет влево |
| `rotate` | робот крутится на месте |
| `forward` | стоит |

| Симптом | Что делать |
|---|---|
| названное колесо крутится назад | `wheels.<оба колеса пары>.invert: true` в `config/defender.yaml` |
| колёса пары крутятся в одну сторону | перекинуть провода одного мотора пары |
| крутится не та пара | поменять местами строки каналов в `include/config.h` |
| `left` поворачивает робота | ролики mecanum стоят не «ёлочкой» (X сверху) |

## Светодиод и лог

| Светодиод | Значит |
|---|---|
| мигает часто (5 Гц) | нет Wi-Fi |
| мигает редко (1 Гц) | Wi-Fi есть, команд нет |
| горит | команды идут |

Серийный лог: 115200 бод, одна JSON-строка на событие (`boot`, `wifi_up`, `agent_up`, `watchdog`, `status` раз в секунду и т. д.).

## Второй драйвер

Второй двухканальный модуль подключается на GPIO 16, 17, 18, 19. Каждый мотор идёт на свой выход, плюс — колесо вперёд. В `include/config.h` меняется только таблица:

```cpp
constexpr ChannelTable<4> CHANNELS{{
    {26, 27, {{Wheel::FL, +1}, {Wheel::FL, +1}}, 1},
    {33, 25, {{Wheel::FR, +1}, {Wheel::FR, +1}}, 1},
    {16, 17, {{Wheel::RL, +1}, {Wheel::RL, +1}}, 1},
    {18, 19, {{Wheel::RR, +1}, {Wheel::RR, +1}}, 1},
}};
```

Второй элемент `terms` при `n_terms = 1` не используется. После этого робот голономный, и `forward` снова едет вперёд.

## Устройство

```
lib/wheel_core/   чистое ядро без Arduino: сведение каналов, свежесть, разбор UDP, светодиод
src/motors        LEDC и задача моторов — единственный писатель выходов, будится командой или раз в 5 мс
src/ros_link      автомат подключения к агенту micro-ROS
src/udp_link      приём датаграмм
src/diag          JSON-лог, только из loop()
src/main.cpp      порядок старта; единственный, кто читает include/config.h
test/             Unity-тесты ядра (pio test -e native)
```

Задержку от приёма команды до записи ШИМ измеряет сборка `pio run -e esp32dev_probe -t upload`. В ней GPIO 4 поднимается при приёме команды и опускается после записи ШИМ.
