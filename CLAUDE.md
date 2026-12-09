# CLAUDE.md

**Второй робот** (копия `amr-final`): ESP32 из проекта amr, один L298N (EN + IN1/IN2), mecanum, пары перёд/зад → `motion.drive: strafe`. В ROS-сети живёт рядом с первым под своими именами (`ros:` в yaml: узел `defender2`, телеметрия `/defender2/*`, прошивка — `/defender2/cmd_pwm_*`). Поза пока `/vision/defender/pose`: на поле робот выходит с маркером защитника. Смена Wi-Fi и перепрошивка — `docs/wifi-and-flashing.md`.

Карта репозитория. Нормативные принципы — `.specify/memory/constitution.md`; спецификация и контракты — `specs/001-defender-goalkeeper/`. Где этот файл и код расходятся, прав код.

## Что это

`defender`: логика робота-вратаря (робофутбол, роль Defender). Python 3.12 + ROS 2 Jazzy в distrobox `ros2-jazzy`, менеджер пакетов **uv** (`uv add`, версии руками не пинить). Ноутбук считает, ESP32 только крутит 4 mecanum-колеса.

## Команды

```bash
distrobox enter ros2-jazzy && source /opt/ros/jazzy/setup.bash
uv run pytest -q -m "not ros"          # ядро + сценарии на мини-симуляторе (tests/sim.py)
uv run pytest -q -m ros                # replay через rosbag2_py
uv run ruff check . && uv run ruff format . && uv run ty check src tests
uv run defender check-config --config config/defender.yaml
uv run defender run --config config/defender.yaml --dry-run
```

## Архитектура

```
handler/  →  usecase/  →  services/ + gateways/  →  entities/
(ROS-нода,   (один такт     (чистая логика;        (frozen dataclass,
 replay,      защиты,        gateways — моторы      без фреймворков)
 CLI)         chassis-test)  и телеметрия за ABC)
```

- Ядро (`entities`, `services`, `usecase`) не импортирует rclpy — тестируется на любом Python.
- Через границу слоя импортируются только ABC и `get_*`-фабрика. Фабрики объявлены через `@factory` из `core/config.py` (`lru_cache(maxsize=1)` + реестр); `set_config_path()` сбрасывает все кэши — так тесты и replay получают свежие объекты.
- Конфиг читает только `main.py` и фабрики через `get_config()`; реализации получают именованные значения.
- Время в ядро передаётся явно (`snapshot.now`) — replay детерминирован.
- rclpy-контекст, издатели и сокеты открывает и закрывает handler; перед закрытием всегда шлётся стоп.

## Ловушки

- **QoS зрения — BEST_EFFORT.** Подписка с RELIABLE не получает ничего; используем `qos_profile_sensor_data`.
- **`/vision/*/vel` — мусор** (мяч до 23 м/с). Скорости считает `RegressionTracker` по позам.
- **Сторона ворот.** При пробе 2026-12-08 наш робот стоял на +X; `field.own_goal_side` проверять на поле.
- **Сигналы.** rclpy инициализируется с `SignalHandlerOptions.NO`, SIGINT/SIGTERM ставят флаг — иначе контекст закрывается до отправки стопа.
- **Python в distrobox.** Голый `python3` — pyenv-шим из `$HOME`, падает; только `uv run` или `/usr/bin/python3`.
- **Фабрики держат состояние.** `get_defend_usecase()` кэширован вместе с трекером и текущим режимом; новый прогон (replay, тест) начинается с `reset_factories()` или `set_config_path()`, иначе второй прогон стартует с хвоста первого.
- **Мяч внутри дуги.** Радиус дуги не уменьшается, а цель получает `keep_clear_of`: иначе дуга наезжает на мяч и робот закатывает его в свои ворота.
- **Шасси: `motion.drive`.** Здесь `strafe` (L298N, пары перёд/зад); в тестах — эталонный корпус первого робота (`REFERENCE`). `tank` (один драйвер, борта): вперёд-назад и поворот, к дальним целям едет носом или кормой, вдоль дуги — боком к мячу; радиус переменный, CLEAR включён. `strafe` (пары перёд/зад): только вбок и поворот, `arc.r_min == r_max`, CLEAR выключен (валидатор не пустит иначе). Второй драйвер — `holonomic`. Сценарии гоняются на всех трёх; у tank свои пороги времени и попаданий передом (research R18).
- **Задержка зрения ~0,3 с.** Кадр 9,5 к/с опаздывает на ~0,18 с, мотор ещё на ~0,06 с. Трекер компенсирует (`tracking.vision_delay_s`, `actuation_delay_s`; поза робота дочитывается по отправленным командам, `services/motion_history.py`). В тестах компенсация выключена (`REFERENCE`); полевую связь моделирует `FieldLink` в `tests/sim.py` (research R19). После смены сети или частоты зрения задержку мерить заново.
- **Predict и загрузка.** Объекты сглаживает фильтр Калмана (`tracking.filter`, research R20), робот с компенсацией предсказывается по командам. Такт считает реальное время; пауза ≥ 0,25 с = watchdog ESP32 уже остановил колёса. Стенки — пена, мяч почти не отскакивает (`field.wall_restitution`).
- **Мёртвая зона ШИМ.** `slew_per_tick` ограничивает нормированные скорости колёс до перевода в ШИМ, иначе при разгоне появляются значения внутри мёртвой зоны.

## Прошивка ESP32 (`firmware/`, фича 002)

PlatformIO-проект на C++17. `lib/wheel_core` — чистое ядро без Arduino; оно сводит колёса в каналы, проверяет свежесть, разбирает UDP и выбирает состояние светодиода. `src/` — адаптеры: LEDC, задача моторов, micro-ROS, UDP, JSON-лог. `include/config.h` читает только `main.cpp`. Подробности — `firmware/README.md`.

```bash
cd firmware
pio test -e native                  # тесты ядра на хосте
pio run -e esp32dev -t upload       # нужен include/secrets.h (копия secrets.example.h)
```

- **espressif32 8.0.0 ломает micro_ros_platformio.** Платформа закреплена на `espressif32@6.5.0` (Arduino core 2.0.14), поэтому LEDC — API 2.x (`ledcSetup`/`ledcAttachPin`).
- **`~/.platformio/penv`.** PlatformIO стоит через `uv tool`, а сборка micro-ROS активирует `penv`. Нужен симлинк `~/.platformio/penv` → `~/.local/share/uv/tools/platformio`.
- **L298N, пары перёд/зад.** A: EN 25, IN 13/14 ← `+fl,-fr`; B: EN 33, IN 27/26 ← `-rl,+rr` (знаки со стенда 2026-12-09). Робот едет вбок и крутится, `forward` гасится в ноль. Перемычки ENA/ENB снять. Борта или второй драйвер — правка только таблицы в `config.h` (и `motion.drive`).
- **venv на системном Python.** `uv venv --python /usr/bin/python3 --system-site-packages`, иначе нет rclpy и pytest падает на `lark` из плагина ROS.
- **Wi-Fi modem sleep выключен** (`WiFi.setSleep(false)` в `main.cpp`). С ним пакеты идут пачками с паузами ~260 мс, срабатывает watchdog и рвётся сессия агента. IP платы печатается в `wifi_up`, его же ставить в `output.udp.host`.
- **Выходы пишет только задача моторов.** Транспорты кладут значения в `shared_state` и будят её. Watchdog (250 мс) живёт в той же задаче и от сети не зависит.
