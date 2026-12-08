# Implementation Plan: Defender — вратарь «башня на дуге»

**Branch**: `001-defender-goalkeeper` | **Date**: 2026-12-08 | **Spec**: [spec.md](spec.md)

**Input**: Feature specification from `specs/001-defender-goalkeeper/spec.md`

## Summary

Робот-вратарь на 4 mecanum-колёсах. Логика работает на ноутбуке (fog-узел) в Python и ROS 2 Jazzy. Она получает позы мяча, робота и hitter-а соперника от системы зрения по Wi-Fi. 30 раз в секунду она выбирает режим: стоп, домой, назад в зону, перехват, возврат на дугу, тень или закрытие удара hitter-а, выбивание. Затем строит целевую позу на дуге вокруг ворот, переводит её в голономное движение (vx, vy, ω) и раскладывает на 4 значения ШИМ. ШИМ уходит на ESP32 через micro-ROS (4 топика `Int32`); запасной вариант — UDP. Архитектура взята из house-шаблона `fastapi-service-init`, но без FastAPI и БД: чистое ядро (entities → services → usecase) отделено от ROS-адаптеров. Поэтому ту же логику можно прогнать оффлайн на rosbag и проверить синтетическими сценариями.

## Technical Context

**Language/Version**: Python 3.12 (системный `/usr/bin/python3` в distrobox `ros2-jazzy`, Ubuntu 24.04; под эту версию собран rclpy)

**Primary Dependencies**: rclpy, rosbag2_py, `geometry_msgs`/`std_msgs` (apt, ROS 2 Jazzy); pydantic v2 и PyYAML (`uv add`); на ESP32 — micro-ROS (вне репозитория, прошивка команды)

**Storage**: нет; YAML-конфиг, rosbag (mcap) для записей, JSONL для результатов replay

**Testing**: pytest (ядро и сценарии на мини-симуляторе — без ROS; replay-тест с маркером `ros`), ruff, ty

**Target Platform**: Linux-ноутбук (Arch), distrobox `ros2-jazzy`; ESP32 по Wi-Fi в одной сети с машиной зрения

**Project Type**: одна ROS 2-нода и CLI (`defender run | replay | chassis-test | check-config`)

**Performance Goals**: такт управления ≥ 30 Гц (FR, SC-005); вычисление одного такта ≪ 33 мс (цель < 2 мс на чистом Python)

**Constraints**: зрение ~27 Гц с разрывами до 0,47 с, QoS BEST_EFFORT; сырые `/vel` непригодны; стоп моторов при потере позы ≤ timeout + 1 такт; ESP32 watchdog 250 мс; детерминированный replay

**Scale/Scope**: один робот, ~8 режимов, ~1,5–2 тыс. строк Python

Все неизвестные закрыты в [research.md](research.md); открытым остаётся только физическое измерение поля, его делают по quickstart шаг 2.

## Constitution Check

*GATE: Must pass before Phase 0 research. Re-check after Phase 1 design.*

`.specify/memory/constitution.md` проекта пока не заполнена. Как гейты взяты принципы house-конституции пользователя (из `fastapi-service-init`), адаптированные к роботу, плюс принцип безопасности из спеки.

| # | Принцип | Как выполняется | До | После дизайна |
|---|---|---|---|---|
| I | Слои, импорты внутрь | `handler → usecase → services + gateways → entities`; ядро без rclpy; через границу — только ABC и `get_*` | ✅ | ✅ |
| II | Конфиг только в composition root | `main.py` задаёт путь, `get_config()` загружает и валидирует; читают его только `get_*`-фабрики, сервисы получают именованные значения | ✅ | ✅ |
| III | Швы = ABC + кэшируемые фабрики | `Tracker`, `ModeSelector`, `MotionController`, `WheelMixer`, `CommandSink`, `TelemetrySink`; фабрики `get_*()` без аргументов, `@lru_cache(maxsize=1)`; тесты создают реализации напрямую | ✅ | ✅ |
| IV | Объект, а не набор полей | `tick(snapshot: WorldSnapshot) -> Decision` | ✅ | ✅ |
| V | Ресурсами владеет жизненный цикл | rclpy context, publishers и UDP-сокет открывает `handler/ros_node.py`, закрывает в `finally` после отправки стопа | ✅ | ✅ |
| VI | Мало комментариев, docstring — «почему» | в коде; объяснения — в README и спеках | ✅ | ✅ |
| S | Безопасный отказ (из спеки) | стоп при старте, таймауте позы, исключении, завершении; heartbeat-команды; watchdog на ESP32 | ✅ | ✅ |

Нарушений нет, раздел Complexity Tracking не нужен. Отклонение от шаблона (нет FastAPI, БД, Docker, HTTP-конвенций) — это не нарушение принципов, а неприменимость: подробнее в research R3.

## Project Structure

### Documentation (this feature)

```text
specs/001-defender-goalkeeper/
├── spec.md
├── plan.md              # этот файл
├── research.md          # Phase 0
├── data-model.md        # Phase 1
├── quickstart.md        # Phase 1
├── contracts/
│   ├── ros-topics.md    # входы/выходы ROS 2, QoS
│   ├── esp32-command.md # семантика ШИМ, micro-ROS / UDP, watchdog
│   ├── config.md        # схема YAML + валидаторы
│   ├── cli.md           # команды defender
│   └── decision-log.md  # JSONL replay и /defender/state
├── checklists/requirements.md
└── tasks.md             # /speckit-tasks
```

### Source Code (repository root)

```text
amr-final/
├── pyproject.toml                 # uv; requires-python >=3.12; script defender = defender.main:cli
├── .python-version                # 3.12
├── CLAUDE.md                      # карта репозитория (house style)
├── README.md
├── config/
│   └── defender.yaml              # contracts/config.md
├── src/defender/
│   ├── main.py                    # composition root: argparse, load config, logging, dispatch
│   ├── core/
│   │   ├── config.py              # pydantic DefenderConfig + load_config(path)
│   │   └── logging.py             # JSON lines в stdout
│   ├── entities/
│   │   ├── geometry.py            # Vec2, Pose
│   │   ├── world.py               # TrackedObject, WorldSnapshot
│   │   ├── field.py               # FieldGeometry, Arc
│   │   └── decision.py            # Mode, ClearPhase, ModeState, Target, BodyTwist, WheelCommand, Decision
│   ├── services/
│   │   ├── geometry.py            # углы, пересечения луча/окружности/отрезка
│   │   ├── field_model.py         # разрешённая область, clamp, наша зона, створ
│   │   ├── arc.py                 # радиус от мяча, тень, рабочая часть, ближайшая точка
│   │   ├── tracker.py             # Tracker ABC + RegressionTracker (R6) + body offset
│   │   ├── predictor.py           # траектория мяча → линия ворот/дуга, время, достижимость
│   │   ├── behaviors.py           # цель для каждого режима
│   │   ├── mode_selector.py       # ModeSelector ABC + приоритеты, гистерезис, dwell (R8)
│   │   ├── motion.py              # MotionController: цель → BodyTwist (R9)
│   │   └── mecanum.py             # WheelMixer: BodyTwist → WheelCommand (R10)
│   ├── usecase/
│   │   ├── defend.py              # DefendUseCase.tick(snapshot) -> Decision
│   │   └── chassis_test.py        # паттерны FR-029b
│   ├── gateways/
│   │   ├── command_sink.py        # CommandSink ABC + get_command_sink(transport)
│   │   ├── ros_command_sink.py    # 4 × Int32 publishers
│   │   ├── udp_command_sink.py    # fallback "D seq fl fr rl rr"
│   │   ├── null_command_sink.py   # replay / --dry-run
│   │   └── telemetry.py           # TelemetrySink ABC: JSON-лог, /defender/state, /defender/target, JSONL-файл
│   └── handler/
│       ├── ros_node.py            # подписки (sensor QoS) → Tracker; таймер 30 Гц → usecase → sinks; стоп в finally
│       ├── replay.py              # rosbag2_py → Tracker по времени bag → usecase → JSONL
│       └── chassis.py             # CLI chassis-test поверх ros_node-публикаторов
└── tests/
    ├── conftest.py                # фабрика конфига для тестов
    ├── sim.py                     # мини-симулятор: мяч с постоянной скоростью, робот интегрирует BodyTwist
    ├── unit/                      # geometry, arc, tracker, predictor, mode_selector, motion, mecanum, config
    ├── scenario/                  # приёмочные сценарии US1–US6 на sim (quickstart шаг 1)
    └── ros/                       # @pytest.mark.ros: replay маленькой записи, детерминизм
```

**Structure Decision**: один пакет `defender`, расположенный в `src/`, со слоями из house-шаблона. В роли `repos/` выступают `gateways/` (внешний I/O за ABC). Каталог `handler/` содержит ROS-ноду, replay и CLI вместо HTTP-эндпоинтов. Ядро (`entities`, `services`, `usecase`) не импортирует ROS, поэтому его тесты выполняются где угодно.

## Ключевые потоки

**Live такт** (`handler/ros_node.py`, 30 Гц):
1. Колбэки подписок кладут кадры в `Tracker` с временем приёма.
2. Таймер берёт снимок `tracker.snapshot(now)`.
3. Вызывается `DefendUseCase.tick(snapshot)`, получается `Decision`.
4. `CommandSink.send(decision.wheels)` отправляет команды, `TelemetrySink.emit(decision)` — телеметрию.
5. Исключение в такте, SIGINT или SIGTERM приводят к `send(STOP)` × `stop_repeats` и закрытию ресурсов.

**Внутри tick**:
1. `ModeSelector.select(snapshot, state)` возвращает `(mode, reason)`.
2. `behaviors.target_for(mode, snapshot)` возвращает `Target`.
3. `field_model.clamp(target)` ограничивает цель (FR-011).
4. `MotionController.command(robot, target, dt)` возвращает `BodyTwist`.
5. `WheelMixer.mix(twist)` возвращает `WheelCommand`.
6. В `STOP` `WheelCommand` всегда нулевой, независимо от шагов 2–5.

**Replay**: `rosbag2_py.SequentialReader` по топикам `/vision/*` выдаёт сообщения в порядке записи, и они идут в тот же `Tracker` с временем из bag. Перед каждым сообщением прогоняются все такты 1/30 с, которые наступили к его времени. Решения пишутся в JSONL, команды уходят в `NullCommandSink`.

## Подготовка репозитория (до /speckit-implement)

1. `git init -b main` в `amr-final`: сейчас каталог входит в домашний dotfiles-репозиторий (research R15).
2. Конституция пишется во время реализации (задача T006): house-конституция `fastapi-service-init`, адаптированная к слоям из таблицы выше, плюс принцип безопасного отказа.
3. `uv init`-каркас по структуре выше, затем `uv venv --python /usr/bin/python3 --system-site-packages`, `uv add pydantic pyyaml`, `uv add --dev pytest ruff ty`.

## Риски

| Риск | Что делаем |
|---|---|
| Наши ворота на +X, а не на −X (наблюдение R7) | `own_goal_side` обязателен; quickstart шаг 2 перед моторами |
| Разрывы зрения 0,47 с близки к таймауту 0,5 с → ложные стопы | таймауты в конфиге; на поле подобрать по `ros2 topic hz` |
| Меканум проскальзывает на мягком покрытии | обратная связь по позе; отдельные пределы скорости вбок |
| Задержка Wi-Fi → ESP32 | heartbeat 30 Гц + watchdog 250 мс; RELIABLE depth 1 |
| Прошивка ESP32 не на micro-ROS | `UdpCommandSink`, переключение в конфиге |

## Complexity Tracking

Не требуется: нарушений Constitution Check нет.
