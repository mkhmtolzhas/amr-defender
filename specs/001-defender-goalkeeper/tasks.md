---

description: "Task list for 001-defender-goalkeeper"
---

# Tasks: Defender — вратарь «башня на дуге»

**Input**: Design documents from `specs/001-defender-goalkeeper/`

**Prerequisites**: plan.md, spec.md, research.md, data-model.md, contracts/, quickstart.md

**Tests**: нужны. Спека требует синтетических сценариев и оффлайн-прогона (FR-032, FR-033), quickstart шаг 1 перечисляет сценарные тесты. Тесты истории пишутся первыми и должны падать до реализации.

**Organization**: задачи сгруппированы по user story из spec.md (US1–US6) в порядке приоритета.

## Format: `[ID] [P?] [Story] Description`

- **[P]**: можно делать параллельно (разные файлы, нет зависимости от незавершённых задач)
- **[Story]**: к какой истории относится задача (US1…US6)

## Path Conventions

Один проект: `src/defender/`, `tests/`, `config/` в корне `amr-final/` (plan.md → Project Structure). Слои: `handler → usecase → services + gateways → entities`. Через границу слоя импортируются только ABC и `get_*`-фабрика, конфиг читается только в composition root (plan.md → Constitution Check). Фабрики `get_*()` — без аргументов, `@lru_cache(maxsize=1)`; читают `get_config()` и передают в конструктор реализации именованные значения. Тесты создают реализации напрямую. Комментарии минимальны, docstring — только «почему». Все команды выполняются в distrobox `ros2-jazzy` после `source /opt/ros/jazzy/setup.bash`, через `uv run` (не голый `python3`, research R2).

---

## Phase 1: Setup (Shared Infrastructure)

**Purpose**: репозиторий, окружение, каркас пакета

- [X] T001 Выполнить `git init -b main` в `amr-final/` и добавить `.gitignore` (`.venv/`, `__pycache__/`, `bags/`, `*.jsonl`, `.claude/settings.local.json`) в `.gitignore` (research R15)
- [X] T002 Создать `pyproject.toml` (имя `defender`, `requires-python = ">=3.12"`, src-layout, script `defender = "defender.main:cli"`, pytest-маркер `ros`, настройки ruff и ty) и `.python-version` = `3.12`. Затем `uv venv --python /usr/bin/python3 --system-site-packages`, `uv add pydantic pyyaml`, `uv add --dev pytest ruff ty` (research R2)
- [X] T003 [P] Создать пустые пакеты с `__init__.py`: `src/defender/{core,entities,services,usecase,gateways,handler}/`, `tests/{unit,scenario,ros}/` по plan.md → Source Code
- [X] T004 [P] Создать `config/defender.yaml` дословно по примеру из `contracts/config.md`
- [X] T005 [P] Создать `CLAUDE.md` (карта репозитория: слои, команды, ловушки: BEST_EFFORT QoS, `/usr/bin/python3` в distrobox, сторона ворот) и `README.md` (запуск по quickstart.md) в корне проекта
- [X] T006 [P] Написать `.specify/memory/constitution.md` на основе house-конституции `~/.claude/skills/fastapi-service-init/assets/template/.specify/memory/constitution.md`, адаптированной к проекту:
  - слои `handler → usecase → services + gateways → entities`; через границу — только ABC и `get_*`;
  - конфиг читают только `main.py` и `get_*`-фабрики через `get_config()`;
  - швы — ABC с `raise NotImplementedError()` + `@lru_cache(maxsize=1)` `get_*()`;
  - объект вместо набора полей (`tick(snapshot)`);
  - ресурсами (rclpy, сокеты) владеет жизненный цикл handler-а;
  - редкие комментарии, docstring — только «почему»;
  - плюс принцип безопасного отказа: стоп при старте, таймауте позы, ошибке, завершении;
  - FastAPI/SQL/HTTP-специфику убрать.

---

## Phase 2: Foundational (Blocking Prerequisites)

**Purpose**: словарь сущностей, конфиг, геометрия, трекер, движение, раскладка на колёса, каркас такта и ноды — всё, на что опираются все истории

**⚠️ CRITICAL**: работа над историями начинается только после этой фазы

### Сущности и конфиг

- [X] T007 [P] Реализовать `Vec2` и `Pose` в `src/defender/entities/geometry.py` (`@dataclass(kw_only=True, frozen=True)`, без импортов фреймворков); `Pose.theta` нормируется по data-model.md `Pose.theta`
- [X] T008 [P] Реализовать `TrackedObject` и `WorldSnapshot` в `src/defender/entities/world.py`; правило свежести — по data-model.md `TrackedObject.stamp` и `TrackedObject.valid`
- [X] T009 [P] Реализовать `FieldGeometry` и `Arc` с производными `goal_center`, `posts`, `inward` в `src/defender/entities/field.py` по data-model.md `FieldGeometry.length`, `FieldGeometry.width`, `FieldGeometry.own_goal_side`, `FieldGeometry.goal_width`, `FieldGeometry.wall_margin`, `FieldGeometry.post_margin`, `FieldGeometry.robot_radius`, `FieldGeometry.defense_zone_depth`, `Arc.r_min`, `Arc.r_max`, `Arc.lateral_limit`
- [X] T010 [P] Реализовать `Mode`, `ClearPhase`, `ModeState`, `Target`, `BodyTwist`, `WheelCommand` (с `WheelCommand.STOP`) и `Decision` в `src/defender/entities/decision.py`. Значения enum — по data-model.md `Mode`, границы колёс — по data-model.md `WheelCommand.fl`/`fr`/`rl`/`rr`, `Decision.target` = `None` в `STOP`
- [X] T011 Реализовать pydantic-модели `DefenderConfig` (`extra="forbid"`) , `load_config(path)` со всеми валидаторами из `contracts/config.md` и кэшируемый `get_config()` (путь задаёт только `main.py` через `set_config_path`) в `src/defender/core/config.py`
- [X] T012 [P] Реализовать JSON-логирование одной строкой в stdout (`configure_logging(level)`) в `src/defender/core/logging.py`
- [X] T013 [P] Unit-тесты конфига: пример из `contracts/config.md` загружается; каждое нарушение валидатора (`r_min > r_max`, `v_exit ≥ v_enter`, `own_goal_side = 0`, неизвестный ключ) отвергается. Файл `tests/unit/test_config.py`
- [X] T014 [P] Фабрика тестового конфига и сущностей поля (`make_config(**overrides)`, `make_field()`) в `tests/conftest.py`

### Чистая логика, общая для всех историй

- [X] T015 [P] Реализовать геометрию в `src/defender/services/geometry.py`: `wrap_angle`, `angle_to`, пересечение луча с окружностью, луча с отрезком (линия ворот), ближайшая точка на отрезке. Плюс unit-тесты в `tests/unit/test_geometry.py`
- [X] T016 [P] Реализовать `Tracker` ABC и `RegressionTracker` в `src/defender/services/tracker.py` (research R6):
  - приём кадра с временем приёма;
  - отсев NaN/inf, кадров вне поля + `invalid_margin` и скачков быстрее `max_plausible_speed` (data-model.md `TrackedObject.valid`);
  - регрессия по окну `window_s` + EMA; unwrap угла;
  - перенос синего круга в центр корпуса по `body_offset` и `heading_offset` (FR-002, FR-003);
  - `snapshot(now)` с экстраполяцией не дальше `max_extrapolation_s`;
  - фабрика `get_tracker()`.
- [X] T017 [P] Unit-тесты трекера в `tests/unit/test_tracker.py`: постоянная скорость восстанавливается при шуме ±1 см; одиночный выброс не меняет скорость больше чем на 10 %; разрыв угла ±π не даёт всплеска ω; смещение корпуса применяется вдоль θ
- [X] T018 [P] Реализовать `MotionController` ABC и `HolonomicController` в `src/defender/services/motion.py` (research R9):
  - P по положению с насыщением и ограничением ускорения `a_max`;
  - режим `follow_arc`: касательная + радиальная коррекция;
  - перевод в систему корпуса с пределами `v_max_forward` / `v_max_lateral`;
  - PD по углу с `heading_deadband`;
  - `hold_position` — только поворот;
  - фабрика `get_motion_controller()`.
- [X] T019 [P] Реализовать `WheelMixer` ABC и `MecanumMixer` в `src/defender/services/mecanum.py` (research R10):
  - формулы X-схемы;
  - нормировка по max|w| (FR-029a);
  - ограничение изменения за такт `slew_per_tick` — в нормированном пространстве |w| **до** перевода в ШИМ;
  - затем мёртвая зона, `epsilon`, `invert`, `trim`;
  - результат всегда в границах data-model.md `WheelCommand.fl`/`fr`/`rl`/`rr` (0 или |·| ≥ deadzone), в том числе при разгоне с нуля;
  - фабрика `get_wheel_mixer()`.
- [X] T020 [P] Unit-тесты в `tests/unit/test_motion.py` и `tests/unit/test_mecanum.py`:
  - «вперёд» → все колёса > 0; «влево» → fl, rr < 0 и fr, rl > 0; «поворот против часовой» → fl, rl < 0 и fr, rr > 0;
  - насыщение сохраняет пропорции;
  - |pwm| в (0, deadzone) не выдаётся, в том числе при разгоне с нуля под ограничением `slew_per_tick`;
  - ошибка угла около ±π → поворот в ближайшую сторону, без смены знака ω от шума;
  - внутри `heading_deadband` ω = 0;
  - при `follow_arc` расстояние до окружности не растёт.
- [X] T021 Реализовать каркас `ModeSelector` ABC и `PriorityModeSelector` в `src/defender/services/mode_selector.py`:
  - список правил (вход, выход, приоритет, вытесняет ли сразу) вычисляется сверху вниз;
  - `min_dwell_s`; режим держится до своего условия выхода;
  - причина перехода пишется в data-model.md `ModeState.reason`;
  - стартовый набор правил — только `STOP` и запасной `SHADOW`-заглушка «стоять на месте»;
  - фабрика `get_mode_selector()`.
- [X] T022 Создать заготовки, на которые опирается `tick`:
  - `src/defender/services/behaviors.py`: `target_for(mode, snapshot, state)`; `STOP` → `None`; заглушка `SHADOW` — текущая поза, нос на мяч;
  - `src/defender/services/field_model.py`: `clamp(target)` пока без ограничений;
  - фабрики `get_behaviors()` и `get_field_model()`;
  - истории US1–US6 дорабатывают эти файлы.
- [X] T023 Реализовать `DefendUseCase.tick(snapshot) -> Decision` в `src/defender/usecase/defend.py` по plan.md → «Внутри tick»: селектор → поведение → clamp → контроллер → микшер; в `STOP` колёса всегда `WheelCommand.STOP`. Поведения и clamp получает через фабрики.

### Шлюзы, точки входа, тестовый симулятор

- [X] T024 [P] Реализовать `CommandSink` ABC (`send(WheelCommand)`, `close()`), `NullCommandSink`, фабрики `get_command_sink()` (по `output.transport`) и `get_null_command_sink()` в `src/defender/gateways/command_sink.py` и `src/defender/gateways/null_command_sink.py`
- [X] T025 [P] Реализовать `TelemetrySink` ABC и `JsonLogTelemetry` в `src/defender/gateways/telemetry.py`:
  - сериализация `Decision` в строку по `contracts/decision-log.md` (фиксированный порядок ключей, округление до 4 знаков);
  - переходы — всегда, статус — не чаще `log.status_hz`.
- [X] T026 Реализовать ROS-ноду в `src/defender/handler/ros_node.py`:
  - подписки на 3 топика `/vision/*/pose` с `qos_profile_sensor_data` (`*/vel` — мусор, не подписываемся) (contracts/ros-topics.md → Входы) с подачей кадров в `Tracker`;
  - таймер `loop.rate_hz`, на каждом такте `DefendUseCase.tick`, затем `CommandSink` и `TelemetrySink`;
  - rclpy и ресурсы открываются и закрываются в одной функции `run(...)`.
- [X] T027 Реализовать composition root `src/defender/main.py`:
  - argparse-команды `run [--dry-run]`, `check-config`, заглушки `replay`, `chassis-test` по `contracts/cli.md`; флаг `--dry-run` только передаётся в handler, подмену шлюза делает handler (US1);
  - `set_config_path`, проверка конфига при старте, `configure_logging`;
  - коды выхода 0/1/2; `check-config` печатает производную геометрию.
- [X] T028 [P] Мини-симулятор в `tests/sim.py`:
  - мяч с постоянной скоростью и остановкой у борта;
  - робот интегрирует `BodyTwist` (поворот в мировую систему);
  - hitter — статичная поза;
  - шаг 1/30 с, пропуски кадров по маске;
  - контакт мяча с роботом: мяч ближе `robot.radius` + радиус мяча → фиксируются момент и угол прихода относительно переда (для SC-001), мяч отражается от корпуса и получает скорость робота (для толчка при выбивании);
  - функция `run_scenario(...) -> list[Decision]`.

**Checkpoint**: `uv run pytest -q -m "not ros"`, `uv run ruff check .`, `uv run ty check src tests` зелёные; `uv run defender check-config --config config/defender.yaml` печатает геометрию.

---

## Phase 3: User Story 1 — Безопасная остановка и удержание в разрешённой зоне (Priority: P1) 🎯 MVP

**Goal**: без свежей позы робота моторы стоят; при завершении или ошибке шлётся стоп; цель никогда не выходит за штанги, линию ворот и борта; робот вне зоны возвращается внутрь; колёса управляются через 4 топика; шасси можно проверить.

**Independent Test**: quickstart шаги 3–4: `run --dry-run` без зрения → `STOP`; оборвать зрение → `STOP` с `pose_timeout`; `chassis-test` для `forward`, `left`, `rotate`, `wheel:*`; сценарии US1 в `tests/scenario/test_us1_safety.py`.

### Tests for User Story 1 ⚠️

- [X] T029 [P] [US1] Сценарные тесты в `tests/scenario/test_us1_safety.py`:
  - до первой позы все такты `STOP` с нулевыми колёсами (US1-1);
  - обрыв позы → `STOP` не позже `timeouts.robot_pose_s` + 1 такт (US1-2, SC-003);
  - цель у дальнего борта не выходит за линию штанги (US1-3, SC-002);
  - робот, поставленный за линию ворот, получает `RETURN_INSIDE` и нарушение не растёт.
- [X] T030 [P] [US1] Unit-тесты `field_model` в `tests/unit/test_field_model.py`: clamp по data-model.md `Target.position` и `Arc.lateral_limit`; попадание в «нашу зону»; проверка «внутри с гистерезисом»
- [X] T031 [P] [US1] Тест жизненного цикла в `tests/unit/test_lifecycle.py`: при исключении в `tick` и при остановке runner-а шлюз получает `WheelCommand.STOP` `output.stop_repeats` раз (фейковый `CommandSink`, без rclpy)

### Implementation for User Story 1

- [X] T032 [US1] Дополнить заготовку `src/defender/services/field_model.py`:
  - разрешённая область по data-model.md `FieldGeometry.wall_margin`, `FieldGeometry.robot_radius`, `FieldGeometry.goal_width`, `FieldGeometry.post_margin`;
  - `clamp(target)` по data-model.md `Target.position`;
  - `is_inside(pose, hysteresis)`; `in_defense_zone(point)` по data-model.md `FieldGeometry.defense_zone_depth`; `goal_mouth()`.
- [X] T033 [US1] Добавить в `PriorityModeSelector` правила `STOP` (вход и выход по data-model.md `Mode` → `STOP`, `stop_release_s`) и `RETURN_INSIDE` (вход и выход по data-model.md `Mode` → `RETURN_INSIDE`, `inside_hysteresis`) в `src/defender/services/mode_selector.py`
- [X] T034 [US1] Реализовать поведения `STOP` (цели нет) и `RETURN_INSIDE` (ближайшая точка разрешённой области, нос на мяч, если мяч свежий) в `src/defender/services/behaviors.py`; тестом проверить, что `src/defender/usecase/defend.py` применяет `field_model.clamp` к каждой цели
- [X] T035 [P] [US1] Реализовать `RosCommandSink` в `src/defender/gateways/ros_command_sink.py`: 4 издателя `std_msgs/Int32` на `{output.topic_prefix}{fl,fr,rl,rr}` с QoS RELIABLE depth 1 (contracts/ros-topics.md → Выходы); публикация на каждом такте, включая нули
- [X] T036 [P] [US1] Реализовать `UdpCommandSink` (`D <seq> <fl> <fr> <rl> <rr>\n`, растущий `seq`) в `src/defender/gateways/udp_command_sink.py` по contracts/esp32-command.md → Транспорт B; подключить в `get_command_sink`
- [X] T037 [US1] Безопасный жизненный цикл в `src/defender/handler/ros_node.py`:
  - стоп × `stop_repeats` при SIGINT/SIGTERM и при исключении в такте (такт логирует ошибку и шлёт стоп, нода продолжает работать);
  - закрытие шлюзов в `finally`;
  - `--dry-run` подменяет шлюз на `get_null_command_sink()`;
  - контроль такта (SC-005): период между тактами > 1,5/`rate_hz` → WARN `tick_overrun`; раз в 10 с INFO с фактической частотой.
- [X] T038 [US1] Реализовать `ChassisTestUseCase` (паттерны `forward`, `left`, `rotate`, `wheel:<fl|fr|rl|rr>` → `BodyTwist` или прямой `WheelCommand`) в `src/defender/usecase/chassis_test.py` и CLI-обработчик `chassis-test` (`--pwm`, `--duration`, затем стоп) в `src/defender/handler/chassis.py` и `src/defender/main.py` (FR-029b, contracts/cli.md)

**Checkpoint**: робот на поле стоит до появления позы, встаёт при обрыве зрения, шасси проверено (quickstart шаги 3–4).

---

## Phase 4: User Story 2 — Тень на дуге и постоянный взгляд на мяч (Priority: P1)

**Goal**: робот стоит в точке тени на дуге переменного радиуса, едет вдоль дуги и всё время смотрит на мяч; если мяч не виден — центр дуги, нос в поле.

**Independent Test**: `tests/scenario/test_us2_shadow.py`; на поле — катать мяч рукой при `run --dry-run`, затем с моторами (quickstart шаг 3).

### Tests for User Story 2 ⚠️

- [X] T039 [P] [US2] Unit-тесты дуги в `tests/unit/test_arc.py`:
  - радиус монотонен по расстоянию и лежит в границах data-model.md `Arc.radius`;
  - тень лежит на линии «мяч → центр ворот»;
  - рабочая часть обрезает по data-model.md `Arc.lateral_limit`;
  - вырожденный случай «мяч в центре ворот».
- [X] T040 [P] [US2] Сценарные тесты в `tests/scenario/test_us2_shadow.py`:
  - неподвижный мяч → за 1,5 с в тени с ошибкой угла ≤ `heading_deadband` (US2-1, SC-006);
  - мяч смещается вбок → робот едет по дуге без выхода с неё дальше `off_arc_exit` и с ошибкой угла ≤ допуска (US2-2);
  - радиус меняется монотонно (US2-3);
  - мяч пропал → `HOME`, центр дуги, нос в `inward` (US2-4);
  - мяч за линией ворот → робот остаётся на дуге;
  - мяч внутри дуги (ближе к центру ворот, чем радиус + `robot.radius`) → робот не встаёт за мячом и ни в одном такте не толкает мяч к воротам (spec Edge Cases, FR-015).

### Implementation for User Story 2

- [X] T041 [P] [US2] Реализовать `src/defender/services/arc.py`:
  - радиус от расстояния мяча с EMA — по data-model.md `Arc.radius`, `Arc.r_min`, `Arc.r_max`;
  - `point_at`, `shadow`, `intersect_ray`, `clamp_to_working_part` — по data-model.md `Arc.lateral_limit`;
  - `nearest`, `distance_from`.
- [X] T042 [US2] Реализовать поведения `SHADOW` (тень, `heading` на мяч, `follow_arc=True`, при вырожденной линии — последняя валидная цель; мяч внутри дуги — правило data-model.md `Arc.radius` «мяч внутри дуги»: `hold_position`, движение к мячу запрещено) и `HOME` (центр дуги, heading = `inward`) в `src/defender/services/behaviors.py`
- [X] T043 [US2] Заменить заглушку `SHADOW` реальным правилом и добавить правило `HOME` (вход и выход по data-model.md `Mode` → `HOME`, `ball_reacquire_s`) в `src/defender/services/mode_selector.py`
- [X] T044 [US2] Передавать текущий радиус дуги из `arc` в `DefendUseCase` и в `Decision`/телеметрию (`target` с `follow_arc`) в `src/defender/usecase/defend.py`

**Checkpoint**: US1 + US2 дают рабочего вратаря-«тень» (MVP для игры).

---

## Phase 5: User Story 3 — Перехват удара по воротам (Priority: P1)

**Goal**: быстрый мяч, летящий в створ, перехватывается в точке пересечения траектории с дугой; если до неё не успеть — робот только доворачивается.

**Independent Test**: `tests/scenario/test_us3_intercept.py`; на поле — 20 прямых ударов (quickstart шаг 5, SC-001).

### Tests for User Story 3 ⚠️

- [X] T045 [P] [US3] Unit-тесты предиктора в `tests/unit/test_predictor.py`: точка пересечения с линией ворот и с дугой; «мимо створа ± `post_margin`»; мяч от ворот → нет угрозы; время прихода и оценка достижимости
- [X] T046 [P] [US3] Сценарные тесты в `tests/scenario/test_us3_intercept.py`:
  - 20 прямых ударов со скоростями 0,3–1,0 м/с из разных точек → ≥ 18 контактов в секторе ±30° от переда по модели контакта из `tests/sim.py` (US3-1, SC-001);
  - удар мимо створа → нет `INTERCEPT` (US3-2);
  - недостижимая точка → `hold_position` и доворот (US3-3);
  - мяч остановился → выход без циклов A→B→A (US3-4);
  - шумная скорость с выбросами → нет ложного `INTERCEPT` (SC-004).

### Implementation for User Story 3

- [X] T047 [P] [US3] Реализовать `src/defender/services/predictor.py`:
  - линейный прогноз траектории на `intercept.horizon_s`;
  - пересечение с линией ворот в створе ± запас;
  - пересечение с дугой; время прихода мяча;
  - оценка времени робота по `v_max_*`; признак достижимости.
- [X] T048 [US3] Реализовать поведение `INTERCEPT` в `src/defender/services/behaviors.py`: радиус дуги фиксируется на входе в режим и не меняется до выхода (data-model.md `Arc.radius`); точка пересечения на дуге, нос на мяч; если недостижима — `hold_position=True`, heading на мяч (FR-019, FR-020)
- [X] T049 [US3] Добавить правило `INTERCEPT` в `src/defender/services/mode_selector.py`: вход и выход с гистерезисом по data-model.md `Mode` → `INTERCEPT` (`v_enter`, `v_exit`, `post_margin_exit`); вытесняет сразу

**Checkpoint**: удары по воротам приходят в перед (SC-001) в симуляторе и на поле.

---

## Phase 6: User Story 4 — Возврат на дугу после сбивания (Priority: P2)

**Goal**: робот, сдвинутый с дуги, возвращается на ближайшую допустимую точку и одновременно доворачивается к мячу; перехват важнее.

**Independent Test**: `tests/scenario/test_us4_recover.py`; на поле — сдвинуть робота рукой.

### Tests for User Story 4 ⚠️

- [X] T050 [P] [US4] Сценарные тесты в `tests/scenario/test_us4_recover.py`:
  - сдвиг вперёд, вбок и к воротам → `RECOVER`, затем `SHADOW`, с ошибкой угла в конце ≤ допуска (US4-1);
  - удар во время возврата → `INTERCEPT` (US4-2);
  - робот в воротах → маршрут не увеличивает нарушение (US4-3).

### Implementation for User Story 4

- [X] T051 [US4] Реализовать поведение `RECOVER` (ближайшая точка рабочей части дуги, heading на мяч, без `follow_arc`) в `src/defender/services/behaviors.py`
- [X] T052 [US4] Добавить правило `RECOVER` в `src/defender/services/mode_selector.py`: вход и выход по data-model.md `Mode` → `RECOVER` (`off_arc_enter`, `off_arc_exit`), приоритет ниже `INTERCEPT`

**Checkpoint**: робот восстанавливает позицию после контактов.

---

## Phase 7: User Story 5 — Закрытие удара hitter-а соперника (Priority: P2)

**Goal**: когда мяч у hitter-а и тот направлен в створ, робот закрывает линию его удара.

**Independent Test**: `tests/scenario/test_us5_hitter.py`; на поле — поставить hitter-а с мячом под разными углами.

### Tests for User Story 5 ⚠️

- [X] T053 [P] [US5] Сценарные тесты в `tests/scenario/test_us5_hitter.py`:
  - hitter с мячом направлен в створ → `BLOCK_HITTER`, цель на линии удара (US5-1);
  - направлен мимо → `SHADOW` (US5-2);
  - hitter плавно поворачивается → цель следует без дребезга режимов (US5-3);
  - hitter устарел → `SHADOW`.

### Implementation for User Story 5

- [X] T054 [US5] Реализовать поведение `BLOCK_HITTER` в `src/defender/services/behaviors.py`: луч из мяча по `hitter.theta` → пересечение с дугой через `arc.intersect_ray`, рабочая часть, нос на мяч (FR-024)
- [X] T055 [US5] Добавить правило `BLOCK_HITTER` в `src/defender/services/mode_selector.py`: вход и выход по data-model.md `Mode` → `BLOCK_HITTER` (`possession_enter`, `possession_exit`, луч в створ); свежесть hitter-а — по data-model.md `TrackedObject.stamp` с `timeouts.hitter_s`

**Checkpoint**: удары hitter-а с близкой дистанции закрываются заранее.

---

## Phase 8: User Story 6 — Выбивание мяча из нашей зоны (Priority: P3)

**Goal**: медленный мяч в нашей зоне при далёком hitter-е выталкивается от ворот к ближнему борту; затем робот отходит на дугу, не отворачиваясь.

**Independent Test**: `tests/scenario/test_us6_clear.py`; на поле — мяч в зоне без hitter-а и с hitter-ом рядом.

### Tests for User Story 6 ⚠️

- [X] T056 [P] [US6] Сценарные тесты в `tests/scenario/test_us6_clear.py`:
  - мяч стоит в зоне, hitter далеко → `CLEAR` `APPROACH → PUSH → RETREAT`, мяч уходит от ворот к ближнему борту (US6-1, US6-2);
  - hitter подъезжает или начинается удар → прерывание (US6-3);
  - мяч между роботом и воротами → `CLEAR` не включается, и мяч ни в одном такте не толкается к воротам (US6-4);
  - hitter устарел при `allow_without_hitter: false` → нет `CLEAR`.

### Implementation for User Story 6

- [X] T057 [US6] Реализовать поведение `CLEAR` с подфазами по data-model.md `ModeState.clear_phase` в `src/defender/services/behaviors.py`:
  - `APPROACH` — точка за мячом со стороны ворот, обход мяча без касания;
  - `PUSH` — на `push_distance` через мяч в направлении «от ворот к ближнему борту»;
  - `RETREAT` — ближайшая точка дуги, нос на мяч;
  - проверка «можно подойти со стороны ворот».
- [X] T058 [US6] Добавить правило `CLEAR` в `src/defender/services/mode_selector.py`: вход и выход по data-model.md `Mode` → `CLEAR` (`v_max`, `hitter_min`, `hitter_abort`, `allow_without_hitter`, `arm_s`, `timeout_s`, `enabled`), самый низкий приоритет, переходы подфаз

**Checkpoint**: все 6 историй работают в симуляторе.

---

## Phase 9: Оффлайн-прогон и телеметрия (FR-031, FR-032) — cross-cutting

**Purpose**: replay записей, ROS-телеметрия; зависит от Phase 2 и US1, полезнее всего после US3

- [X] T059 [P] Публикация `/defender/state` (`std_msgs/String`, JSON по contracts/decision-log.md) и `/defender/target` (`Pose2D`) по флагам `telemetry.*` в `src/defender/gateways/telemetry.py` (`RosTelemetry`) и подключение в `src/defender/handler/ros_node.py`
- [X] T060 Реализовать `replay` в `src/defender/handler/replay.py` (research R12):
  - `rosbag2_py.SequentialReader` (mcap) с фильтром `/vision/*`, десериализация через `rclpy.serialization`;
  - подача кадров в `Tracker` с временем из bag, все такты 1/30 с до каждого сообщения;
  - `JsonlTelemetry` в `--out`, `NullCommandSink`;
  - сводка в конце прогона: число тактов по режимам и число тактов, когда центр корпуса был вне разрешённой области (SC-002);
  - подключить команду в `src/defender/main.py`.
- [X] T061 [P] Тест `@pytest.mark.ros` в `tests/ros/test_replay.py`: собрать маленький bag через `rosbag2_py.SequentialWriter` из синтетического сценария, прогнать `replay` дважды, файлы должны совпасть байт в байт (SC-007), режимы — совпасть с ожидаемыми

---

## Phase 10: Polish & Cross-Cutting Concerns

- [X] T062 [P] Тест на дребезг в `tests/scenario/test_mode_stability.py`: смешанный 60-секундный сценарий с шумом, без циклов A→B→A короче `min_dwell_s`, не больше одной смены режима в секунду в спокойной фазе (SC-004)
- [X] T063 [P] Бенчмарк такта в `tests/unit/test_tick_budget.py`: среднее время `DefendUseCase.tick` < 2 мс, p99 < 10 мс на ноутбуке (SC-005, plan → Performance Goals)
- [X] T064 Прогнать `uv run ruff check --fix . && uv run ruff format . && uv run ty check src tests && uv run pytest -q`, исправить замечания; проверить импорты слоёв (никаких `rclpy` в `entities`/`services`/`usecase`, только ABC и `get_*` через границы)
- [X] T065 Обновить `CLAUDE.md` и `README.md` по итогам: команды, ловушки, чек-лист поля (измерить размеры, `own_goal_side`, `deadzone`, таймауты)
- [ ] T066 Пройти quickstart.md шаги 0–6 на живом поле и записать результаты SC-001…SC-008 в `specs/001-defender-goalkeeper/checklists/field-validation.md`

---

## Dependencies & Execution Order

### Phase Dependencies

- **Setup (Phase 1)**: без зависимостей
- **Foundational (Phase 2)**: после Setup; блокирует всё остальное
- **US1 (Phase 3)**: после Foundational. Это безопасная основа, и на живом поле её делаем первой
- **US2 (Phase 4)**: после Foundational. В симуляторе можно параллельно с US1; на поле — после US1
- **US3 (Phase 5)**: после US2 (нужны `arc.py` и поведение «нос на мяч»)
- **US4 (Phase 6)**: после US2 (нужен `arc.nearest`)
- **US5 (Phase 7)**: после US2 (нужен `arc.intersect_ray`)
- **US6 (Phase 8)**: после US2 и US4 (`RETREAT` использует логику возврата)
- **Replay (Phase 9)**: после Foundational и US1; T060 желательно к началу тюнинга на поле
- **Polish (Phase 10)**: после нужных историй

### Story graph

```
Setup → Foundational ─┬─ US1 ───────────────┐
                      └─ US2 ─┬─ US3        ├─ Replay ─ Polish
                              ├─ US4 ─ US6  │
                              └─ US5 ───────┘
```

### Within Each User Story

- Сначала тесты (должны падать), потом сервисы, потом правило в селекторе и поведение
- `services/behaviors.py` и `services/mode_selector.py` — общие файлы. Задачи разных историй в них не помечены [P] и выполняются последовательно

### Parallel Opportunities

- Setup: T003, T004, T005, T006
- Foundational: T007–T010 (сущности); T012–T014; T015–T020 (геометрия, трекер, движение, микшер и их тесты); T024, T025, T028
- US1: T029–T031 (тесты), T035, T036
- После US2: US3, US4 и US5 — в разных `services/*.py` (predictor и тесты) параллельно, правки `behaviors.py` и `mode_selector.py` — по очереди
- Phase 9–10: T059, T061, T062, T063

---

## Parallel Example: Foundational

```bash
Task: "Реализовать Vec2 и Pose в src/defender/entities/geometry.py"
Task: "Реализовать TrackedObject и WorldSnapshot в src/defender/entities/world.py"
Task: "Реализовать FieldGeometry и Arc в src/defender/entities/field.py"
Task: "Реализовать Mode … Decision в src/defender/entities/decision.py"
```

## Parallel Example: User Story 1

```bash
Task: "Сценарные тесты в tests/scenario/test_us1_safety.py"
Task: "Unit-тесты field_model в tests/unit/test_field_model.py"
Task: "Тест жизненного цикла в tests/unit/test_lifecycle.py"
Task: "RosCommandSink в src/defender/gateways/ros_command_sink.py"
Task: "UdpCommandSink в src/defender/gateways/udp_command_sink.py"
```

## Parallel Example: User Story 3

```bash
Task: "Unit-тесты предиктора в tests/unit/test_predictor.py"
Task: "Сценарные тесты в tests/scenario/test_us3_intercept.py"
Task: "Реализовать src/defender/services/predictor.py"
```

---

## Implementation Strategy

### MVP First

1. Phase 1 + Phase 2.
2. US1: безопасный стоп, разрешённая зона, 4 топика, chassis-test. Проверка на поле: quickstart шаги 2–4.
3. US2: тень и взгляд на мяч. Это минимальный играющий вратарь.
4. **STOP and VALIDATE**: `run` на поле, мяч рукой, запись bag.

### Incremental Delivery

1. MVP (US1 + US2).
2. T060 replay — тюнинг на записанных bag без робота.
3. US3 перехват → проверка SC-001 на поле.
4. US4 → US5 → US6.
5. Phase 10 и полная валидация по quickstart.

### Внешние зависимости (вне репозитория, делает команда)

- Прошивка ESP32: 4 подписки micro-ROS или UDP-пакет, watchdog 250 мс (contracts/esp32-command.md). Без неё chassis-test (T038) на железе не проверить.
- 4 независимых канала драйвера моторов и колёса меканум, поставленные крест-накрест.

---

## Notes

- [P] = разные файлы, нет зависимостей от незавершённых задач
- Метка [Story] связывает задачу с историей из spec.md
- Ограничения полей не дублируются — ссылки на data-model.md `Entity.field`
- Коммитить после каждой задачи или логической группы (после T001 репозиторий свой)
- Ни одна задача не трогает `/defender/cmd_pwm`, `/cmd_vel`, `/goalkeeper/active`
