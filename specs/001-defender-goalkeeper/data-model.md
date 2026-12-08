# Data Model: Defender

Все сущности — `@dataclass(kw_only=True, frozen=True)` в `src/defender/entities/`, без импорта фреймворков. Единицы: метры, секунды, радианы (против часовой от +X), м/с, рад/с.

## Геометрия

### Vec2
| Поле | Тип | Примечание |
|---|---|---|
| x, y | float | |

Операции: сложение, масштаб, норма, скалярное и псевдоскалярное произведение, поворот. Чистые функции в `services/geometry.py`.

### Pose
| Поле | Тип | Примечание |
|---|---|---|
| position | Vec2 | |
| theta | float | нормирован в (−π, π] |

## Мир

### TrackedObject
Отфильтрованное состояние одного объекта (мяч, наш робот, hitter).

| Поле | Тип | Примечание |
|---|---|---|
| pose | Pose | последняя принятая (после отсева выбросов) |
| velocity | Vec2 | собственная сглаженная оценка (R6) |
| angular_velocity | float | по развёрнутому углу |
| stamp | float | время приёма последнего принятого кадра, с |
| valid | bool | значения конечны и внутри поля + запас |

Правило: `age(now) = now − stamp`; объект **свежий**, если `valid` и `age ≤ timeout` своего типа.

### WorldSnapshot
| Поле | Тип |
|---|---|
| now | float |
| ball | TrackedObject \| None |
| robot | TrackedObject \| None |
| hitter | TrackedObject \| None |

`robot.pose` — уже **центр корпуса**: трекер переносит синий круг на `robot.body_offset` вдоль θ и применяет `robot.heading_offset` (FR-002, FR-003).

## Поле

### FieldGeometry
| Поле | Тип | Валидация |
|---|---|---|
| length, width | float | > 0 |
| own_goal_side | −1 \| +1 | обязательно |
| goal_width | float | 0 < goal_width < width |
| wall_margin | float | ≥ 0 |
| post_margin | float | запас створа для перехвата и рабочей части дуги |
| robot_radius | float | > 0, габарит корпуса |
| defense_zone_depth | float | глубина «нашей зоны» от линии ворот |

Производные: `goal_center = (own_goal_side·length/2, 0)`, штанги `(goal_center.x, ±goal_width/2)`, направление «в поле» `inward = (−own_goal_side, 0)`.

### Arc
| Поле | Тип | Валидация |
|---|---|---|
| center | Vec2 | = goal_center |
| radius | float | в [r_min, r_max] |
| r_min, r_max | float | 0 < r_min ≤ r_max, полукруг r_max помещается в поле с учётом `wall_margin + robot_radius` |
| lateral_limit | float | рабочая часть дуги: \|y\| ≤ goal_width/2 + post_margin, а также ≤ width/2 − wall_margin − robot_radius |

Радиус (FR-016): линейная интерполяция от `r_min` (мяч ближе `d_near`) до `r_max` (мяч дальше `d_far`) по расстоянию мяча до `goal_center`, затем EMA. В режиме `INTERCEPT` радиус фиксируется на входе и не меняется до выхода, иначе точка перехвата «уплывает».

**Мяч внутри дуги** (расстояние мяча до `goal_center` < `radius + robot_radius`): тень за мячом запрещена, радиус дуги не уменьшается (иначе дуга наезжает на мяч). Цель — текущая проекция робота на рабочую часть дуги с `hold_position`, нос на мяч. Любая поступательная составляющая, направленная к мячу, обнуляется, если до мяча меньше `robot_radius + modes.shadow.ball_clearance`.

Операции (`services/arc.py`): `point_at(angle)`; `shadow(from_point)` — пересечение луча «точка → центр ворот» с дугой; `intersect_ray(origin, dir)`; `clamp_to_working_part(p)`; `nearest(p)`; `distance_from(p)`.

## Решение

### Mode (enum)
| Значение | Приоритет | Вход | Выход |
|---|---|---|---|
| `STOP` | 0 | поза робота не свежая (в т.ч. с запуска) | поза свежая ≥ `stop_release_s` |
| `HOME` | 1 | мяч не свежий | мяч свежий ≥ `ball_reacquire_s` |
| `RETURN_INSIDE` | 1 | центр корпуса вне разрешённой области больше чем на `inside_hysteresis` | снова внутри (`outside_by ≤ 0`); цель — ближайшая точка области с отступом 1 см |
| `INTERCEPT` | 2 | \|v_ball\| > `v_enter`, движется к воротам, прогноз пересекает линию ворот в створе ± `post_margin` | \|v\| < `v_exit` или прогноз вне створа ± `post_margin_exit` или мяч уходит от ворот |
| `RECOVER` | 3 | расстояние до дуги > `off_arc_enter` | < `off_arc_exit` |
| `BLOCK_HITTER` | 4 | hitter свежий, dist(hitter, мяч) < `possession_enter`, луч удара (из мяча, направление `hitter.theta`) попадает в створ | dist > `possession_exit` или луч мимо створа |
| `SHADOW` | 4 | иначе | — |
| `CLEAR` | 5 | `clear.enabled`, мяч не внутри дуги, робот глубже мяча, мяч в нашей зоне, \|v\| < `clear.v_max`, hitter дальше `clear.hitter_min` (или hitter не свежий и `clear.allow_without_hitter`), к мячу можно подойти со стороны ворот; всё держится ≥ `clear.arm_s` | hitter ближе `clear.hitter_abort`, или вход `INTERCEPT`, или `clear.timeout_s`; в `APPROACH` ещё и мяч ушёл из зоны (в `PUSH` уход мяча — это успех и переход в `RETREAT`) |

Подфазы `CLEAR`: `APPROACH` (встать между мячом и воротами) → `PUSH` (ехать сквозь мяч в направлении «от ворот к ближнему борту») → `RETREAT` (на дугу, нос на мяч). Выход из `RETREAT` — на дуге в пределах `off_arc_exit`.

Правила перехода: проверка сверху вниз; режимы 0–2 вытесняют сразу; остальные — после `min_dwell_s` текущего режима; текущий режим держится, пока не выполнено его условие выхода.

### ModeState
| Поле | Тип |
|---|---|
| mode | Mode |
| entered_at | float |
| clear_phase | ClearPhase \| None |
| last_target | Target \| None |
| reason | str — короткая машиночитаемая причина последнего перехода (`ball_fast_on_goal`, `pose_timeout`, …) |

### Target
| Поле | Тип | Примечание |
|---|---|---|
| position | Vec2 | уже ограничена разрешённой областью (FR-011) |
| heading | float | обычно направление на мяч |
| follow_arc | bool | ехать по дуге (касательная + радиальная коррекция), а не по прямой |
| hold_position | bool | только поворот (перехват недостижим, FR-020) |
| keep_clear_of | Vec2 \| None | точка (мяч внутри дуги), к которой нельзя ехать ближе `robot_radius + ball_clearance`; не задаётся в `CLEAR/PUSH` |
| source | Mode | |

### BodyTwist
| Поле | Тип | Примечание |
|---|---|---|
| vx | float | вперёд (к зелёному), м/с |
| vy | float | влево, м/с |
| omega | float | против часовой, рад/с |

### WheelCommand
| Поле | Тип | Валидация |
|---|---|---|
| fl, fr, rl, rr | int | в [−pwm_max, pwm_max]; 0 или \|·\| ≥ deadzone |

`WheelCommand.STOP = (0, 0, 0, 0)`. Ограничение скорости изменения (`slew_per_tick`) применяется к нормированным |w| до перевода в ШИМ, поэтому разгон с нуля сразу даёт 0 или ≥ deadzone.

### Decision
Результат одного такта `DefendUseCase.tick(snapshot)`.

| Поле | Тип |
|---|---|
| t | float |
| mode | Mode |
| clear_phase | ClearPhase \| None |
| reason | str |
| target | Target \| None (None в `STOP`) |
| twist | BodyTwist |
| wheels | WheelCommand |
| transition | bool — была ли смена режима в этом такте |

## Параметры

`DefenderConfig` — pydantic-модель (только в `core/config.py`, не entity), схема — [contracts/config.md](contracts/config.md). Composition root раскладывает её на именованные значения для фабрик сервисов (принцип «конфиг до composition root»).

## Связи

```
vision msgs ──► Tracker ──► WorldSnapshot ──► DefendUseCase.tick
                                               ├─ ModeSelector(ModeState) ─► Mode
                                               ├─ Behaviors(FieldGeometry, Arc) ─► Target
                                               ├─ MotionController ─► BodyTwist
                                               └─ MecanumMixer ─► WheelCommand
                                             ─► Decision ─► CommandSink, TelemetrySink
```
