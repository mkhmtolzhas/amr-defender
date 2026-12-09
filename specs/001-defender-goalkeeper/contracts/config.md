# Contract: `config/defender.yaml`

Загружается в pydantic-модели `core/config.py` и валидируется при старте (FR-030). Неизвестный ключ = ошибка, чтобы опечатка не превращалась в молчаливое значение по умолчанию. Единицы: м, с, рад, м/с.

Значения ниже — стартовые. Помеченные `measure` нужно измерить на поле, `tune` — подобрать на поле.

```yaml
field:
  length: 1.60              # measure: от линии ворот до линии ворот
  width: 1.00               # measure
  own_goal_side: -1         # -1 = наши ворота на −X, +1 = на +X; проверить по quickstart шаг 2
  goal_width: 0.30          # measure: между внутренними сторонами штанг
  wall_margin: 0.03
  wall_restitution: 0.1     # 0..1; доля скорости мяча, с которой он отскакивает от стенки (пена: почти 0, R20)
  post_margin: 0.04         # запас створа: перехват и рабочая часть дуги
  defense_zone_depth: 0.40  # «наша зона» от линии ворот
  invalid_margin: 0.20      # кадр дальше этого за полем считается недействительным

robot:
  body_offset: 0.05         # measure: от центра синего круга до центра корпуса вдоль θ
  heading_offset: 0.0       # π, если перед окажется синим
  radius: 0.10              # measure: габарит корпуса (описанная окружность)
  half_wheelbase: 0.06      # measure: lx
  half_track: 0.07          # measure: ly

arc:
  r_min: 0.14               # drive=strafe требует r_min == r_max (0.26)
  r_max: 0.26
  d_near: 0.30              # мяч ближе → r_min
  d_far: 0.90               # мяч дальше → r_max
  radius_smoothing: 0.15    # EMA, 0..1

tracking:
  window_s: 0.15
  ema_alpha: 0.4
  max_plausible_speed: 4.0
  max_extrapolation_s: 0.10
  vision_delay_s: 0.18      # 0..1; кадр показывает мир на столько раньше прихода. 0 — без компенсации (R19)
  actuation_delay_s: 0.06   # 0..1; команда колёсам начинает двигать корпус через столько (R19)
  vision_weight: 0.5        # (0..1]; с компенсацией: доля расхождения кадра с позой по командам (R20)
  coast_s: 0.3              # 0..1; с компенсацией: езда по своим командам после robot_pose_s (R20)
  filter: kalman            # kalman | regression (R6, R20)
  kalman: {accel: 1.0, turn_accel: 20.0, position: 0.005, heading: 0.05, stamp_jitter_s: 0.03, maneuver_speed: 1.0}

timeouts:
  robot_pose_s: 0.5         # tune по реальным разрывам (наблюдалось до 0.47)
  ball_s: 0.5
  hitter_s: 1.0
  stop_release_s: 0.2
  ball_reacquire_s: 0.15

modes:
  min_dwell_s: 0.3
  heading_deadband: 0.06    # ≈3.4°
  shadow:
    ball_clearance: 0.03    # мяч внутри дуги: не подъезжать ближе radius + это
  intercept:
    v_enter: 0.35
    v_exit: 0.20
    post_margin_exit: 0.08
    horizon_s: 2.0
  recover:
    off_arc_enter: 0.08
    off_arc_exit: 0.03
  inside_hysteresis: 0.02
  hitter:
    possession_enter: 0.12
    possession_exit: 0.18
  clear:
    enabled: true           # drive=strafe не умеет толкать вперёд → false
    v_max: 0.10
    hitter_min: 0.50
    hitter_abort: 0.35
    allow_without_hitter: false
    arm_s: 0.5
    timeout_s: 3.0
    push_distance: 0.15

motion:
  drive: tank               # tank: один драйвер, борта: вперёд-назад и поворот | strafe: один драйвер, пары перёд/зад: вбок и поворот | holonomic: 4 колеса
  strafe_cone: 0.35         # ≈20°: цель в этом конусе от оси хода (tank — вперёд, strafe — вбок) — едем, не поворачиваясь
  transit_enter: 0.08       # дальше от цели и не сбоку → повернуться к ней боком
  transit_exit: 0.02        # ближе → снова курс цели (на мяч)
  v_max_forward: 0.45       # tune
  v_max_lateral: 0.30       # tune: меканум вбок медленнее
  a_max: 1.5
  omega_max: 4.0
  kp_pos: 3.0
  kp_heading: 4.0
  kd_heading: 0.2

wheels:
  pwm_max: 255
  deadzone: 90              # tune: минимальный ШИМ, при котором колесо трогается
  epsilon: 0.02             # |w| ниже → 0
  slew_per_tick: 0.25       # макс. изменение нормированной скорости колеса за такт, 0..1
  fl: {invert: false, trim: 1.0}
  fr: {invert: false, trim: 1.0}
  rl: {invert: false, trim: 1.0}
  rr: {invert: false, trim: 1.0}

loop:
  rate_hz: 30

output:
  transport: ros            # ros | udp
  topic_prefix: /defender/cmd_pwm_
  stop_repeats: 3
  udp: {host: 192.168.43.50, port: 4210}

telemetry:
  publish_state: true
  publish_target: true

log:
  level: INFO
  status_hz: 5
```

## Валидаторы

- `arc.r_min ≤ arc.r_max`; `robot.radius < arc.r_min`; `arc.r_max < field.defense_zone_depth`; `d_near < d_far`; `v_exit < v_enter`; `off_arc_exit < off_arc_enter`; `possession_enter < possession_exit`; `hitter_abort < hitter_min`.
- Дуга не выходит из нашей половины: `r_max + robot.radius < length/2`. Поперечно дуга обрезается рабочей частью (`goal_width/2 + post_margin` и `width/2 − wall_margin − radius`), поэтому `goal_width/2 + post_margin < width/2 − wall_margin − radius`.
- `0 ≤ deadzone < pwm_max`; `0 < trim ≤ 1`; `0 < slew_per_tick ≤ 1`; `rate_hz ≥ 30`.
- `timeouts.* > 1/loop.rate_hz`.
- `own_goal_side ∈ {−1, +1}`.
- `motion.drive ∈ {holonomic, strafe, tank}`; `0 < strafe_cone < π/2`; `transit_exit < transit_enter`.
- При `motion.drive: strafe`: `arc.r_min == arc.r_max` (радиально робот на дуге не ездит) и `modes.clear.enabled: false` (толкать мяч вперёд нечем). Иначе отказ запуска (research R17).
