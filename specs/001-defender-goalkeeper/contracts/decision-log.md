# Contract: decision log (JSONL)

Одна строка JSON на такт. Пишет `defender replay --out` и (тот же объект) топик `/defender/state`. Порядок ключей фиксирован, числа округлены до 4 знаков — чтобы два прогона давали байтово одинаковый файл (SC-007).

```json
{"t": 12.3667, "mode": "INTERCEPT", "phase": null, "reason": "ball_fast_on_goal", "transition": true,
 "target": {"x": -0.52, "y": 0.08, "heading": 0.31, "follow_arc": true, "hold": false},
 "robot": {"x": -0.55, "y": 0.02, "theta": 0.28, "age": 0.021},
 "ball": {"x": 0.1, "y": 0.2, "vx": -0.9, "vy": -0.1, "age": 0.012},
 "hitter": {"x": 0.3, "y": 0.0, "theta": 3.1, "age": 0.04},
 "twist": {"vx": 0.12, "vy": 0.3, "omega": 0.4},
 "wheels": {"fl": -60, "fr": 200, "rl": 120, "rr": 40}}
```

- `t` — время такта в секундах от начала записи (replay) или монотонное время ноды (live).
- `target` = `null` в `STOP`; объект без данных (`ball`, `hitter`) = `null`.
- `mode` ∈ `STOP, HOME, RETURN_INSIDE, INTERCEPT, RECOVER, BLOCK_HITTER, SHADOW, CLEAR`; `phase` ∈ `APPROACH, PUSH, RETREAT` или `null`.
- В stdout-логе live-ноды: строки с `transition: true` — всегда (INFO), остальные — не чаще `log.status_hz`.
