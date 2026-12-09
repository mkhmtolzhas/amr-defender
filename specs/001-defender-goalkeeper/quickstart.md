# Quickstart: проверка Defender end-to-end

Сценарии проверки фичи. Команды — по [contracts/cli.md](contracts/cli.md), параметры — по [contracts/config.md](contracts/config.md).

## 0. Окружение

```bash
cd ~/VS/Kbtu/4course/amr-final
distrobox enter ros2-jazzy
source /opt/ros/jazzy/setup.bash
uv venv --python /usr/bin/python3 --system-site-packages   # один раз
uv sync
```

Ожидание: `uv run python -c "import rclpy, rosbag2_py, pydantic"` без ошибок. Голый `python3` в distrobox не использовать (перехватывается pyenv из `$HOME`).

## 1. Ядро без ROS и без робота

```bash
uv run ruff check . && uv run ty check src tests && uv run pytest -q -m "not ros"
```

Ожидание: всё зелёное. В набор входят сценарные тесты на мини-симуляторе:

| Тест | Проверяет |
|---|---|
| прямой удар в центр, ±угол, 20 вариантов | мяч приходит в перед (SC-001), режим `INTERCEPT` |
| удар мимо створа | перехват не включается (US3-2) |
| мяч у борта | цель на краю рабочей части дуги, не за штангой (US1-3, SC-002) |
| поза робота пропала | `STOP` не позже timeout + 1 такт (SC-003) |
| мяч пропал | `HOME`: центр дуги, нос в поле (US2-4) |
| мяч внутри дуги, у самых ворот | робот держит позицию и не толкает мяч к воротам (FR-015) |
| робот сдвинут с дуги | `RECOVER` → `SHADOW` (US4) |
| hitter с мячом под углом | `BLOCK_HITTER`, цель на линии его удара (US5) |
| мяч стоит в зоне, hitter далеко / рядом | `CLEAR` / остаётся `SHADOW` (US6) |
| шумная скорость мяча с выбросами | нет дребезга режимов (SC-004) |
| раскладка меканума | «вперёд/влево/поворот» дают ожидаемые знаки колёс; насыщение сохраняет пропорции (FR-029a) |

## 2. Конфиг и сторона ворот

```bash
uv run defender check-config --config config/defender.yaml
ros2 topic echo --once /vision/defender/pose     # робот поставлен у своих ворот
```

Ожидание: конфиг валиден; знак `x` робота у своих ворот совпадает с `field.own_goal_side`. При пробе 2026-12-08 робот стоял на **+X** — сверить до первого запуска с моторами (research R7).

## 3. Живые данные, без движения

```bash
uv run defender run --config config/defender.yaml --dry-run
ros2 topic echo /defender/state     # во втором терминале
```

Ожидание: такт ≥ 30 Гц (`ros2 topic hz /defender/state`), моторы — нули; при перемещении мяча рукой режим и цель в логе меняются осмысленно, без дребезга. Выключить зрение или отойти из зоны Wi-Fi → `STOP` с причиной `pose_timeout`.

## 4. Шасси

```bash
# агент micro-ROS для ESP32 (если транспорт A)
docker run -it --rm --net=host microros/micro-ros-agent:jazzy udp4 --port 8888
uv run defender chassis-test --config config/defender.yaml --pattern forward
uv run defender chassis-test --config config/defender.yaml --pattern left
uv run defender chassis-test --config config/defender.yaml --pattern rotate
uv run defender chassis-test --config config/defender.yaml --pattern wheel:fl   # и fr, rl, rr
```

Ожидание зависит от `motion.drive`.

| Паттерн | `holonomic` (4 колеса) | `tank` (один драйвер, борта — сейчас) | `strafe` (один драйвер, пары перёд/зад) |
|---|---|---|---|
| `forward` | едет к зелёному кругу | так же | стоит: команда гасится в ноль |
| `left` | боком влево без вращения | стоит: команда гасится в ноль | боком влево |
| `rotate` | против часовой | так же | так же |
| `wheel:X` | крутится только X | X и второе колесо его борта вперёд | X и его пара в противоход: `specs/002-esp32-wheel-firmware/contracts/wiring.md` |

Если не так — правится `wheels.*.invert`, на tank и strafe у обоих колёс борта или пары. Иначе — перестановка колёс (ролики крест-накрест). Подобрать `wheels.deadzone`. Watchdog: остановить команду (Ctrl-C на агенте) → колёса встают ≤ 250 мс.

## 5. Игра

```bash
uv run defender run --config config/defender.yaml
ros2 bag record -o bags/$(date +%H%M%S) /vision/ball/pose /vision/ball/vel /vision/defender/pose /vision/defender/vel /vision/hitter/pose /vision/hitter/vel /defender/state /defender/target
```

Проверки:
- 20 прямых ударов → ≥ 18 в перед (SC-001).
- 10 минут игры — ни разу за штанги, ворота, борта (SC-002).
- 10 обрывов зрения → стоп каждый раз (SC-003).

## 6. Оффлайн-прогон записи

```bash
uv run defender replay bags/<запись> --config config/defender.yaml --out /tmp/a.jsonl
uv run defender replay bags/<запись> --config config/defender.yaml --out /tmp/b.jsonl
cmp /tmp/a.jsonl /tmp/b.jsonl && echo deterministic
```

Ожидание: файлы совпадают (SC-007); режимы в JSONL совпадают по смыслу с `/defender/state` из той же записи (с учётом изменённого конфига, если его меняли).
