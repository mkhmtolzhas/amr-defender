# defender — вратарь «башня на дуге», второй робот

Копия `amr-final` под второе шасси: ESP32 + L298N, mecanum, пары колёс перёд/зад (`motion.drive: strafe`). В сети ROS робот работает под своими именами (`ros:` в `config/defender.yaml`). Подробности — `CLAUDE.md`.

Логика робота-вратаря для робофутбола: ноутбук (fog-узел) читает позы мяча, своего робота и hitter-а соперника из ROS 2 Jazzy, 30 раз в секунду выбирает режим защиты и шлёт 4 значения ШИМ на mecanum-шасси (ESP32).

Спецификация, план и контракты — `specs/001-defender-goalkeeper/`.

Смена Wi-Fi и перепрошивка ESP32: [docs/wifi-and-flashing.md](docs/wifi-and-flashing.md).

## Окружение

Всё запускается в distrobox `ros2-jazzy` (Ubuntu 24.04, системный Python 3.12 с rclpy):

```bash
distrobox enter ros2-jazzy
source /opt/ros/jazzy/setup.bash
cd ~/VS/Kbtu/4course/amr-second
uv venv --python /usr/bin/python3 --system-site-packages   # один раз
uv sync
```

Голый `python3` внутри distrobox перехватывается pyenv из `$HOME` — пользуйтесь `uv run`.

## Команды

```bash
uv run defender check-config --config config/defender.yaml
uv run defender run --config config/defender.yaml [--dry-run]
uv run defender chassis-test --config config/defender.yaml --pattern forward|left|rotate|wheel:fl
uv run defender replay bags/<запись> --config config/defender.yaml --out decisions.jsonl
uv run pytest -q -m "not ros"      # ядро и сценарии, без ROS
uv run pytest -q -m ros            # replay на синтетической записи (нужен ROS)
uv run ruff check . && uv run ruff format . && uv run ty check src tests
```

## Перед первым запуском на поле

1. Измерить поле и ворота, вписать в `config/defender.yaml` (`field.*`, `robot.*`).
2. Проверить сторону ворот: поставить робота у своих ворот, `ros2 topic echo --once --qos-reliability best_effort /vision/defender/pose` — знак `x` должен совпасть с `field.own_goal_side`. При пробе 2026-12-08 робот стоял на `x ≈ +0.72`, то есть на поле, скорее всего, нужно `own_goal_side: 1`.
3. `defender run --dry-run` — режимы и цели в логе, моторы молчат.
4. `defender chassis-test` по всем паттернам — подобрать `wheels.*.invert` и `wheels.deadzone`.
5. Убедиться, что прошивка ESP32 сама глушит моторы, если 250 мс нет ни одной команды: нода шлёт команду каждый такт, но при обрыве Wi-Fi остановить колёса может только ESP32.

Запись для оффлайн-прогона: `ros2 bag record -o bags/<имя> /vision/ball/pose /vision/defender/pose /vision/hitter/pose`.

Полный сценарий проверки — `specs/001-defender-goalkeeper/quickstart.md`.
