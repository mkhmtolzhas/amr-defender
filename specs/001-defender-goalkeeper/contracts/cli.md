# Contract: CLI `defender`

Точка входа — `src/defender/main.py` (composition root), скрипт `defender` из `pyproject.toml`. Запуск в distrobox `ros2-jazzy` после `source /opt/ros/jazzy/setup.bash`.

| Команда | Назначение | Нужен ROS |
|---|---|---|
| `defender run --config config/defender.yaml [--dry-run]` | Живая нода: подписки, такт 30 Гц, публикация команд. `--dry-run` — всё как обычно, но в моторы всегда 0 (проверка логики на живом поле без движения) | да |
| `defender replay <bag_dir> --config … --out decisions.jsonl [--rate 30]` | Оффлайн-прогон записи (FR-032). Пишет [decision-log](decision-log.md), моторы не трогает | rosbag2_py |
| `defender chassis-test --config … --pattern {forward,left,rotate,wheel:fl,…} [--pwm 150] [--duration 1.0]` | Проверка шасси (FR-029b): подаёт паттерн заданное время, затем стоп | да |
| `defender check-config --config …` | Только загрузить и провалидировать YAML, напечатать производную геометрию (штанги, дуга, рабочая часть) | нет |

Коды выхода: `0` — штатно; `2` — невалидный конфиг; `1` — прочая ошибка. Логи — JSON-строки в stdout.
