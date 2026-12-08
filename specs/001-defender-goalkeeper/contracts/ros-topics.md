# Contract: ROS 2 topics (Jazzy)

Нода `defender`. Ориентир — `topics_contracts.txt`; QoS и частоты проверены на живом поле (см. [research.md](../research.md)).

## Входы

| Топик | Тип | QoS подписки | Использование |
|---|---|---|---|
| `/vision/ball/pose` | `geometry_msgs/Pose2D` | sensor data (BEST_EFFORT) | x, y мяча; `theta` игнорируется |
| `/vision/defender/pose` | `geometry_msgs/Pose2D` | sensor data | x, y — синий круг; `theta` — направление синий → зелёный |
| `/vision/hitter/pose` | `geometry_msgs/Pose2D` | sensor data | x, y, `theta` — направление удара hitter-а соперника |
| `/vision/ball/vel`, `/vision/defender/vel`, `/vision/hitter/vel` | `geometry_msgs/Twist` | sensor data | не подписываемся: значения — мусор (мяч до 23 м/с); скорости считает трекер по позам |

- Метка времени = время приёма (у `Pose2D` нет заголовка).
- Значения NaN/inf или дальше `field.invalid_margin` за пределами поля → кадр недействителен.
- Подписка с RELIABLE не получает данных от издателей зрения — только BEST_EFFORT.

## Выходы

| Топик | Тип | QoS | Частота | Смысл |
|---|---|---|---|---|
| `/defender/cmd_pwm_fl` | `std_msgs/Int32` | RELIABLE, depth 1 | каждый такт (30 Гц) | переднее левое колесо |
| `/defender/cmd_pwm_fr` | `std_msgs/Int32` | RELIABLE, depth 1 | каждый такт | переднее правое |
| `/defender/cmd_pwm_rl` | `std_msgs/Int32` | RELIABLE, depth 1 | каждый такт | заднее левое |
| `/defender/cmd_pwm_rr` | `std_msgs/Int32` | RELIABLE, depth 1 | каждый такт | заднее правое |
| `/defender/state` | `std_msgs/String` (JSON) | RELIABLE, depth 10 | каждый такт, если `telemetry.publish_state` | строка [decision-log](decision-log.md) |
| `/defender/target` | `geometry_msgs/Pose2D` | RELIABLE, depth 1 | каждый такт, если `telemetry.publish_target` | целевая поза |

Семантика `cmd_pwm_*` — [esp32-command.md](esp32-command.md). Четыре значения одного такта публикуются подряд; 0 на всех четырёх — стоп. Команда шлётся **каждый такт, в том числе нулевая**: это heartbeat для watchdog на ESP32.

`/defender/cmd_pwm` (один канал) больше не публикуется. `/cmd_vel` и `/goalkeeper/active` на поле принадлежат не нам и не используются.

## Жизненный цикл

- Старт: публикуется стоп, пока поза робота не стала свежей.
- Завершение (SIGINT/SIGTERM) или исключение в такте: публикуется стоп (несколько раз подряд, `output.stop_repeats`), потом нода закрывается.
