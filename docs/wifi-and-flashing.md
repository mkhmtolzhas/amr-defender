# Перепрошивка ESP32 и переход на новый Wi-Fi

Инструкция для второго робота: ESP32 + L298N, mecanum, `motion.drive: strafe`.

Нужна, когда:
- меняется сеть (другой роутер или точка доступа с телефона);
- меняется ноутбук;
- меняется прошивка.

Сеть зашита в прошивку, поэтому **новая сеть = перепрошивка**.

## Коротко

1. Подключить ноутбук к новой сети. Сеть должна быть **2,4 ГГц**.
2. В `firmware/include/secrets.h` вписать имя сети, пароль и IP ноутбука.
3. Подключить ESP32 по USB и прошить: `pio run -e esp32dev -t upload`.
4. Прочитать IP платы из лога (`wifi_up`) и вписать его в `config/defender.yaml` → `output.udp.host`.
5. Проверить связь (`ping`), колёса (`chassis-test`) и топики зрения.
6. Запустить игру.

Дальше то же самое подробно.

## 1. Сеть и ноутбук

ESP32 работает только в **2,4 ГГц**. На iPhone в «Режим модема» включить «Максимальная совместимость», иначе раздача может уйти в 5 ГГц.

Подключить ноутбук к этой сети и узнать его IP:

```bash
ip route get 1.1.1.1 | awk '{print $7}'     # например 172.20.10.6
iw dev | grep ssid                           # точное имя сети, с учётом регистра
```

Имя сети чувствительно к регистру: `Bisen` и `bisen` — разные сети.

## 2. `secrets.h`

Файл `firmware/include/secrets.h` лежит в `.gitignore` и **никогда не коммитится**. Если его нет, скопировать шаблон:

```bash
cp firmware/include/secrets.example.h firmware/include/secrets.h
chmod 600 firmware/include/secrets.h
```

Вписать:

```c
#define WIFI_SSID "Bisen"            // точное имя сети
#define WIFI_PASSWORD "..."          // пароль
#define AGENT_IP 172, 20, 10, 6      // IP ноутбука из шага 1, через запятые
#define AGENT_PORT 8888
```

`AGENT_IP` нужен только транспорту micro-ROS (`output.transport: ros`). С UDP (по умолчанию) плата сама принимает команды с любого адреса, но поле лучше держать актуальным.

Пароль, который уже сохранён в ноутбуке, можно не набирать руками. Его можно вписать прямо из NetworkManager, не выводя на экран:

```bash
nmcli -s -g 802-11-wireless-security.psk connection show "<имя подключения>"
```

## 3. Прошивка

PlatformIO запускается **на хосте**, а не в distrobox. Установка один раз:

```bash
uv tool install platformio
ln -s ~/.local/share/uv/tools/platformio ~/.platformio/penv   # нужно сборке micro-ROS
```

Подключить ESP32 по USB. Плата с CH340 видна как `/dev/ttyUSB0`:

```bash
ls /dev/ttyUSB*
cd firmware
pio test -e native                                    # тесты ядра, по желанию
pio run -e esp32dev -t upload --upload-port /dev/ttyUSB0
```

Первая сборка идёт ~4 минуты (собирается micro-ROS), дальше ~25 секунд. Если загрузка не начинается, зажмите на плате кнопку BOOT, пока не пойдёт запись.

## 4. IP платы

После прошивки плата перезагружается и подключается к сети. IP печатается в серийный лог:

```bash
pio device monitor -b 115200        # нажать EN/RST на плате, чтобы увидеть загрузку
```

```text
{"t":61,"ev":"boot","fw":"0.3.0-l298n","channels":2,"pwm_hz":1000}
{"t":702,"ev":"wifi_up","ip":"172.20.10.7","rssi":-44}
```

Вписать этот IP в `config/defender.yaml`:

```yaml
output:
  udp: {host: 172.20.10.7, port: 4210}
```

Выйти из монитора: `Ctrl+C`. Пока монитор открыт, порт занят, и прошивать нельзя.

Светодиод на плате:

| Светодиод | Значит |
|---|---|
| мигает часто (5 Гц) | нет Wi-Fi: неверное имя сети или пароль, сеть 5 ГГц, сеть выключена |
| мигает редко (1 Гц) | Wi-Fi есть, команд нет |
| горит | команды идут |

Если сеть останется той же, IP обычно тоже, но точка доступа может выдать другой. После каждого включения проверяйте `wifi_up`. Постоянный адрес задаётся `STATIC_IP`, `GATEWAY` и `SUBNET` в `secrets.h`.

## 5. Проверка

Все команды `uv run` и `ros2` выполняются в distrobox:

```bash
distrobox enter ros2-jazzy
source /opt/ros/jazzy/setup.bash
cd ~/VS/Kbtu/4course/amr-second
```

**Связь с платой.** Медиана должна быть до ~100 мс, а пики не длиннее 250 мс: дольше без команд watchdog на плате останавливает колёса.

```bash
ping -c 50 -i 0.2 <IP платы>
```

Если пики выше, поставьте телефон или роутер ближе и не гасите экран телефона с раздачей.

**Колёса.** Поднимите робота над полом, чтобы колёса крутились в воздухе:

```bash
uv run defender chassis-test --config config/defender.yaml --pattern left
uv run defender chassis-test --config config/defender.yaml --pattern rotate
```

- `left`: робот едет влево вбок (на mecanum).
- `rotate`: правые колёса вперёд, левые назад, робот поворачивает налево.
- `forward` на этом шасси гасится в ноль, колёса стоят.

**Зрение и ROS:**

```bash
ros2 topic list | grep vision
ros2 topic hz /vision/defender/pose
ros2 topic echo --once --qos-reliability best_effort /vision/defender/pose
ros2 topic echo --once /vision/diagnostics
```

- Нужны `/vision/ball/pose`, `/vision/hitter/pose` и поза своего робота (`ros.robot_pose_topic` в yaml, сейчас `/vision/defender/pose`).
- `x: -999` значит, что зрение не видит робота: нет на поле, маркер закрыт или не распознаётся.

**Если топиков зрения не видно**, хотя другие машины их видят: Fast DDS рассылает discovery по всем интерфейсам, включая docker-мосты, и на плохой сети пакеты теряются. Ограничьте DDS интерфейсом Wi-Fi:

```bash
IP=$(ip route get 1.1.1.1 | awk '{print $7}')
cat > /tmp/fastdds_wifi.xml <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>wifi_udp</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList><address>$IP</address></interfaceWhiteList>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="wifi_only" is_default_profile="true">
    <rtps>
      <userTransports><transport_id>wifi_udp</transport_id></userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
EOF
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_wifi.xml
```

Переменная действует в текущем терминале: экспортируйте её перед `ros2` и `defender run`. После смены сети IP другой, и профиль нужно пересоздать. Discovery на телефонной точке занимает до ~10 с.

**Задержка.** Если поменялась сеть или частота зрения (`fps` в `/vision/diagnostics`), задержку компенсации надо перемерить: `tracking.vision_delay_s` и `tracking.actuation_delay_s`, research R19.
- 2026-12-09, сеть Bisen, 30 к/с: от команды до движения в зрении 0,20 с, отсюда `vision_delay_s: 0.10` и `actuation_delay_s: 0.04`.
- 2026-12-08, 9,5 к/с: было 0.18 и 0.06.

## 6. Игра

```bash
uv run defender check-config --config config/defender.yaml
name=bags/field-$(date +%H%M%S)
ros2 bag record -o $name /vision/defender/pose /vision/ball/pose /vision/hitter/pose /defender2/state &
uv run defender run --config config/defender.yaml > $name.run.jsonl 2>&1
```

- Остановка: `Ctrl+C`. Программа сама шлёт стоп колёсам, потом остановите запись bag (`kill %1`).
- Без робота на поле, без отправки команд: `--dry-run`.
- Запись bag нужна, чтобы потом прогнать игру офлайн (`defender replay`) и разобрать скачки курса из зрения.

## Неполадки

| Что видно | Причина | Что делать |
|---|---|---|
| Светодиод мигает 5 Гц | плата не в сети | имя сети, пароль и регистр в `secrets.h`; сеть 2,4 ГГц; перепрошить |
| Светодиод мигает 1 Гц при запущенной игре | команды не доходят | `output.udp.host` = IP из `wifi_up`; ноутбук в той же сети |
| `ping` до платы: «нет маршрута» | плата выключена, села батарея или сменился IP | питание; лог `wifi_up` |
| Робот едет рывками | пики задержки > 250 мс, срабатывает watchdog | точка доступа ближе, «Максимальная совместимость», роутер вместо телефона |
| Топиков `/vision/*` нет | DDS discovery через docker-интерфейсы | профиль Fast DDS выше |
| `Publisher count: 0` при подписке | то же, или QoS RELIABLE | профиль; подписка с `best_effort` |
| `upload` не находит порт | открыт `pio device monitor` или нет прав на порт | закрыть монитор; пользователь в группе `uucp`/`dialout` |
| Поза робота `-999` | зрение не видит маркер | робот на поле, маркер чистый и не закрыт |
