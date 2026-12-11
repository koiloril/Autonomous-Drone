# AutonomousDrone — Python / pymavlink / ArduPilot SITL

Учебный проект-прототип для разработки автономной миссии квадрокоптера:

1. подключение к ArduPilot SITL по MAVLink;
2. получение GPS/высоты/курса;
3. полёт по заранее заданным GPS-точкам в Guided;
4. запрос RTL после прохождения маршрута;
5. обнаружение заданного ArUco-маркера через OpenCV;
6. предварительное ранжирование визуально простых областей изображения рядом с маркером;
7. отдельный контроллер посадки с обязательными проверками безопасности.

> **Границы текущей версии.** Это SITL-стартовый проект, а не сертифицированный автопилот и не готовая система для реального полёта. Полётные команды заблокированы по умолчанию и ограничены локальным UDP endpoint. Однако loopback-адрес сам по себе не доказывает, что источник — SITL: перед любым тестом с `--execute` оператор обязан убедиться, что Mission Planner подключён именно к встроенному Simulation, а не к физическому автопилоту. Код не выполняет Arm или Takeoff. Маркер распознаётся, а участки изображения ранжируются только как визуальные подсказки. Обычная RGB-камера сама по себе не доказывает, что площадка свободна, ровная и пригодна для посадки. Автоматический выбор географической точки рядом с маркером требует калибровки камеры, её ориентации, оценки высоты/положения и независимого измерения препятствий (например, depth camera / lidar / rangefinder). Пока этих данных нет, модуль посадки намеренно блокирует команду LAND.

## 1. Требования

- Windows 10/11 или Linux;
- Python 3.10+;
- Mission Planner;
- ArduPilot Copter SITL;
- локальный MAVLink UDP output SITL/MAVProxy на `127.0.0.1:14551`;
- веб-камера для команды `vision` (не нужна для телеметрии и маршрута).

## 2. Установка в Windows PowerShell

Открой терминал в папке проекта:

```powershell
py -3 -m venv .venv
.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -r requirements.txt
Copy-Item .env.example .env
```

Если PowerShell запрещает активацию окружения, можно запускать Python напрямую:

```powershell
.venv\Scripts\python.exe -m pip install -r requirements.txt
.venv\Scripts\python.exe main.py --help
```

## 3. Подключение Mission Planner и SITL

Нужно, чтобы SITL отправлял MAVLink на два отдельных локальных UDP-порта: обычно `14550` для Mission Planner и `14551` для этой Python-программы.

Если SITL запущен через MAVProxy, добавь дополнительный output:

```text
output add 127.0.0.1:14551
```

В `.env` оставь:

```dotenv
MAVLINK_CONNECTION=udpin:127.0.0.1:14551
```

В Mission Planner подключись к своему SITL обычным способом (часто UDP 14550). Не меняй порт Python наугад: он должен совпадать с дополнительным output MAVProxy/SITL.

Проверка:

```powershell
python main.py check
```

Ожидается сообщение о Heartbeat, System ID / Component ID и GPS-позиция. Если Heartbeat не приходит, проверь, что SITL запущен и добавлен output `127.0.0.1:14551`.

## 4. Команды

Показать справку:

```powershell
python main.py --help
```

Однократная проверка соединения и телеметрии:

```powershell
python main.py check
```

Непрерывная телеметрия (остановка Ctrl+C):

```powershell
python main.py telemetry
```

Показать маршрут без отправки команд:

```powershell
python main.py mission
```

Обнаружение маркера с камеры:

```powershell
python main.py vision
```

Проверка детектора на изображении:

```powershell
python tools/create_test_marker.py
python main.py detect-image assets/test_aruco_25.png
```

Проверка источника heartbeat:

```powershell
python check_heartbeat.py
```

## 5. Проверка маршрута в SITL

1. Открой `.env` и проверь локальный UDP endpoint.
2. Открой `data/waypoints.example.json`.
3. Замени примерные координаты на точки, расположенные рядом с Home Position именно твоего SITL.
4. Выполни `python main.py mission` — это только предварительный просмотр.
5. В Mission Planner проверь Home, GPS/EKF и параметры failsafe.
6. Только в SITL, на пустой виртуальной сцене, вручную армируй и подними виртуальный аппарат на безопасную высоту.
7. Для отдельного теста движения разреши команды в `.env`:

```dotenv
SIMULATION_ONLY=true
ALLOW_FLIGHT_COMMANDS=true
```

8. Запуск:

```powershell
python main.py mission --execute
```

Для проверки реакции действующего MissionRunner на маркер без физической камеры в SITL используется синтетическая последовательность кадров:

```powershell
python main.py mission --execute --watch-simulated-camera
```

Камера создаёт три программных кадра: без маркера, с посторонним ID 26 и с целевым ID 25. Это проверяет интеграцию монитора с маршрутом, но событие обнаружения не связано с реальным положением виртуального дрона и не является симуляцией бортовой камеры.

Для физической веб-камеры используется:

```powershell
python main.py mission --execute --watch-camera
```

Команды `--execute` и `ALLOW_FLIGHT_COMMANDS=true` обязательны. Используй их только с локальным ArduPilot SITL и сначала визуально проверь в Mission Planner, что открыт встроенный Simulation, а не физический аппарат. Скрипт проверяет, что виртуальный аппарат уже armed и находится выше 1 метра; он не армирует двигатели и не выполняет взлёт. Если маркер обнаружен, источник камеры завершается без маркера или монитор камеры сообщает об ошибке, маршрут прекращается и запрашивается LOITER. Автоматическая посадка не начинается. При обычном завершении маршрута запрашивается RTL.

Для Mavlink Mirror в Mission Planner требуется разрешить обратную передачу MAVLink (Write Access), иначе команда LOITER/GUIDED может не дойти до SITL. Включай её только для своей локальной симуляции. До первого запуска проверь, что основной Mission Planner всё ещё подключён к SITL, а Python использует локальный `udpin:127.0.0.1:14551`.

Чтобы только проверить запрос RTL:

```powershell
python main.py rtl
python main.py rtl --execute
```

Вторая команда отправляет команду автопилоту и требует включённого разрешения SITL в `.env`.

## 6. ArUco-маркер

По умолчанию:

```dotenv
ARUCO_MARKER_ID=25
ARUCO_DICTIONARY=DICT_4X4_50
CAMERA_INDEX=0
```

Создание маркера для проверки:

```powershell
python tools/create_test_marker.py
```

Затем показать его веб-камере или проверить по изображению:

```powershell
python main.py detect-image assets/test_aruco_25.png
```

`ArucoDetector` возвращает ID, центр маркера и углы в пикселях. В этой версии координаты пикселей **не преобразуются в смещение на земле**: для этого нужны intrinsics камеры, физический размер маркера, ориентация камеры, положение/ориентация дрона и оценка расстояния до поверхности.

## 7. Поиск площадки и ограничения

`LandingSiteAdvisor` ранжирует области кадра по простым признакам изображения (плотность границ и текстура). Результат — подсказка для оператора/отладки, а не подтверждение безопасной площадки. Он не распознаёт надёжно провода, ветки, людей, мягкую почву, уклон или перепад высоты.

`LandingController.request_land()` намеренно требует отдельный объект `LandingEvidence`: отсутствие препятствий, допустимый уклон, измеренный клиренс, геопривязку цели, независимое подтверждение датчиком и подтверждение оператора. Камера и визуальный рейтинг сами по себе эти проверки не проходят. В текущем приложении нет источника такой полной доказательной информации, поэтому нельзя вызвать автоматическую посадку только по обнаружению ArUco.

Перед разработкой реального landing pipeline необходимо уточнить тип камеры (вниз/вперёд), модель камеры/объектива, размер маркера, наличие дальномера или depth camera и допустимый радиус посадки. После этого можно добавлять калибровку, оценку позы маркера, преобразование camera-to-body-to-NED и проверку поверхности.

## 8. Потеря связи и RTL

В проекте есть запрос RTL и инструкции для проверки GCS failsafe. Само переключение на RTL при потере GCS heartbeat должно выполняться автопилотом, а не Python-процессом: если MAVLink-соединение уже оборвано, Python может быть физически не в состоянии отправить команду RTL.

Для SITL проверяй параметры ArduCopter в Mission Planner:

- `FS_GCS_ENABLE = 1` — RTL при срабатывании GCS failsafe;
- `FS_GCS_TIMEOUT` — время ожидания heartbeat (проверь фактическое значение в используемой версии прошивки);
- убедись, что Home установлен и навигация доступна.

Важная тонкость: GCS failsafe следит за GCS MAVLink heartbeat. Если Mission Planner остаётся подключённым и продолжает отправлять heartbeat, отключение только Python-процесса может не вызвать GCS failsafe. Потерю связи оператора, потерю companion-computer и потерю телеметрийного радиоканала нужно тестировать как разные сценарии. Не делай вывод о срабатывании failsafe только по тому, что Python перестал получать сообщения.

## 9. Структура проекта

```text
AutonomousDrone/
├── main.py
├── check_heartbeat.py
├── requirements.txt
├── .env.example
├── data/
│   └── waypoints.example.json
├── drone_app/
│   ├── config.py
│   ├── geometry.py
│   ├── models.py
│   ├── mavlink_client.py
│   ├── telemetry.py
│   ├── mission.py
│   ├── safety.py
│   ├── vision/
│   │   ├── camera.py
│   │   └── aruco_detector.py
│   └── landing/
│       ├── site_advisor.py
│       └── controller.py
├── tools/
│   └── create_test_marker.py
└── tests/
```

## 10. Проверки проекта

```powershell
python -m compileall .
pytest -q
```

## Ссылки на документацию

- ArduPilot Guided mode commands: https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html
- ArduPilot GCS failsafe: https://ardupilot.org/copter/docs/gcs-failsafe.html
- MAVLink common messages: https://mavlink.io/en/messages/common.html
- OpenCV ArUco detection: https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html
