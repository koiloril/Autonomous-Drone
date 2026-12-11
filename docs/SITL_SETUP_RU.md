# Краткая памятка по запуску SITL

1. Запусти ArduPilot Copter SITL.
2. Подключи Mission Planner к SITL, обычно к UDP-порту 14550.
3. В MAVProxy добавь дополнительный локальный выход:

   ```text
   output add 127.0.0.1:14551
   ```

4. В проекте оставь `MAVLINK_CONNECTION=udpin:127.0.0.1:14551`.
5. Проверь связь `python main.py check`.
6. Проверь маршрут в dry-run `python main.py mission`.

Не включай `ALLOW_FLIGHT_COMMANDS=true`, пока dry-run, телеметрия и настройки SITL не проверены. Перед испытанием failsafe сначала проверь RTL в безопасном виртуальном сценарии и убедись, что Home Position установлен.
