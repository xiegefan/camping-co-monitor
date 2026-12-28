cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(co_monitor_revc1)

target_sources(app PRIVATE
    src/main.c
    src/lmp91000.c
    src/sht40.c
    src/sensors.c
    src/alarm.c
    src/oled_ui.c
    src/storage.c
    src/ble_svc.c
)
