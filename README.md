# Instrumentación de vuelo con ESP32 y FreeRTOS

Firmware que lee un MPU6050, un BMP280 y un GPS NEO-6M, ejecuta tareas en los dos
núcleos del ESP32 y envía telemetría en JSON por el puerto serie (115200 baudios)
a 20 Hz. Incluye filtro complementario y una máquina de estados de vuelo.
El diseño electrónico está hecho en KiCad.

## Librerías
Adafruit MPU6050, Adafruit BMP280, Adafruit Unified Sensor y TinyGPSPlus.

## Estado
Proyecto académico/experimental. No usar como instrumento de vuelo real.
