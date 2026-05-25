# EC200U SMS Receiver Project

ESP-IDF project for ESP32-S3 UNO + Quectel EC200U.

## Wiring

EC200U TXD -> ESP32 GPIO18
EC200U RXD -> ESP32 GPIO17
GND -> GND

Use external 4V/2A power supply for EC200U.

## Build

idf.py set-target esp32s3
idf.py build
idf.py -p COM5 flash monitor
