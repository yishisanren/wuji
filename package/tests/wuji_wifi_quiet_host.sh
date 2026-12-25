#!/bin/sh
# Wi-Fi in the dark, and a supplicant that goes away while the driver waits (T465): the driver's side (wuji_wifi_quiet_host.c), the board's (wuji_wifi_save_host.cpp).
# ATH12K_WIFI_DIR: the patched component. FAST=1: as the kernel is built, without the sanitizers. No device.   sh wuji_wifi_quiet_host.sh [-v | --break]
set -eu
: "${ATH12K_WIFI_DIR:?the patched Ath12kWifi}"
cd "$(dirname "$0")"
exec python3 wuji_wifi_quiet_host.py "$@"
