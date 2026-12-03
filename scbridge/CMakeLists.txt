cmake_minimum_required(VERSION 3.13)
# pico_sdk_import.cmake is a small, location-independent file (a copy of
# <SDK>/external/pico_sdk_import.cmake). We reuse the vendor's copy instead
# of duplicating it at the repo root.
include(third_party/RP2350-USB-A/examples/pico_sdk_import.cmake)
project(steamcontroller C CXX ASM)

pico_sdk_init()

# Pico-PIO-USB (Waveshare RP2350-USB-A) — INTERFACE library with the
# PIO programs + host/device driver
add_subdirectory(third_party/RP2350-USB-A ${CMAKE_BINARY_DIR}/pico_pio_usb)

# M0.1 vendor reference demo (kept for comparison / fallback flashing)
add_subdirectory(third_party/RP2350-USB-A/examples/host_hid_to_device_cdc
                ${CMAKE_BINARY_DIR}/host_hid_to_device_cdc)

# M0.2+ our bridge firmware (grows into the final SC -> X360 dongle)
add_subdirectory(firmware/bridge ${CMAKE_BINARY_DIR}/bridge)
