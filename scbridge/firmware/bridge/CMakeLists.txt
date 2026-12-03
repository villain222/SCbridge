# Two firmware variants are built from the same sources:
#
#   bridge       — production dongle: pure Xbox 360 (XInput) face, 0x045E:0x028E
#   bridge_diag  — M1 diagnostic build: CDC-ACM console only, 0x1209:0x5C61
#
# The variant is selected by BRIDGE_DIAG_CDC (see tusb_config.h). Do NOT pass
# CFG_TUD_CDC/CFG_TUD_VENDOR on the command line — TinyUSB reads them from
# tusb_config.h only, and redefining them there clashes.

set(target_name bridge)

function(add_bridge_variant target_name diag)
  add_executable(${target_name})

  target_sources(${target_name} PRIVATE
    bridge.c
    fw_config.c
    usb_descriptors.c
    # tinyusb PIO-USB backends (same wiring as the Waveshare demo)
    ${PICO_TINYUSB_PATH}/src/portable/raspberrypi/pio_usb/dcd_pio_usb.c
    ${PICO_TINYUSB_PATH}/src/portable/raspberrypi/pio_usb/hcd_pio_usb.c
    )

  # print memory usage, enable all warnings
  target_link_options(${target_name} PRIVATE -Xlinker --print-memory-usage)
  target_compile_options(${target_name} PRIVATE -Wall -Wextra)

  # use tinyusb implementation of the PIO-USB driver
  target_compile_definitions(${target_name} PRIVATE PIO_USB_USE_TINYUSB)

  if(diag)
    target_compile_definitions(${target_name} PRIVATE BRIDGE_DIAG_CDC=1)
  endif()

  # needed so tinyusb can find tusb_config.h
  target_include_directories(${target_name} PRIVATE ${CMAKE_CURRENT_LIST_DIR})

  target_link_libraries(${target_name} PRIVATE pico_stdlib pico_pio_usb tinyusb_device tinyusb_host)
  pico_add_extra_outputs(${target_name})
endfunction()

add_bridge_variant(${target_name} OFF)
add_bridge_variant(bridge_diag ON)
