/*
 * tusb_config.h — TinyUSB configuration for the bridge firmware.
 *
 * Based on the Waveshare RP2350-USB-A host_hid_to_device_cdc demo config
 * (MIT licensed).
 *
 * M0.3: Type-C presents a vendor-specific Xbox 360 (XInput) device
 * (CFG_TUD_VENDOR, one 0xFF/0x5D/0x01 interface carrying an inline XID and
 * two interrupt endpoints). No CDC console in M0.3 — the Type-C face is a
 * pure X360 device, exactly like a real controller, and all verification is
 * host-side. Type-A stays a PIO-USB host for the Steam Controller
 * (unchanged from M0.2).
 */

#ifndef _TUSB_CONFIG_H_
#define _TUSB_CONFIG_H_

#ifdef __cplusplus
 extern "C" {
#endif

//--------------------------------------------------------------------
// COMMON CONFIGURATION
//--------------------------------------------------------------------

#define CFG_TUSB_OS               OPT_OS_PICO

// Enable device stack (X360 vendor device on native USB / Type-C)
#define CFG_TUD_ENABLED     1

// Enable host stack with PIO-USB (Type-A port, Steam Controller)
#define CFG_TUH_ENABLED     1
#define CFG_TUH_RPI_PIO_USB 1

// CFG_TUSB_DEBUG is defined by compiler in DEBUG build
// #define CFG_TUSB_DEBUG           0

/* USB DMA on some MCUs can only access a specific SRAM region with restriction on alignment.
 * Tinyusb use follows macros to declare transferring memory so that they can be put
 * into those specific section.
 * e.g
 * - CFG_TUSB_MEM_SECTION : __attribute__ (( section(".usb_ram") ))
 * - CFG_TUSB_MEM_ALIGN   : __attribute__ ((aligned(4)))
 */
#ifndef CFG_TUSB_MEM_SECTION
#define CFG_TUSB_MEM_SECTION
#endif

#ifndef CFG_TUSB_MEM_ALIGN
#define CFG_TUSB_MEM_ALIGN          __attribute__ ((aligned(4)))
#endif

//--------------------------------------------------------------------
// DEVICE CONFIGURATION
//--------------------------------------------------------------------

// Full-speed EP0 = 64 (TinyUSB default, and the RP2040/2350 SIE's native EP0
// packet size). Do NOT use 8 here: the RP2040 dcd + Windows mishandle
// multi-packet EP0 IN at 8-byte packet size (our 12-byte device descriptor
// "worked" but the 49-byte config descriptor failed with
// "invalid USB configuration descriptor" — TinyUSB issue #184 class). The real
// X360's EP0=8 is irrelevant to the host-side identity check; espp (ESP32)
// and VIIPER (RP2040) both enumerate as 0x045E:0x028E fine with EP0=64.
#ifndef CFG_TUD_ENDPOINT0_SIZE
#define CFG_TUD_ENDPOINT0_SIZE    64
#endif

//------------- BUILD VARIANT -------------//
// BRIDGE_DIAG_CDC selects which Type-C face the firmware presents:
//
//   0 (default) → production dongle: pure Xbox 360 (XInput) device,
//                 Microsoft 0x045E:0x028E, no CDC.
//   1           → M1 diagnostic build: CDC-ACM console only, own identity
//                 0x1209:0x5C61. Windows/Linux/macOS bind their in-box
//                 usb-serial driver with no INF, so we get a COM port and can
//                 stream raw Steam Controller reports (incl. IMU bytes).
//                 The XInput face is compiled out so no Xbox driver can claim
//                 the device and hide the serial interface (that is exactly
//                 what happened with the earlier 0x045E composite attempt).
//
// Set with -DBRIDGE_DIAG_CDC=ON on the CMake line, or by the bridge_diag
// target in firmware/bridge/CMakeLists.txt (both variants are built there).
#ifndef BRIDGE_DIAG_CDC
#define BRIDGE_DIAG_CDC          0
#endif

//------------- CLASS -------------//
// The Xbox 360 (XInput) face is a vendor-specific interface (0xFF/0x5D/0x01)
// with an inline XID descriptor and two interrupt endpoints. TinyUSB's
// built-in vendor class (vendord_open) parses our raw config descriptor,
// skips the XID blob (a non-endpoint descriptor) and opens exactly the
// endpoints we declare, so the canonical 0x81 IN / 0x01 OUT addresses work.
//
// The two classes are mutually exclusive: production = vendor only,
// diagnostic = CDC only. Windows binds a single driver per physical device
// by VID/PID, so a vendor+XInput device can never also expose a COM port.
#define CFG_TUD_VENDOR           (BRIDGE_DIAG_CDC ? 0 : 1)

// First interface number owned by the CDC function. With the vendor face
// compiled out the CDC pair starts at 0 (control itf 0 / data itf 1).
#define _CFG_TUD_CDC_ITF_BASE    0

// M1-DIAG: CDC console used only to watch raw SC input reports (incl. IMU
// bytes) while we locate the gyro fields. Never enabled in production builds.
#define CFG_TUD_CDC              (BRIDGE_DIAG_CDC ? 1 : 0)
#define CFG_TUD_CDC_RX_BUFSIZE   64
#define CFG_TUD_CDC_TX_BUFSIZE   1024

// Endpoint + FIFO sizes (X360 reports are 20 B IN / 8 B OUT; 64 covers both)
#define CFG_TUD_VENDOR_EPSIZE     64
#define CFG_TUD_VENDOR_RX_BUFSIZE 64
#define CFG_TUD_VENDOR_TX_BUFSIZE 64

//--------------------------------------------------------------------
// HOST CONFIGURATION
//--------------------------------------------------------------------

// Size of buffer to hold descriptors and other data used for enumeration
#define CFG_TUH_ENUMERATION_BUFSIZE 256

#define CFG_TUH_HUB                 1
// max device support (excluding hub device)
#define CFG_TUH_DEVICE_MAX          (CFG_TUH_HUB ? 4 : 1) // hub typically has 4 ports

#define CFG_TUH_HID                  4
#define CFG_TUH_HID_EPIN_BUFSIZE    64
#define CFG_TUH_HID_EPOUT_BUFSIZE   64

#ifdef __cplusplus
 }
#endif

#endif /* _TUSB_CONFIG_H_ */
