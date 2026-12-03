/*
 * usb_descriptors.c — device-side (Type-C) USB descriptors for the bridge.
 *
 * Two build variants, selected by BRIDGE_DIAG_CDC (see tusb_config.h):
 *
 *   BRIDGE_DIAG_CDC = 0  → production dongle
 *       Microsoft 0x045E:0x028E. Single vendor interface (0xFF/0x5D/0x01)
 *       carrying the inline XID descriptor + two interrupt endpoints. Windows
 *       XUSB / Linux xpad / macOS IOKit pick it up with no driver install.
 *
 *   BRIDGE_DIAG_CDC = 1  → M1 diagnostic build
 *       Own identity 0x1209:0x5C61 with a single CDC-ACM function
 *       (control interface 0 + data interface 1). Windows/Linux/macOS bind
 *       their in-box usb-serial driver automatically, giving us a COM port
 *       to stream raw Steam Controller reports over. The XInput face is
 *       compiled out on purpose: Windows binds one driver per physical
 *       device by VID/PID, and XUSB hid the CDC interface when both were
 *       offered under 0x045E:0x028E.
 *
 * The config descriptor is emitted as raw bytes: TinyUSB's TUD_VENDOR_DESCRIPTOR
 * macro uses BULK endpoints + subclass 0x00 and has no room for the XID, so it
 * cannot be used for XInput. TinyUSB's vendord_open() only checks
 * bInterfaceClass == 0xFF, skips non-endpoint descriptors (the XID blob is
 * safe), and opens exactly the endpoint addresses we declare.
 */

#include <string.h>

#include "tusb.h"

#if CFG_TUD_VENDOR
  // Canonical wired Xbox 360 identity (host driver matching depends on it).
  #define USB_VID           0x045E
  #define USB_PID           0x028E
  #define USB_MANUFACTURER  "Microsoft"
  #define USB_PRODUCT       "Xbox 360 Controller"
#else
  // Diagnostic-only identity (pid.codes test VID). Nothing host-side matches
  // on it, so the in-box CDC driver binds by interface class alone.
  #define USB_VID           0x1209
  #define USB_PID           0x5C61
  #define USB_MANUFACTURER  "SteamController"
  #define USB_PRODUCT       "SC diag console"
#endif

#define USB_BCD   0x0200

//--------------------------------------------------------------------+
// Device Descriptors
//--------------------------------------------------------------------+
tusb_desc_device_t const desc_device =
{
  .bLength            = sizeof(tusb_desc_device_t),
  .bDescriptorType    = TUSB_DESC_DEVICE,
  .bcdUSB             = USB_BCD,

  // Interface-level class coding (each function carries its own class).
  // Matching a genuine pad's 0xFF/0xFF/0xFF here was tried and made no
  // difference to rumble, so the known-good 0/0/0 is kept.
  .bDeviceClass       = 0x00,
  .bDeviceSubClass    = 0x00,
  .bDeviceProtocol    = 0x00,

  .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,

  .idVendor           = USB_VID,
  .idProduct          = USB_PID,
  .bcdDevice          = 0x0114,

  .iManufacturer      = 0x01,
  .iProduct           = 0x02,
  .iSerialNumber      = 0x00,

  .bNumConfigurations = 0x01
};

// Invoked when received GET DEVICE DESCRIPTOR
uint8_t const * tud_descriptor_device_cb(void)
{
  return (uint8_t const *) &desc_device;
}

// EXPERIMENT (default 0): a real 360 pad exposes four interfaces; the M0.3
// shape exposes one. This adds the three missing interface *shells* (no
// endpoints) so bNumInterfaces matches a genuine pad, to test whether xusb
// gates its rumble/LED output path on the interface set. Nothing else changes,
// and the extra interfaces have no pipes for the host to poll.
#ifndef INTERFACE_PROBE
#define INTERFACE_PROBE 0
#endif

//--------------------------------------------------------------------+
// Configuration Descriptor (raw bytes)
//--------------------------------------------------------------------+
//   XInput block (CFG_TUD_VENDOR):
//     9  config header
//     9  interface  (0xFF / 0x5D / 0x01, 2 endpoints)
//    17  XID descriptor (inline)
//     7  endpoint IN  0x81, interrupt, 32 B, bInterval 4
//     7  endpoint OUT 0x01, interrupt, 32 B, bInterval 8
//   = 49 total
//
//   CDC block (CFG_TUD_CDC, TUD_CDC_DESC_LEN = 66):
//     8  interface association (itf base, 2 interfaces)
//     9  CDC control interface
//    19  4 class-specific function descriptors (Header / Call Mgmt / ACM / Union)
//     7  notification endpoint (interrupt IN)
//     9  CDC data interface
//     7  bulk OUT endpoint
//     7  bulk IN endpoint
//   = 66 total

#if CFG_TUD_CDC
  // CDC endpoint addresses. With the vendor face compiled out these cannot
  // collide with anything, but keep them distinct for readability.
  #define EPNUM_CDC_NOTIF   0x83
  #define EPNUM_CDC_OUT     0x04
  #define EPNUM_CDC_IN      0x82
  #define CDC_ITF_COUNT     2
#else
  #define CDC_ITF_COUNT     0
#endif

// NOTE: TUD_CDC_DESC_LEN counts only the CDC function block (IAD + 2 interfaces
// + 4 class-specific descriptors + 3 endpoints = 66 B). The 9-byte configuration
// header and the 40-byte XInput block (interface + XID + 2 endpoints) are extra.
// Getting this wrong makes the host truncate its descriptor walk (Code 43).
#define CONFIG_TOTAL_LEN  ( 9 + (CFG_TUD_VENDOR ? 40 : 0) + \
                            (CFG_TUD_VENDOR ? (INTERFACE_PROBE ? 27 : 0) : 0) + \
                            (CFG_TUD_CDC ? TUD_CDC_DESC_LEN : 0) )
#define CONFIG_NUM_ITF    ( (CFG_TUD_VENDOR ? (INTERFACE_PROBE ? 4 : 1) : 0) + CDC_ITF_COUNT )

uint8_t const desc_fs_configuration[] =
{
  // [0]  Configuration descriptor header (exactly 9 bytes — bLength=9)
  0x09, TUSB_DESC_CONFIGURATION,
  U16_TO_U8S_LE(CONFIG_TOTAL_LEN),
  CONFIG_NUM_ITF,                   // bNumInterfaces: vendor(1) + CDC(2) as compiled
  0x01,                             // bConfigurationValue  (MUST be present & non-zero)
  0x00,                             // iConfiguration
  0x80,                             // bmAttributes: bus-powered, no remote wake
  0x32,                             // bMaxPower: 100 mA (50 x 2)

#if CFG_TUD_VENDOR
  // [9]  Interface descriptor: vendor-specific XInput
  0x09, TUSB_DESC_INTERFACE,
  0x00,                             // bInterfaceNumber
  0x00,                             // bAlternateSetting
  0x02,                             // bNumEndpoints
  0xFF, 0x5D, 0x01,                 // class / subclass / protocol (XInput)
  0x00,                             // iInterface

  // [18] XID descriptor (17 bytes), inline in the config descriptor
  0x11, 0x21,                       // bLength, bDescriptorType (XID)
  0x00,                             // bCDInterface
  0x01,                             // bCDSubClass (wired)
  0x01,                             // bCDProtocol
  0x25,                             // bMaxLength
  0x81,                             // bMaxReportLength
  0x14,                             // bPOLL
  0x00, 0x00, 0x00, 0x00,
  0x13, 0x01, 0x08, 0x00, 0x00,

  // [35] Endpoint IN: 0x81, interrupt, 32 B, bInterval 4 (frames)
  0x07, TUSB_DESC_ENDPOINT,
  0x81,                             // bEndpointAddress
  0x03,                             // bmAttributes: interrupt
  U16_TO_U8S_LE(32),                // wMaxPacketSize
  0x04,                             // bInterval

  // [42] Endpoint OUT: 0x01, interrupt, 32 B, bInterval 8 (frames)
  0x07, TUSB_DESC_ENDPOINT,
  0x01,                             // bEndpointAddress
  0x03,                             // bmAttributes: interrupt
  U16_TO_U8S_LE(32),                // wMaxPacketSize
  0x08,                             // bInterval
#if INTERFACE_PROBE
  // Interface 1: headset / expansion (real pad has 4 endpoints; shells only)
  0x09, TUSB_DESC_INTERFACE,
  0x01, 0x00, 0x00, 0xFF, 0x5D, 0x03, 0x00,
  // Interface 2: unknown, one IN endpoint on a real pad
  0x09, TUSB_DESC_INTERFACE,
  0x02, 0x00, 0x00, 0xFF, 0x5D, 0x02, 0x00,
  // Interface 3: security method, no endpoints on a real pad
  0x09, TUSB_DESC_INTERFACE,
  0x03, 0x00, 0x00, 0xFF, 0xFD, 0x13, 0x00,
#endif
#endif

#if CFG_TUD_CDC
  /* ---- M1-DIAG: CDC-ACM console ---------------------------------------- */
  TUD_CDC_DESCRIPTOR(_CFG_TUD_CDC_ITF_BASE, 3 /*iInterface: "SC diag console"*/,
                     EPNUM_CDC_NOTIF, 8, EPNUM_CDC_OUT, EPNUM_CDC_IN, 64)
#endif
};

uint8_t const * tud_descriptor_configuration_cb(uint8_t index)
{
  (void) index;
  return desc_fs_configuration;
}

//--------------------------------------------------------------------+
// String Descriptors
//--------------------------------------------------------------------+

char const* string_desc_arr [] =
{
  (const char[]) { 0x09, 0x04 }, // 0: is supported language is English (0x0409)
  USB_MANUFACTURER,              // 1: Manufacturer
  USB_PRODUCT,                   // 2: Product
#if CFG_TUD_CDC
  "SC diag console",             // 3: CDC interface (M1-DIAG only)
#endif
};

static uint16_t _desc_str[32];

uint16_t const* tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
  (void) langid;

  uint8_t chr_count;

  if ( index == 0)
  {
    memcpy(&_desc_str[1], string_desc_arr[0], 2);
    chr_count = 1;
  }else
  {
    if ( !(index < sizeof(string_desc_arr)/sizeof(string_desc_arr[0])) ) return NULL;

    const char* str = string_desc_arr[index];

    // Cap at max char
    chr_count = (uint8_t) strlen(str);
    if ( chr_count > 31 ) chr_count = 31;

    // Convert ASCII string into UTF-16
    for(uint8_t i=0; i<chr_count; i++)
    {
      _desc_str[1+i] = str[i];
    }
  }

  // first byte is length (including header), second byte is string type
  _desc_str[0] = (TUSB_DESC_STRING << 8 ) | (2*chr_count + 2);

  return _desc_str;
}
