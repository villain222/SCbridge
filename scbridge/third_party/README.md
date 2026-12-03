# third_party

## RP2350-USB-A (vendored)

Waveshare's RP2350-USB-A driver/demo, including the PIO-USB host/device stacks
and `pico_sdk_import.cmake`. Vendored because it is small and the build depends
on its exact version (driver 0.5.3). The `patches/` folder contains the TinyUSB
changes this version needs.

## pico_sdk (fetch it, do not commit it)

The Pico SDK is ~260 MB and contains its own git history, so it is not vendored.
Clone it into this folder:

```powershell
git clone https://github.com/raspberrypi/pico-sdk third_party/pico_sdk
git -C third_party/pico_sdk submodule update --init --recursive
```

Then apply the two required patches (idempotent — safe to re-run):

```powershell
.\tools\apply-pico-sdk-patches.ps1
```

| Patch | Where | Why |
|---|---|---|
| `pico_sdk-gcc16-cstdint.patch` | `third_party/pico_sdk` | pioasm needs `<cstdint>` with newer GCC |
| `pico_sdk-hcd-pio-usb.patch` | `pico_sdk/lib/tinyusb` | Waveshare 0.5.3 has no frame-number or abort-transfer calls, plus the diagnostic attach/detach counters |

Both patch paths are relative to the SDK root, so they must be applied from the
repository root with the bundled `git` (or any Git for Windows).

## Pico-PIO-USB (optional reference)

`third_party/Pico-PIO-USB` is only used as a reference; the build uses the copy
inside `RP2350-USB-A`. It is git-ignored and can be cloned separately if needed.
