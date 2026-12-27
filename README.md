# USB_PD_LAPTOP_CHARGER_FIRMWARE

Generic USB-C PD sink controller firmware for `CH32X035F8U6` with Dell 1-Wire and HP Smart-Pin profile output.

> Note: This README is an AI-generated placeholder/template. It will be updated later — **works soon™**.

## Credits
- USB-PD sink logic based on / adapted from open-source `usbpd_sink` implementations for WCH `CH32X035` / similar RISC-V MCUs (exact upstream repo/author to be filled in once verified).

## Layout
- `src/main.c` — main loop, LED status, power gate, PD polling
- `src/usbpd_sink.c` & `include/usbpd_sink.h` — PD sink driver (WIP)
- `include/Dell_onewire.h` — 1-Wire profile helper (WIP)

## Build & Flash
```bash
platformio run --target upload --upload-port /dev/ttyACM0git