# USB_PD_LAPTOP_CHARGER_V2

Generic USB-C PD sink controller firmware for `CH32X035F8U6` with Dell 1-Wire and HP Smart-Pin profile output.

Status: **WIP / "works soon™"** — core PD sink negotiation and LED indicators are in place; edge cases and hardware/protocol tuning are still placeholder.

## Layout
- `src/main.c` — main loop, LED status, power gate, PD polling
- `src/usbpd_sink.c` & `include/usbpd_sink.h` — PD sink driver (placeholder/evolving)
- `include/Dell_onewire.h` — 1-Wire profile helper (placeholder/evolving)

## Build & Flash
```bash
platformio run --target upload --upload-port /dev/ttyACM0