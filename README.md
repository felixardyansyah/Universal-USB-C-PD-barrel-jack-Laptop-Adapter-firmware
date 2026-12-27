# USB_PD_LAPTOP_CHARGER_FIRMWARE

Generic USB-C PD sink controller firmware for `CH32X035F8U6` with Dell 1-Wire and HP Smart-Pin profile output.

> Note: This README is an AI-generated placeholder/template. It will be updated later — **works soon™**.

## Hardware & Enclosure
Hardware, PCB fabrication outputs, 3D shell, and media live in a separate repository: [Universal-USB-C-PD-barrel-jack-Laptop-Adapter_Hardware](https://github.com/felixardyansyah/Universal-USB-C-PD-barrel-jack-Laptop-Adapter_Hardware).

## Credits
- USB-PD PHY trigger structure adapted from [`krzysztofgawrys/ch32x035-usb-power-meter`](https://github.com/krzysztofgawrys/ch32x035-usb-power-meter).

## Layout
- `src/main.c` — main loop, LED status, power gate, PD polling
- `src/usbpd_sink.c` & `include/usbpd_sink.h` — PD sink driver (WIP)
- `include/Dell_onewire.h` — 1-Wire profile helper (WIP)

## Build & Flash
```bash
platformio run --target upload --upload-port /dev/ttyACM0