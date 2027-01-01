# HartBeet

A **Call of Duty–style Heartbeat Sensor** built in **Rust (Embassy)** using a **Raspberry Pi Pico WH** and a **24 GHz HLK-LD2450 mmWave radar** module.

The Pico WH reads live 2D target coordinates (`X`, `Y`, speed) from the HLK-LD2450 over `UART0` at `256000` baud, joins your Wi-Fi network, and hosts a lightweight HTTP web server rendering an interactive phosphor CRT radar UI with optional Web Audio proximity pings.

## Wiring Diagram

![Wiring Diagram](wiring-diagram.svg)

| HLK-LD2450 Pin (2×4 Header) | Connects To | Breadboard Hole | Pico WH Pin |
| :--- | :--- | :--- | :--- |
| **`5V`** *(top-left, next to diode)* | `VBUS` (5V) | `i1` / `j1` | Pin 40 |
| **`GND`** *(bottom-left)* | `GND` | `i3` / `j3` | Pin 38 |
| **`TX`** *(2nd down, right column)* | `GP1` (`UART0 RX`) | `a2` / `b2` | Pin 2 |
| **`RX`** *(top-right)* | `GP0` (`UART0 TX`) | `a1` / `b1` | Pin 1 |

> **Note:** Power the HLK-LD2450 on its `5V` pin (not `3.3V`), and use female-to-male jumper wires (or straddle the breadboard center gap) so the 2×4 header columns do not short together.

## Build & Flash

1. Hold **BOOTSEL** on the Pico WH while plugging it into USB, then mount `RPI-RP2` (e.g. `udisksctl mount -b /dev/sda1`).
2. Build and flash with your Wi-Fi credentials:

```bash
WIFI_SSID="your-ssid" WIFI_PASSWORD="your-password" cargo run --release --offline
```

3. Once connected to Wi-Fi and assigned a DHCP address, the Pico WH's onboard green LED turns solid ON. Open `http://<pico-ip>/` in your browser.

## License

**All Rights Reserved.** See [LICENSE](LICENSE) for full terms.
