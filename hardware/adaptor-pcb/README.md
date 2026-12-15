# Adapter PCB (aircraft)

A small adapter board that carries the ESP32 development board and the nRF24L01 radio on the aircraft and connects them to the rest of the flight electronics, so nothing is held together by loose jumper wires.

![Adapter PCB fitted in the Versa Wing](../../docs/images/FT_Versa_RX.jpg)

| | |
|---|---|
| Size | 75 × 40 mm, rounded corners |
| Layers | 2 |
| Mounting | 4 holes, 2.4 mm |
| Designed in | EasyEDA Pro (June 2025) |

## Files

- [`ESP32RX-Gerber.zip`](ESP32RX-Gerber.zip): Gerber and drill files, ready to upload to a PCB maker such as JLCPCB. See EasyEDA's guide on [ordering a PCB](https://prodocs.easyeda.com/en/pcb/order-order-pcb/index.html).

The pin assignments on the board match the wiring table in the [main README](../../README.md#wiring).
