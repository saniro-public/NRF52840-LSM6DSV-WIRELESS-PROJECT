# SGB Wireless 1000 Hz RF Firmware (nRF52840 TX + Holyiot nRF52840 RX)

Builds both sides of a **1000 Hz 2.4 GHz Nordic ESB (2 Mbps GFSK)** wireless link automatically using GitHub Actions—no local SDK installation required.

## What's included
- **`sgb_tx/`** — Transmitter firmware for your ProMicro nRF52840 StackedSPI (`SCK=P0.22, MOSI=P0.24, MISO=P0.11, CS=P1.00`) + **LSM6DSV** @ **1920 Hz** with native hardware gyro **LPF1** enabled (`CTRL6=0x24`, `CTRL7=0x01`) and 400 ms boot ZRO auto-calibration. Outputs all 3 orientation builds (`normal`, `inverted`, `handheld`).
- **`holyiot_rx/`** — Receiver firmware for your **Holyiot nRF52840** USB dongle. Receives 2 Mbps ESB packets and outputs a **1000 Hz 64-byte DS4 USB HID** stream (`VID=0x054C, PID=0x05C4`, displays as **`SGB`**) synchronized directly to the USB IN endpoint completion interrupt.
- Both firmwares support typing **`dfu`** in PuTTY over USB CDC to jump straight back into the UF2 bootloader.

## How to build on an empty GitHub repo
1. Create an empty repository on GitHub (e.g., `sgb-wireless-rf`).
2. Extract this ZIP into that repository and push to `main` (or upload the files directly via GitHub's web UI).
3. Open the **Actions** tab on GitHub—the **Build SGB Wireless RF Firmware** workflow runs automatically (~2 minutes).
4. Download the **`sgb-wireless-rf-firmware`** artifact ZIP from the completed run.

## Which files to flash
- **SGB tracker**: Flash `sgb-tx-<normal|inverted|handheld>-slimeuf2.uf2` (uses your ProMicro SlimeNRF UF2 family ID `0x239a00b3`; `-adauf2.uf2` is also included for standard Adafruit UF2 bootloaders).
- **Holyiot nRF52840 dongle**: Flash `holyiot-rx-sgb-ds4.uf2` (for Adafruit UF2 bootloader, e.g., Holyiot-21017) or `holyiot-rx-sgb-ds4.hex` (for nRF Connect Programmer / SWD).
