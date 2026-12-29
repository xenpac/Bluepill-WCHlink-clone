# WCH-LinkE Bluepill Clone (STM32F103), USB Debug Probe & Composite UART    

A bare-metal **WCH-LinkE (`1A86:8010`)** composite USB debug probe and UART-to-USB bridge running on an **STM32F103C6/8 (Bluepill)** board at 72 MHz.

## Features
* **Auto-Detecting 1-Wire SWIO & 2-Wire SDI:** Supports both 1-wire SWIO (`PB11`) and 2-wire clocked SDI (`PB11` `SWDIO` + `PB1` `SWCLK`)
* compatible with `minichlink`, `minichlink -T` debug printf terminal, and WCH/MounRiver tools.
* **Batched DMI Execution:** Processes up to seven packed 9-byte `0x08` DMI register commands per 64-byte USB packet.
* **Supported WCH RISC-V Families:**
  * **1-Wire SWIO:** `CH32V003`, `CH32V002` / `V004` / `V005` / `V006` / `V007`, `CH32X033` / `X035`, `CH32L103`
  * **2-Wire SDI:** `CH32V203` / `V208`, `CH32V303` / `V305` / `V307`
* **Composite USB CDC-ACM Virtual COM Port:** Simultaneous 115200 baud (`8N1`) hardware UART bridge (`USART1`) with lock-free ring buffers (512B TX / 256B RX) and hardware USB `NAK` flow control.
* **Status LED (`PC13`):** 1 Hz heartbeat when idle; solid/flickering ON during SWIO or UART traffic.

---
![image](img2.jpg)
## Hardware Wiring (Bluepill ↔ Target)

> **Important:** Add an external **2.2 kΩ pull-up resistor** between **`PB11` (`SWIO`)** and **`3.3V`**. Both `PB11` and `PB10` are configured as **Open-Drain (50 MHz)**.

| Bluepill Pin | Bluepill Header | Function | Direction | Target Pin (CH32V003 / CH32V006 TSSOP20) |
| :--- | :--- | :--- | :--- | :--- |
| **`GND`** | Pin 19 (G) | Common Ground | — | **Pin 7** (`VSS` / `GND`) |
| **`3.3V`** | Pin 18 (3.3) | Target Power (3.3V) | Output → | **Pin 9** (`VDD` / `VCC`) |
| **`PB1`** | Pin 14 (B1) | **SCLK** (Push-Pull)(optional) |Output| for 2-wire WCH-chips|
| **`PB11`** | Pin 16 (B11) | **SWIO** (+ 2.2 kΩ pull-up to 3.3V) | Bidir OD ↔ | **Pin 18** (`PD1` / `SWIO`) |
| **`PB10`** | Pin 15 (B10) | **NRST** (Hardware Reset, optional) | Output OD → | **Pin 4** (`PD7` / `NRST`) |
| **`PA9`** | Pin 30 (A9) | **USART1 TX** (Probe → Target) | Output → | **Pin 3** (`PD6` / `USART1_RX`) |
| **`PA10`** | Pin 31 (A10) | **USART1 RX** (Target → Probe) | Input ← | **Pin 2** (`PD5` / `USART1_TX`) |
| **`PA11`** | Pin 32 (A11) | USB `D-` | USB | Host USB `D-` |
| **`PA12`** | Pin 33 (A12) | USB `D+` (1.5 kΩ pull-up to 3.3V) | USB | Host USB `D+` |
| **`PA13` / `PA14`** | SWD Header | ST-Link `SWDIO` / `SWCLK` | Debug | ST-Link Programmer |
| **`PC13`** | On-board LED | Status / Busy Indicator (Active Low) | Output OD | — |

---

## USB Composite Interface Layout (`VID 0x1A86`, `PID 0x8010`)

| Interface | Class | Endpoints | Max Packet | Purpose |
| :--- | :--- | :--- | :--- | :--- |
| **Interface 1** | Vendor Specific (`0xFF`) | `0x01` OUT / `0x81` IN | 64 Bytes | WCH-LinkE SWIO Command & Data (`minichlink`) |
| **Interface 2** | Vendor Specific (`0xFF`) | `0x02` OUT / `0x82` IN | 64 Bytes | Reserved WCH-Link Bulk Data Endpoints |
| **Interfaces 3 & 4** | CDC-ACM (`0x02` / `0x0A`) | `0x03` OUT (32B) / `0x83` IN (64B) / `0x84` IN (32B) | 32–64 Bytes | Virtual COM Port (`115200 8N1` bridged to `USART1`) |

---
![image](img1.jpg)
## Flashing the WCHlink Probe (via cmsis-dap dongle & OpenOCD)

### Full Chip Erase
```bash
openocd -f interface/cmsis-dap.cfg -f target/stm32f1x.cfg -c "init; reset halt; flash erase_sector 0 0 last; exit"
```

### Program & Verify Firmware
```bash
openocd -f interface/cmsis-dap.cfg -f target/stm32f1x.cfg -c "program build/main.hex verify reset exit"
```

---

## Usage Examples of the WCHlink dongle:

### Flash & Verify CH32xxx Target Firmware (`minichlink`)
```bash
minichlink -w firmware.bin flash -b
```

### Open SWIO Debug Terminal (`FUNCONF_USE_DEBUGPRINTF = 1`)
```bash
minichlink -T
```

### Monitor Target Hardware UART (`PD5` / `PD6`)
Open the enumerated **WCH-Link Virtual COM Port** in Termite or PuTTY at **`115200` baud, `8N1`**.



----

## Default Release build (-O2 -flto -DNDEBUG) -> build/main.hex & build/main.bin
make

## Build with a custom output firmware name -> build/wchlink_clone.hex
make TARGET_NAME=wchlink_clone

## Debug build (-Og -ggdb3, LTO disabled for GDB stepping)
make clean && make DEBUG=1

## Full chip erase via OpenOCD (CMSIS-DAP)
make erase

## Program & verify probe firmware via OpenOCD (CMSIS-DAP)
make flash
