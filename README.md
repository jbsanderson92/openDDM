# openDDM — 2003–2006 Saab 9-3 (9440) Driver Door Module Protocol & Specification

[![Donate via PayPal](https://img.shields.io/badge/Donate-PayPal-00457C?style=for-the-badge&logo=paypal&logoColor=white)](https://www.paypal.com/donate/?business=KK8LANY5RT7ZC&no_recurring=0&item_name=to+support+more+3AM+projects&currency_code=USD)

Open-source, clean-room technical specification for the **Driver Door Module (DDM)** on the **2003–2006 Saab 9-3 (9440)** (`SW Rev. 12772005 BA`, Sedan / SportCombi Wagon, Motorola/Freescale `MC68HC908AZ60A`), documented from bench diagnostics and observable I-Bus telemetry. Defines all 6 non-security I-Bus transmit handles, 16 receive handles, the master door/window/mirror/lock switch broadcast (`0x320`), LHD/RHD auto-adaptation (`0x210 b5[7]`), Hall-effect anti-pinch window control, and GMLAN `0xAE` (`DeviceControl`) CPID overrides (`@0x31E5`).

> [!CAUTION]
> **Safety & Hardware Note:** This specification is provided "as is" without warranty of any kind; use at your own risk. The DDM drives high-torque window regulator motors, door lock/deadlock actuators, and heated/folding mirror servos. **Always prefer `CPID 0x01` (Virtual Door Switch Override)** over direct H-bridge override `CPID 0x08`: `CPID 0x01` routes through the factory Hall-effect end-stop and anti-pinch safety pipeline, whereas `CPID 0x08` drives the motor H-bridge directly at 100% PWM (`$0BA7 = 0x64`) and requires an extended diagnostic session (`$10`). Always enforce touch-release / deadman fail-safes (`02 AE 00`) when commanding window motion.

---

## Table of Contents

- [1. System Architecture & Node Identity](#1-system-architecture--node-identity)
- [2. MCU Architecture & Memory Map (`12772005 BA`)](#2-mcu-architecture--memory-map-12772005-ba)
- [3. CAN Protocol Specification (TX & RX Matrices)](#3-can-protocol-specification-tx--rx-matrices)
  - [3.1 Transmit Matrix — DDM → I-Bus (`0x32FF`, 6 Handles)](#31-transmit-matrix--ddm--i-bus-0x32ff-6-handles)
  - [3.2 Receive Matrix — I-Bus → DDM (`0x337C`, 16 Handles)](#32-receive-matrix--i-bus--ddm-0x337c-16-handles)
- [4. Bit-Level Frame & Hardware Switch Definitions](#4-bit-level-frame--hardware-switch-definitions)
  - [4.1 `0x320` — Driver Door Master Switch & Status Broadcast (`DLC = 6`)](#41-0x320--driver-door-master-switch--status-broadcast-dlc--6)
  - [4.2 LHD / RHD Auto-Adaptation (`0x210 b5[7]`)](#42-lhd--rhd-auto-adaptation-0x210-b57)
  - [4.3 Hall-Effect Anti-Pinch Controller & Virtual Switch Registers (`$039D`–`$03A8`)](#43-hall-effect-anti-pinch-controller--virtual-switch-registers-039d03a8)
- [5. GMLAN Diagnostics & `0xAE` DeviceControl (`0x243` → `0x643` / `0x543`)](#5-gmlan-diagnostics--0xae-devicecontrol-0x243--0x643--0x543)
  - [5.1 Supported GMLAN Services & Strict `0x3E` Formatting](#51-supported-gmlan-services--strict-0x3e-formatting)
  - [5.2 Complete 9-Entry `0xAE` CPID Table (`@0x31E5`)](#52-complete-9-entry-0xae-cpid-table-0x31e5)
  - [5.3 Fail-Safe Zero-DTC Driver Window Actuation Recipe (`CPID 0x01`)](#53-fail-safe-zero-dtc-driver-window-actuation-recipe-cpid-0x01)
- [6. Platform-Agnostic C99 Reference Implementation](#6-platform-agnostic-c99-reference-implementation)
- [7. Saab 9-3 (9440) Open-Source Ecosystem](#7-saab-9-3-9440-open-source-ecosystem)
- [8. Support, Legal Notice & Disclaimer](#8-support-legal-notice--disclaimer)

---

## 1. System Architecture & Node Identity

The DDM sits inside the driver door on the **I-Bus** (`33.333 kbps` SWCAN with HVWU). In addition to driving the local driver window regulator, central lock/deadlock motor, mirror actuators, and door warning lamp, it acts as the **master switch pack broadcaster** (`0x320`) for passenger and rear door switches (`PDM`, `RLDM`, `RRDM`), mirror fold/adjust controls, and central locking.

| Parameter | Value |
| :--- | :--- |
| **Component Reference** | `702D` (DDM — Driver Door Module) |
| **MCU** | **Motorola / Freescale `MC68HC908AZ60A`** (`68HC08AZ60`, 8-bit Big-Endian, integrated `MSCAN08`) |
| **Software Revision** | **`12772005 BA`** (Sedan / SportCombi Wagon) |
| **Physical Bus** | **I-Bus** (`33.333 kbps` GMLAN SWCAN + HVWU, 11-bit standard IDs) |
| **VNMF Node ID** | `0x03` (`0x623` heartbeat, `3000 ms` awake) |
| **Node-Alive ID** | `0x573` (`DLC = 1`, `0x20` healthy) |
| **GMLAN Diagnostics** | Physical RX **`0x243`** → USDT **`0x643`**, UUDT **`0x543`**; Functional **`0x101`** |

---

## 2. MCU Architecture & Memory Map (`12772005 BA`)

On the `MC68HC908AZ60A` (`VMA 0x0E00`–`0xE54A`), standard 11-bit CAN IDs are stored in split `HI[]` / `LO[]` tables matching the `MSCAN08` `IDR0`/`IDR1` layout:

```text
CAN_ID = (HI[i] << 3) | (LO[i] >> 5)
```

| Address Range | Region & Purpose |
| :--- | :--- |
| `0x0050`–`0x00CB` | Direct-page RAM: I-Bus RX frames (`$0095`–`$00B4`) and **`0x320`** TX buffer (`$00C6`–`$00CB`) |
| `0x0180`–`0x0181` | Mirror X/Y & folding override registers (`CPID 0x04`) |
| `0x0382`–`0x0384` | Decoded remote window switch states: `$0382` (PDM), `$0383` (RLDM), `$0384` (RRDM) |
| `0x039D`–`0x03A8` | Debounced local door switch input registers (`bit 4` / `0x10` = `0xAE` virtual override latch) |
| `0x0B51`–`0x0B69` | Extended RAM RX buffers (up to `0x520` vehicle clock @ `$0B69`) |
| `0x0BA1`–`0x0BA9` | `0xAE` output override latches: `$0BA1` lock/LED (`0x70`), `$0BA7` H-bridge PWM (`0x64` = 100%), `$0BA9` switch illumination PWM |
| `0x31E5` | 9-entry GMLAN `0xAE` (`DeviceControl`) CPID descriptor table |
| `0x32FF` | CAN Transmit descriptor table (IDs, DLCs, RAM pointers, triggers) |
| `0x337C`–`0x3445` | CAN Receive tables: split MSCAN08 IDs (`0x337C`), RAM pointers (`0x33C0`), timeouts (`0x33E2`), RX callbacks (`0x3424`) |
| `0x68EA`–`0x690C` | `0x320` master window switch packer (`$0382`–`$0384` → `$00C7`–`$00C8`) |
| `0x8104` | `TesterPresent` (`0x3E`) handler (`01 3E` → `01 7E` and resets S3 override timer) |
| `0x87BF`–`0x8C6A` | `0xAE` CPID handlers (`0x87BF` `0x01`, `0x8987` `0x04`, `0x8B01` `0x07`, `0x8B60` `0x08`, `0x8C23` `0x0B`, `0x8C6A` `0x00`) |
| `0xDDD0` / `0xE142` | ISO-TP diagnostic routers for physical (`0x243`) and functional (`0x101`) requests |

---

## 3. CAN Protocol Specification (TX & RX Matrices)

### 3.1 Transmit Matrix — DDM → I-Bus (`0x32FF`, 6 Handles)

| CAN ID | DLC | RAM Buffer | Role & Consumers | Example Payload (Hex) |
| :--- | :---: | :---: | :--- | :--- |
| `0x743` | 0–8 | — | **Engineering / Calibration Frame** | *(event)* |
| **`0x573`** | 1 | — | **DDM Node-Alive Monitor** (`b0[7:5]`, `0x20` healthy) | `20` |
| **`0x543`** | 8 | — | **GMLAN UUDT Diagnostic Stream** (DTCs & live DPIDs) | `81 00 00 00 7E 00 00 00` |
| **`0x320`** | 6 | `$00C6`–`$00CB` | **Master Door, Central Lock, Window & Mirror Switch Broadcast** | `00 00 00 00 00 00` |
| **`0x643`** | 8 | — | **GMLAN USDT Diagnostic Response** (to `0x243`) | `01 7E 00 00 00 00 00 00` |
| **`0x623`** | 8 | — | **VNMF Network Management Heartbeat** — Node `0x03` (`3000 ms`) | `00 00 00 00 00 00 00 00` |

### 3.2 Receive Matrix — I-Bus → DDM (`0x337C`, 16 Handles)

RX handles resolved from `0x337C` (IDs), `0x33C0` (RAM pointers), `0x33E2` (timeouts), and `0x3424` (callbacks):

| Idx | CAN ID | RAM Buffer | Source | Role & Signals Consumed |
| :---: | :--- | :---: | :--- | :--- |
| `00` | `0x520` | `$0B69` | BCM | Master vehicle clock & date (freeze-frame timestamping) |
| `01` | `0x480` | `$0B68` | DSM / Body | Driver seat memory / mirror position coordination flags |
| `02` | `0x470` | `$00B4` | CIM / BCM | Comfort / mirror / reverse-tilt enablement & exterior body inputs |
| `03` | `0x460` | `$0B63` | ICM2 | Interior dimmer & Night Panel illumination target for door switches |
| `04` | `0x445` | `$0B61` | BCM | Ambient outside temperature (`b0`–`b1`) |
| `05` | `0x440` | `$00AF` | Body | Comfort / vehicle body status coordination |
| `06` | `0x350` | `$00AA` | RRDM | Rear-Right Door Module status (ajar, lock, window pinch/end-stop) |
| `07` | `0x340` | `$00A5` | RLDM | Rear-Left Door Module status (ajar, lock, window pinch/end-stop) |
| `08` | `0x330` | `$00A3` | PDM | Passenger Door Module status (ajar, lock, window pinch/end-stop) |
| `09` | **`0x243`** | `0xDDD0` (ISO-TP) | Tester | **DDM Physical Diagnostic Request** (`$1A`, `$3E`, `$A9`, `$AE`, etc.) |
| `10` | `0x230` | `$0B5F` | TCM / CIM | Transmission gear / Reverse status (mirror curb-tilt coordination) |
| `11` | `0x220` | `$0B58` | CIM | Remote keyfob lock/unlock/deadlock & global comfort open/close commands |
| `12` | **`0x210`** | `$009D`–`$00A2` | BCM / CIM | Body comfort settings & **LHD/RHD layout flag (`b5[7]` = `$00A2.7`)** |
| `13` | `0x108` | `$0097` | CIM | Bridged RPM & vehicle speed (speed lock / comfort inhibit) |
| `14` | `0x101` | `0xE142` (ISO-TP) | Tester | Functional GMLAN diagnostic broadcast (`FE 01 28`, `FE 01 3E`, `FE 01 20`) |
| `15` | **`0x060`** | `$0095` | CIM | **Master Ignition & Bus Sleep State** (`00 00` = Sleep) |

---

## 4. Bit-Level Frame & Hardware Switch Definitions

### 4.1 `0x320` — Driver Door Master Switch & Status Broadcast (`DLC = 6`)

Packed into direct-page RAM `$00C6`–`$00CB`. Bytes `b1` and `b2` are built directly by `@0x68EA`–`0x690C` from decoded remote-window switch states `$0382` (PDM), `$0383` (RLDM), and `$0384` (RRDM):

| Byte | Bits | RAM | Function |
| :---: | :---: | :---: | :--- |
| **0** | `7:0` | `$00C6` | Driver door ajar switch, local central lock/unlock rocker, & deadlock status |
| **1** | `3:1` | `$00C7` | **Passenger (`PDM`) Master Window Command** (`$0382 << 1`: idle / manual up/down / express) |
| **1** | `0` | `$00C7` | **Rear Window Child-Safety Lockout Switch** (inhibits local `RLDM`/`RRDM` switches) |
| **2** | `7:5` | `$00C8` | **Rear-Left (`RLDM`) Master Window Command** (`NSA($0383) << 1`) |
| **2** | `4:2` | `$00C8` | **Rear-Right (`RRDM`) Master Window Command** (`$0384 << 2`) |
| **3** | `7:0` | `$00C9` | **Passenger Side Mirror Commands** (X/Y directional adjust & power-fold trigger for `PDM`) |
| **4–5** | `7:0` | `$00CA`–`$00CB` | Driver mirror memory/status, local anti-pinch status, & door comfort coordination flags |

### 4.2 LHD / RHD Auto-Adaptation (`0x210 b5[7]`)

Bit `7` of `0x210` byte `5` (`$00A2` bit `7`) informs both DDM and PDM whether the chassis is Left-Hand Drive (`0`) or Right-Hand Drive (`1`). Because the DDM hardware shares common switch-matrix definitions across regional assemblies, **`CPID 0x01` virtual switch bit masks swap between high nibble (`LHD`) and low nibble (`RHD`)** based on `$00A2.7`.

### 4.3 Hall-Effect Anti-Pinch Controller & Virtual Switch Registers (`$039D`–`$03A8`)

Physical door switch inputs are sampled periodically and require **two consecutive matching samples (`~20 ms` debounce)** to populate the debounced input registers `$039D`–`$03A8`. Each switch register reserves **`bit 4` (`0x10`)** as an active `0xAE` virtual-override latch:
- When `CPID 0x01` sets `bit 4` + command bits in `$039D`–`$03A8`, the DDM state machine processes the virtual press identically to holding the physical door switch.
- Full **Hall-effect pulse counting**, **upper/lower normalized end-stop limits** (`CPID 0x30`), **stall protection**, and **anti-pinch reversal** remain active at all times.

---

## 5. GMLAN Diagnostics & `0xAE` DeviceControl (`0x243` → `0x643` / `0x543`)

### 5.1 Supported GMLAN Services & Strict `0x3E` Formatting

| SID | Service | Handler / Notes |
| :---: | :--- | :--- |
| `0x04` | `ClearDiagnosticInformation` | Clears stored DDM DTCs |
| `0x10` / `0x20` | `InitiateDiagnostic` / `ReturnToNormal` | `0x10` enables `sess=1` CPIDs (`0x08`); `0x20` cancels all overrides |
| `0x1A` / `0x3B` | `ReadDID` / `WriteDID` | Part number, software version, & configuration DIDs |
| `0x28` | `DisableNormalCommunication` | Mutes periodic `0x320`/`0x573`/`0x623` TX during diagnostics |
| **`0x3E`** | **`TesterPresent`** | **Strictly 1-byte payload (`01 3E`)** checked at `0x8104` → responds `01 7E`; `02 3E 00` is rejected. Resets S3 override timer |
| `0xA9` / `0xAA` | `ReadDTC` / `ReadDPID` | Streams DTCs and live switch/Hall DPIDs on UUDT `0x543` |
| **`0xAE`** | **`DeviceControl`** | 9-entry CPID table at **`0x31E5`** |

### 5.2 Complete 9-Entry `0xAE` CPID Table (`@0x31E5`)

| CPID | Min Session (`sess`) | Payload Bytes (`plen`) | Handler VA | Target RAM Latches | Function |
| :---: | :---: | :---: | :---: | :---: | :--- |
| **`0x00`** | `0` (Default) | `0` | `0x8C6A` | `$0BA1`–`$0BA4`, `$039D`–`$03A8` `& 0xEF` | **`ReturnControlToECU`** — immediately clears all `0xAE` overrides |
| **`0x01`** | `0` (Default) | `4` | `0x87BF` | `$039D`–`$03A8` | **Virtual Door Switch Input Override** (window up/down w/ anti-pinch intact) |
| **`0x04`** | `0` (Default) | `4` | `0x8987` | `$0180`–`$0181` | **Mirror X/Y & Power-Fold Servo Override** |
| **`0x07`** | `0` (Default) | `2` | `0x8B01` | `$0BA1` (`bits 0x70`) | **Door Lock, Deadlock & Puddle/Warning LED Override** |
| **`0x08`** | `1` (Extended) | `2` | `0x8B60` | `$0BA7` (`0x64`) + output latches | **Direct H-Bridge Motor & Lock Actuator Override** (`7:6` `0x80` UP / `0x40` DOWN @ 100% PWM; disables anti-pinch!) |
| **`0x0B`** | `0` (Default) | `1` | `0x8C23` | `$0BA9` | **Switch Pack Illumination PWM Duty Override** |
| **`0x30`** | — | `5` | — | Window NVM | **Window End-Stop Normalization / Anti-Pinch Calibration** |
| **`0xEC`** | — | `1` | — | NVM | NVM / Configuration Control |
| **`0xEE`** | — | `1` | — | MCU | ECU Reset / Utility Control |

### 5.3 Fail-Safe Zero-DTC Driver Window Actuation Recipe (`CPID 0x01`)

To actuate the **Driver Window** from an external I-Bus node (e.g., an ICM2 replacement or body controller) with **zero DTCs**, **anti-pinch safety enabled**, and **no stuck-window risk**:

1. **Determine Chassis Side (`LHD` vs. `RHD`):** Track `0x210` byte `5` bit `7` (`(d[5] & 0x80) != 0`).
2. **Press / Start Motion (`0x243`):**
   - **LHD Driver UP:** `06 AE 01 40 00 60 00 00`
   - **LHD Driver DOWN:** `06 AE 01 20 00 60 00 00`
   - **RHD Driver UP:** `06 AE 01 10 00 18 00 00`
   - **RHD Driver DOWN:** `06 AE 01 08 00 18 00 00`
   *(Optional confirmation copy **`+20 ms`** later ensures 2-tick debounce alignment if a frame lands on a tick boundary.)*
3. **Hold & Keep-Alive:** Send **`01 3E 00 00 00 00 00 00`** (`TesterPresent`) every **`450 ms`** while the user actively holds the button. Enforce a local **`350 ms` deadman timeout** if UI hold heartbeats stop.
4. **Immediate Stop / Release (`ReturnControlToECU`):** On touch-up, drag-off, screen exit, or deadman timeout, immediately transmit **`02 AE 00 00 00 00 00 00`** and transmit a **safety repeat `+25 ms` later** in case the first release frame is lost on the bus.

---

## 6. Platform-Agnostic C99 Reference Implementation

```c
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

typedef enum {
    DDM_WIN_STOP = 0,
    DDM_WIN_UP   = 1,
    DDM_WIN_DOWN = 2
} ddm_win_dir_t;

typedef struct {
    bool     bus_awake;
    bool     comm_muted;
    bool     rhd_layout;       /* 0x210 b5.7 */
    bool     rear_child_lock;  /* 0x320 b1.0 */
    uint8_t  pdm_win_cmd;      /* 3-bit remote switch state -> 0x320 b1[3:1] */
    uint8_t  rldm_win_cmd;     /* 3-bit remote switch state -> 0x320 b2[7:5] */
    uint8_t  rrdm_win_cmd;     /* 3-bit remote switch state -> 0x320 b2[4:2] */
    uint32_t last_060_ms;
    uint32_t last_500ms;
    uint32_t last_3000ms;
} openddm_t;

extern void ibus_tx(uint16_t id, const uint8_t *data, uint8_t dlc);
extern void ibus_sleep(bool enable);

/* Stock-DDM External Controller: fail-safe CPID 0x01 window actuation helper */
static inline void ddm_send_win_cmd(ddm_win_dir_t dir, bool rhd_layout) {
    if (dir == DDM_WIN_STOP) {
        const uint8_t stop_f[8] = { 0x02u, 0xAEu, 0x00u, 0, 0, 0, 0, 0 };
        ibus_tx(0x243u, stop_f, 8u);
        return;
    }
    uint8_t d1, m1;
    if (!rhd_layout) {
        d1 = (dir == DDM_WIN_UP) ? 0x40u : 0x20u;
        m1 = 0x60u;
    } else {
        d1 = (dir == DDM_WIN_UP) ? 0x10u : 0x08u;
        m1 = 0x18u;
    }
    uint8_t f[8] = { 0x06u, 0xAEu, 0x01u, d1, 0x00u, m1, 0x00u, 0x00u };
    ibus_tx(0x243u, f, 8u);
}

/* Node Emulator RX handler */
static inline void openddm_on_rx(openddm_t *d, uint16_t id,
                                 const uint8_t *p, uint8_t dlc, uint32_t now_ms) {
    if (id == 0x060u && dlc >= 2u) {
        d->last_060_ms = now_ms;
        bool awake = (p[0] != 0x00u || p[1] != 0x00u);
        if (awake != d->bus_awake) {
            d->bus_awake = awake;
            ibus_sleep(!awake);
        }
    } else if (id == 0x210u && dlc >= 6u) {
        d->rhd_layout = (p[5] & 0x80u) != 0u;
    } else if (id == 0x101u && dlc >= 3u && (p[0] == 0xFEu || p[0] == 0xA0u) && (p[1] & 0xF0u) == 0x00u) {
        if (p[2] == 0x28u) d->comm_muted = true;
        if (p[2] == 0x20u) d->comm_muted = false;
    } else if (id == 0x243u && dlc >= 2u) {
        if (p[0] == 0x01u && p[1] == 0x3Eu) {
            const uint8_t ok[8] = { 0x01u, 0x7Eu, 0, 0, 0, 0, 0, 0 };
            ibus_tx(0x643u, ok, 8u);
        } else if (p[1] == 0xA9u) {
            const uint8_t no_dtcs[5] = { 0x81u, 0x00u, 0x00u, 0x00u, 0x7Eu };
            ibus_tx(0x543u, no_dtcs, 5u);
        }
    }
}

/* Node Emulator TX tick */
static inline void openddm_tick(openddm_t *d, uint32_t now_ms) {
    if (d->bus_awake && (now_ms - d->last_060_ms) > 5000u) {
        d->bus_awake = false;
        ibus_sleep(true);
        return;
    }
    if (!d->bus_awake || d->comm_muted) return;

    if ((now_ms - d->last_500ms) >= 500u) {
        uint8_t f320[6] = {
            0x00u,
            (uint8_t)(((d->pdm_win_cmd & 0x07u) << 1) | (d->rear_child_lock ? 0x01u : 0x00u)),
            (uint8_t)(((d->rldm_win_cmd & 0x07u) << 5) | ((d->rrdm_win_cmd & 0x07u) << 2)),
            0x00u, 0x00u, 0x00u
        };
        ibus_tx(0x320u, f320, 6u);
        const uint8_t alive = 0x20u;
        ibus_tx(0x573u, &alive, 1u);
        d->last_500ms = now_ms;
    }
    if ((now_ms - d->last_3000ms) >= 3000u) {
        const uint8_t vnmf[8] = {0};
        ibus_tx(0x623u, vnmf, 8u);
        d->last_3000ms = now_ms;
    }
}
```

---

## 7. Saab 9-3 (9440) Open-Source Ecosystem

This specification is part of the **openLAN93ng** clean-room vehicle network documentation suite:

| Repository | Target Module / Tool | Bus(es) | Focus |
| :--- | :--- | :---: | :--- |
| **[`openLAN93ng`](https://github.com/jbsanderson92/openLAN93ng)** | **Master Vehicle Network & DIY Guide** | P + I + O + HPD | Topology, complete CAN ID directory & clean-room analysis / memory-map guide |
| **[`openICM2`](https://github.com/jbsanderson92/openICM2)** | Infotainment Control Module 2 (`12782531 AA`) | P + I + O + HPD | Dual-bus gateway, `SID-HPD` UART protocol & Virtual O-Bus emulation |
| **[`openCIM`](https://github.com/jbsanderson92/openCIM)** | Column Integration Module (`12842079 AA`) | P + I | P↔I gateway, `SAS` (`0x130`), stalks (`0x290`/`0x2B0`/`0x2F0`) & ignition (`0x060`) |
| **[`openECU`](https://github.com/jbsanderson92/openECU)** | Trionic 8 ECM (`55569581`) | P-Bus | Dual-`MC68332` architecture, powertrain telemetry & GMLAN diagnostics |
| **[`openTCM`](https://github.com/jbsanderson92/openTCM)** | Aisin `AW55-50SN` TCM (`55560822 AA`) | P-Bus | `SH7055` CAN tables, Sentronic `+/-` shifting & manual-swap emulation |
| **[`openBCM`](https://github.com/jbsanderson92/openBCM)** | Body Control Module (`12779988 AA`) | I-Bus | Exterior lights (`0x300`), blink master (`0x211`), chimes (`0x490`) & RTC (`0x520`) |
| **[`openMIU`](https://github.com/jbsanderson92/openMIU)** | Main Instrument Unit (`12763132 AA`) | I-Bus | Cluster gauges, odometer (`0x450`), telltales & `openmiu.h` reference |
| **[`openUEC`](https://github.com/jbsanderson92/openEUC)** | Underhood Electrical Center (`12783250 BE`) | I-Bus | Front lights (`0x370`), 4-stage `78K0` output pipeline & underhood relays |
| **[`openREC`](https://github.com/jbsanderson92/openREC)** | Rear Electrical Center (`12772126 AE`) | I-Bus | Rear lamps/brake (`0x380`), `PROFET` PWM banks & `0xAE` CPID bitmaps |
| **[`openACC`](https://github.com/jbsanderson92/openACC)** | Automatic Climate Control (`12758248 CA`) | I-Bus | Climate requests (`0x400`) & 63-entry `0xAE` CPID table |
| **[`openDDM`](https://github.com/jbsanderson92/openDDM)** | Driver Door Module (`12772005 BA`) | I-Bus | *(This repository)* Master door switches (`0x320`), LHD/RHD adaptation & `CPID 0x01` window control |
| **[`openPDM`](https://github.com/jbsanderson92/openPDM)** | Passenger Door Module (`12772004 BA`) | I-Bus | Passenger door (`0x330`), curb-tilt mirror & `CPID 0x01` window control |
| **[`Saab93miuPCemu`](https://github.com/jbsanderson92/Saab93miuPCemu)** | Standalone MIU Sim-Rig Controller | I-Bus | `ESP32-S3` + `TH8056` `SWCAN` bench wiring, Arduino `TWAI` & SimHub/Python |

---

## 8. Support, Legal Notice & Disclaimer

If you find this specification useful and want to fuel more 3AM clean-room builds, consider donating via PayPal:

[![Donate via PayPal](https://img.shields.io/badge/Donate-PayPal-00457C?style=for-the-badge&logo=paypal&logoColor=white)](https://www.paypal.com/donate/?business=KK8LANY5RT7ZC&no_recurring=0&item_name=to+support+more+3AM+projects&currency_code=USD)

### Legal Notice & Trademark Disclaimer
- **Independent Clean-Room Interoperability Specification:** Created solely for vehicle diagnostics, repair, education, bench testing, and aftermarket hardware interoperability (consistent with lawful interoperability analysis principles such as 17 U.S.C. § 1201(f) and right-to-repair).
- **No OEM Assets Distributed:** No OEM firmware images, calibration archives, copyrighted code, or proprietary diagnostic software tools are hosted, distributed, or linked in this repository.
- **Security Exclusion:** Anti-theft, vehicle security, key-authentication, and access-control protocols are intentionally excluded from this documentation.
- **Trademarks:** `Saab`, `General Motors`, `GMLAN`, `Tech 2`, `Trionic`, `Aisin`, `Valeo`, `Delphi`, `Freescale`/`NXP`, `Renesas`, `NEC`, `Motorola`, `ESP32`, and all referenced part numbers are trademarks or property of their respective owners and are used nominatively solely for compatibility identification. This project is independent and not affiliated with or endorsed by any manufacturer.
- **Warranty & Safety Disclaimer:** Provided strictly **"AS IS"** without warranty of any kind, express or implied. Users are solely responsible for verifying vehicle wiring, bus termination, fusing, safety interlocks, emissions compliance, lighting/odometer regulations, and off-road or bench validation before operation. Never disable Hall-effect anti-pinch protection on an unattended vehicle, and always enforce a fail-safe deadman release when actuating power windows.
