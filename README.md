[English](README.md) | [Türkçe](README.tr.md)

# ArduPilot Quectel LG290P GNSS Driver

A native **ArduPilot (`AP_GPS`)** backend driver (`GPS_TYPE = 27`, `QuectelLG290P`) for the [Quectel LG290P (03)](https://www.quectel.com/product/gnss-lg290p/) quad-band (L1/L2/L5/E6) multi-constellation RTK GNSS receiver.

> **Target ArduPilot Version:** `ArduPilot 4.7` (`ArduPilot-4.7` branch / `Copter-4.7.3` & `Plane-4.7.3` stable, commit `7881f7523e`)  
> **Protocol Reference:** *Quectel LG290P GNSS Protocol Specification V1.0.0*

---

## Overview & Capabilities

Standard NMEA drivers (`GPS_TYPE = 5`) cannot take advantage of the LG290P's proprietary accuracy estimates, true 3D NED velocity, integer-scaled coordinates, or automated RTK configuration. `AP_GPS_QUECTEL` communicates with the receiver over NMEA 0183 V4.11 and Quectel's proprietary `$PQTM` command/message protocol (the LG290P has no binary protocol), providing full integration for single/independent Rover + RTCM3 RTK setups:

* **Auto-Detection (`AUTO` or `GPS_TYPE = 27`):** Probes with `$PQTMVERNO*58` during baud-rate scanning and detects the receiver via `$PQTMVERNO,LG290P...` or the power-up `$PQTMVER,1,MODULE,LG290P...` banner. When `GPS_TYPE = 27` is explicitly selected, any valid NMEA stream also attaches the driver and lets it configure the module.
* **Non-Persistent Startup Configuration:** When `GPS_AUTO_CONFIG != 0`, settings are applied on every boot to the active UART without writing to flash (`PQTMSAVEPAR` is avoided during normal startup), so the module is never left in an unexpected state. If a module was previously saved in Base mode (`mode = 2`), the driver automatically switches it back to Rover mode (`mode = 1`), saves, and resets it.
* **High-Precision Epoch Assembly:**
  * `$PQTMPVT`: Latitude/longitude parsed with integer scaling at $10^{-7}$ deg (no floating-point precision loss), MSL altitude, geoid separation (`Sep` $\rightarrow$ `undulation`), 3D NED velocity (`VelN/E/D`), satellite count, GPS TOW, and HDOP/PDOP.
  * `$--GGA`: RTK quality state (`RTK Fixed`, `RTK Float`, `DGPS`, `3D`, `2D`, `No Fix`) and differential correction age (`<DiffAge>` $\rightarrow$ `state.rtk_age_ms`).
  * `$PQTMEPE`: Horizontal (`EPE_2D`) and vertical (`|EPE_Down|`) position error estimates for EKF3 fusion.
  * `$PQTMVEL`: 3D speed accuracy estimate (`SpdAcc` $\rightarrow$ `state.speed_accuracy`).
* **Timestamping & Jitter Correction:** Uses `check_new_itow()` for ArduPilot `JitterCorrection` and `lagged_sample_count` tracking (`get_lag() = 0.15 s`).
* **Interleave-Free RTCM3 Injection:** A 2048-byte `tx_buf` (`ByteBuffer`) serializes `$PQTM` commands and RTCM3 correction frames so commands never split an RTCM frame (frames are queued whole or dropped whole).
* **Optional PPS Output:** `GPS_DRV_OPTIONS` bit 9 (`512`) enables or disables the module's hardware PPS pin output.
* **Scope Note (Single-Rover Focus):** Per the *LG290P GNSS Protocol Specification V1.0.0*, the LG290P does not output moving-base RTCM messages or dual-antenna heading/baseline sentences (`HDT`, `THS`, `RELPOS`, `PQTMTAR`), and Base mode (`mode = 2`) is locked to 1 Hz stationary operation. Accordingly, this driver focuses on **single (or dual independent) Rover + RTCM3 RTK injection**.

---

## Repository Layout

```text
ardupilot-lg290p-driver/
├── README.md                                              # English documentation (default)
├── README.tr.md                                           # Turkish documentation
├── LICENSE                                                # GPLv3
├── patches/
│   └── 0001-AP_GPS-add-Quectel-LG290P-GNSS-driver.patch   # Full patch for ArduPilot-4.7
└── src/
    └── libraries/AP_GPS/
        ├── AP_GPS_QUECTEL.h                               # Driver header
        ├── AP_GPS_QUECTEL.cpp                             # Driver implementation
        └── tests/
            └── test_gps_quectel.cpp                       # GoogleTest unit tests (11 tests)
```

### Modified / Added Files in the ArduPilot Tree

| File | Summary of Changes |
| :--- | :--- |
| `libraries/AP_GPS/AP_GPS_QUECTEL.h` | `AP_GPS_QUECTEL` class declaration and `QUECTEL_DETECT_SETUP` |
| `libraries/AP_GPS/AP_GPS_QUECTEL.cpp` | Detection, 14-step startup config, NMEA/`$PQTM` parsing, RTCM3 queue |
| `libraries/AP_GPS/tests/test_gps_quectel.cpp` | 11 unit tests (end-to-end verification using `FakeUART`) |
| `libraries/AP_GPS/AP_GPS.h` | `GPS_TYPE_QUECTEL_LG290P = 27`, `QuectelEnablePPS` (bit 9), `QUECTEL_detect_state` |
| `libraries/AP_GPS/AP_GPS.cpp` | `_initialisation_blob`, detection logic, 2048B RX/TX UART buffers, param docs |
| `libraries/AP_GPS/AP_GPS_Params.cpp` | Adds `27:QuectelLG290P` to `GPS_TYPE` `@Values` |
| `libraries/AP_GPS/AP_GPS_config.h` | `AP_GPS_QUECTEL_ENABLED` build flag |
| `libraries/AP_GPS/GPS_detect_state.h` | `struct QUECTEL_detect_state` |
| `Tools/scripts/build_options.py` | `QUECTEL` (`AP_GPS_QUECTEL_ENABLED`) build option |
| `libraries/AP_HAL/UARTDriver.h` | Default member initializers (`{}`) supporting the `FakeUART` test subclass |

---

## Installation

### Option 1 — Apply the Git Patch (`git am` / `git apply`) (Recommended)

From the root of your `ArduPilot-4.7` (or compatible) checkout:

```bash
cd /path/to/ardupilot

# Create a branch and apply the patch as a commit:
git checkout -b gps-quectel-lg290p
git am /path/to/ardupilot-lg290p-driver/patches/0001-AP_GPS-add-Quectel-LG290P-GNSS-driver.patch
```

Or, to apply only to the working tree without creating a commit:

```bash
git apply /path/to/ardupilot-lg290p-driver/patches/0001-AP_GPS-add-Quectel-LG290P-GNSS-driver.patch
```

### Option 2 — Manual Integration

If porting to another ArduPilot branch:

1. Copy `AP_GPS_QUECTEL.h`, `AP_GPS_QUECTEL.cpp`, and `tests/test_gps_quectel.cpp` from `src/libraries/AP_GPS/` into `libraries/AP_GPS/` in your ArduPilot tree.
2. Port the integration changes from `patches/0001-AP_GPS-add-Quectel-LG290P-GNSS-driver.patch` to `AP_GPS.h`, `AP_GPS.cpp`, `AP_GPS_Params.cpp`, `AP_GPS_config.h`, `GPS_detect_state.h`, `Tools/scripts/build_options.py`, and `libraries/AP_HAL/UARTDriver.h`.

---

## Building & Unit Tests

`AP_GPS_QUECTEL_ENABLED` is enabled by default on standard boards via `AP_GPS_BACKEND_DEFAULT_ENABLED`.

### Building Firmware

```bash
# Example: build ArduCopter for CubeOrangePlus
./waf configure --board CubeOrangePlus
./waf copter

# Explicitly enable/disable on flash-constrained boards:
./waf configure --board <BOARD> --enable-QUECTEL
# or:
./waf configure --board <BOARD> --disable-QUECTEL
```

### Running Unit Tests

```bash
./waf configure --board sitl
./waf tests --targets=libraries/AP_GPS/tests/test_gps_quectel
```

The `AP_GPS_QUECTEL` test suite verifies:
* `parse_scaled` (integer coordinate scaling and rounding)
* `detect` (`$PQTMVERNO` and `$PQTMVER` detection, rejecting unrelated models)
* `config_commands` (14-step command sequence, `GPS_RATE_MS` clamping, `PQTMVEL` `<MsgVer>=1`, PPS option)
* `epoch` (`$PQTMPVT` + `$--GGA` + `$PQTMEPE` + `$PQTMVEL` fusion, `RTK_FIXED`/`RTK_FLOAT`, `rtk_age_ms`, `get_last_itow_ms()`, 2D-fix guard, `NO_FIX` cleanup)
* `configuration` and `configuration_error_reply_moves_on`
* `auto_config_disabled` (verifies zero outbound commands when `GPS_AUTO_CONFIG = 0`)
* `base_mode_is_switched_to_rover` (auto-recovery from saved Base mode)
* `rtcm_is_forwarded_whole_and_in_order` and `rtcm_never_lands_inside_a_command`
* `startup_banner_restarts_configuration`

---

## Hardware Wiring & ArduPilot Parameters

### 1. Serial Port Wiring
Connect the LG290P UART to a free flight-controller UART (`TX -> RX`, `RX -> TX`, `GND -> GND`).  
The LG290P factory default baud rate is **460800 bps**. Because ArduPilot's auto-baud probe checks `460800` last (~9–10 s scan), setting the port baud rate to `460` is recommended for instant connection:

| Parameter | Recommended Value | Description |
| :--- | :--- | :--- |
| `SERIALx_PROTOCOL` | `5` | GPS protocol (`x`: connected UART index) |
| `SERIALx_BAUD` | `460` | 460800 bps (LG290P factory default) |

### 2. GPS Parameters

| Parameter | Value | Description |
| :--- | :--- | :--- |
| `GPS_TYPE` (or `GPS1_TYPE`) | `27` (or `1`) | `27`: `QuectelLG290P` (recommended), `1`: `AUTO` |
| `GPS_RATE_MS` | `100` or `200` | Update interval (`50`–`200 ms`, i.e., `5–20 Hz`). `200` (5 Hz) is ArduPilot default; `100` (10 Hz) matches the LG290P default rover rate |
| `GPS_AUTO_CONFIG` | `1` | `1`: Automatically configures the receiver at boot.<br>`0`: Passive read-only mode (preserves pre-configured QGNSS settings) |
| `GPS_DRV_OPTIONS` | Bit 9 (`+512`)<br>Bit 4 (`+16`) | Bit 9 (`512`): Enables the LG290P hardware PPS output (`100 ms` pulse)<br>Bit 4 (`16`): Uses WGS84 ellipsoid altitude instead of AMSL |

> **Note:** On a system with `GPS_DRV_OPTIONS = 0`, set `GPS_DRV_OPTIONS = 512` to enable the LG290P PPS pin. If other driver option bits are already set, add `512` to the existing bitmask.

---

## Startup Configuration Sequence

When `GPS_AUTO_CONFIG != 0`, the driver sends the following `$PQTM` sequence on startup (`PQTMSAVEPAR` is not used; only the active port's RAM state is configured):

| Step | Command | Purpose |
| :---: | :--- | :--- |
| 0 | `$PQTMVERNO` | Query firmware version and build date (for GCS & logs) |
| 1 | `$PQTMCFGRCVRMODE,R` | Query working mode (`1`=Rover; if `2`, switch to Rover, save, and reset) |
| 2 | `$PQTMCFGFIXRATE,W,<ms>` | Set fix interval matching `GPS_RATE_MS` (`50–200 ms`) |
| 3 | `$PQTMCFGMSGRATE,W,GGA,1` | Enable GGA for RTK quality indicator and `<DiffAge>` |
| 4 | `$PQTMCFGMSGRATE,W,PQTMPVT,1,1` | Enable `$PQTMPVT` (v1) every epoch |
| 5 | `$PQTMCFGMSGRATE,W,PQTMEPE,1,2` | Enable `$PQTMEPE` (v2) estimated position error |
| 6–10 | `$PQTMCFGMSGRATE,W,{RMC,VTG,GSA,GSV,GLL},0` | Disable redundant standard NMEA sentences to save UART bandwidth |
| 11 | `$PQTMCFGRTK,W,1,1` | Auto differential / absolute RTK mode |
| 12 | `$PQTMCFGMSGRATE,W,PQTMVEL,1,1` | Enable `$PQTMVEL` (v1) for `speed_accuracy` |
| 13 | `$PQTMCFGPPS,W,1,0` or `...,1,1,100,1,1,0` | Disable/enable PPS output per `GPS_DRV_OPTIONS` bit 9 |

---

## Troubleshooting

* **GPS not detected (`NO_GPS`):**
  * Verify `SERIALx_BAUD` matches the LG290P UART baud rate (`460` / 460800) and `TX`/`RX` lines are crossed.
  * If the receiver was previously saved in `Base` mode (`mode = 2`) with NMEA disabled, `GPS_AUTO_CONFIG = 1` will detect it via `$PQTMVERNO` and switch it back to `Rover` mode (`GPS 1: LG290P switching to rover mode`).
* **`speed_accuracy` missing:**
  * The LG290P protocol requires `<MsgVer>=1` when configuring `PQTMVEL`; the driver sends `PQTMCFGMSGRATE,W,PQTMVEL,1,1`. If using `GPS_AUTO_CONFIG = 0`, ensure `PQTMVEL` v1 is enabled in QGNSS.
* **RTK Fixed/Float occasionally drops to 3D Fix:**
  * At low baud rates (e.g., 38400 bps), delay between `PQTMPVT` and `GGA` can increase. The driver waits `100 ms` (`QUECTEL_GGA_WAIT_MS`) for matching GGA; for 10–20 Hz rates, `SERIALx_BAUD = 460` is strongly recommended.
  * Verify RTCM3 data from the GCS/NTRIP is routed to the right GPS instance via `GPS_INJECT_TO`.

---

## License

This driver and patches are licensed under the **GNU General Public License v3.0 (GPL-3.0)** to match ArduPilot. See [LICENSE](LICENSE) for details.
