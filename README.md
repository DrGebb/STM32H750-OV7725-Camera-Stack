# STM32H750 OV7725 DCMI Camera Driver (No-HAL, RTX5, Unity FVP CI)

[![CI and unity-test](https://github.com/DrGebb/STM32H750-OV7725-Camera-Stack/actions/workflows/ci.yml/badge.svg)](https://github.com/DrGebb/STM32H750-OV7725-Camera-Stack/actions/workflows/ci.yml)
![CMSIS-Toolbox](https://img.shields.io/badge/CMSIS--Toolbox-2.16.0-0091BD)
[![Tests](https://img.shields.io/badge/Unity%20Tests-61%2F61%20PASS%20(FVP%20M7)-2EA44F)](https://github.com/DrGebb/STM32H750-OV7725-Camera-Stack/actions/runs/51585228539/attempts/1#summary-159436909970)
![Target](https://img.shields.io/badge/Target-STM32H750VBT6-03234B)
[![License](https://img.shields.io/github/license/DrGebb/STM32H750-OV7725-Camera-Stack?style=flat-square)](LICENSE)

A layered, hardware-independent **C11** camera core for the **OmniVision OV7725** CMOS camera sensor targeting the **STM32H750VBT6** (`WeAct MiniSTM32H750`) using **direct CMSIS register access (no HAL in the camera stack)**, **Keil RTX5 (CMSIS-RTOS2)**, **61 Unity unit tests running on Arm FVP Cortex-M7**, and a two-stage **GitHub Actions CI** pipeline.

Live camera capture is validated end-to-end on real hardware with an onboard **0.96″ ST7735S (80 × 160)** SPI preview and designed around a zero-copy `cam_frame_t` interface ready for future **on-device neural network inference**, **USB**, or **Ethernet** streaming.

---

▶️ **[WATCH HARDWARE DEMO ON YOUTUBE](https://youtu.be/IdcijMWd9PY)**

[![STM32H750 OV7725 Camera Stack - Hardware Demo](https://img.youtube.com/vi/IdcijMWd9PY/maxresdefault.jpg)](https://youtu.be/IdcijMWd9PY)
---

## Key Highlights & Design Goals

* **Zero HAL in Camera Stack:** All MCU ports (`DCMI`, `DMAMUX1`, `DMA1_Stream0`, `I2C1` SCCB, `MCO1`/`TIM1` XCLK) are implemented directly against CMSIS register definitions (`stm32h750xx.h`).
* **Strict Separation of Logic & Hardware:** The core driver (`ov7725_core.clayer.yml`) has zero MCU, HAL, or RTOS header dependencies and compiles identically for both the physical `STM32H750VBT6` and the virtual `FVP_MPS2_Cortex-M7` test target.
* **Dependency Inversion via Vtables:** Clean interfaces (`cam_bus_ops_t`, `cam_capture_ops_t`, `cam_sensor_ops_t`, `cam_osal_ops_t`) enable deterministic mocking, fault injection, and simulated ISR testing without hardware.
* **Zero-Copy Frame Pipeline (`cam_frame_t`):** Static 1–4 buffer pool (`cam_frame_pool`, zero heap/`malloc`) with explicit pixel format & byte-order tagging (`RGB565_BE`, `YUV422_YUYV/UYVY`, `GRAY8`, `BAYER_RAW8`), FIFO ready queue, and `acquire` / `release` semantics.
* **Tearing-Free Capture State Machine:**
  * **1–2 buffers:** Safe `start_single` (`CM = 1`) ping-pong re-arming — pauses cleanly when the consumer holds a buffer `IN_USE` and immediately resumes in `release_frame()`, with configurable `drop_oldest_on_full`.
  * **3–4 buffers:** Automatic hardware **DMA Double-Buffer Mode (`DBM`, `CM = 0`)** with safe inactive-slot address swapping (`CT` bit check).
* **DMA-Driven Frame Completion:** `CAM_EVT_FRAME_DONE` is raised from `DMA1_Stream0 TCIF` (not `DCMI FRAME_IT`), ensuring all pixel words are physically drained from FIFO into RAM before cache invalidation or consumer handoff.
* **Honest SCCB Implementation:** `I2C1` transactions issue a real `STOP` between register-address write and data read (no Repeated Start, per OmniVision SCCB spec), with tick-based timeouts and 9-clock SCL bus recovery.
* **STM32H7 Safety Checks:** Runtime rejection of `DTCM`/`ITCM` buffers (inaccessible to `DMA1`), 16-bit `NDTR` limit validation (`≤ 262 140 B`), 32-byte Cortex-M7 cache-line alignment enforcement, `DMA FIFO + INCR4` bursts when 16-byte aligned, `SCB_InvalidateDCache_by_Addr()` hook, and short-frame timeout recovery (`svc_recover_on_timeout`).

---

## Architecture & Repository Layout

```text
Application / Consumers:  [ ST7735 Preview ]   [ Future: NN / USB / ETH ]
                                  │
                                  ▼
  ┌─────────────────────────────────────────────────────────────────────┐
  │  ov7725_core.clayer.yml  (Hardware-independent, pure C11)           │
  │   • cam_types.h         — cam_frame_t, formats, vtable contracts    │
  │   • cam_frame_pool.h/c  — static zero-copy buffer pool & FIFO       │
  │   • ov7725_regs.h       — prefixed register map (Datasheet v1.1)    │
  │   • ov7725.h/c          — sensor driver (probe/reset/fmt/size/flip) │
  │   • cam_service.h/c     — RTOS-agnostic capture orchestrator        │
  └───────────────┬─────────────────────────────────┬───────────────────┘
                  ▼                                 ▼
  ┌──────────────────────────────┐  ┌───────────────────────────────────┐
  │  STM32H750 Port (CMSIS)      │  │  CamTest/ (FVP_MPS2_Cortex-M7)    │
  │   • port_stm32h750_sccb.c    │  │   • Unity test suite (61 tests)   │
  │   • port_stm32h750_xclk.c    │  │   • Mock bus/capture/sensor/osal  │
  │   • port_stm32h750_dcmi_dma.c│  │   • fvp_config.txt                │
  │   • port_osal_rtx5.c         │  └───────────────────────────────────┘
  │   • cam_app_example.c        │
  └──────────────────────────────┘
```

```text
.
├── .github/workflows/ci.yml              # 2-stage CI: FVP Unity tests → Release firmware
├── CamTest/
│   ├── CameraTests.cproject.yml          # Virtual Cortex-M7 unit-test project
│   ├── fvp_config.txt                    # FVP_MPS2_Cortex-M7 runtime configuration
│   └── test/                             # test_mocks, test_cam_types, test_cam_frame_pool,
│                                         # test_ov7725, test_cam_service, test_main
├── h750DCMI/
│   ├── camera_ov7725/
│   │   ├── ov7725_core.clayer.yml        # Shared hardware-independent camera layer
│   │   ├── inc/
│   │   └── src/
│   ├── display_h750/                     # ST7735S LCD driver layer (st7735_core.clayer.yml)
│   ├── app_main.c
│   └── h750DCMI.cproject.yml             # STM32H750VBT6 firmware project
├── scripts/unity_to_junit.py             # Unity console log → JUnit XML converter
├── STM32CubeMX/                          # MCU startup, clock tree & MPU config
├── h750DCMI.csolution.yml                # CMSIS-Toolbox solution
└── h750DCMI.cbuild-pack.yml              # Locked CMSIS pack versions
```

---

## Hardware Verification Status

| Feature | Implemented | Unit-Tested (FVP) | Verified on H750 HW | Notes |
| :--- | :---: | :---: | :---: | :--- |
| `RGB565_BE`, `320×240` (QVGA) | Yes | Yes | **Yes** | Color Bar (all 8 bars exact) & live video |
| `SCCB` (`I2C1`), ID probe & software reset | Yes | Yes | **Yes** | `MID = 0x7FA2`, `DID = 0x7721` |
| `XCLK` (`MCO1` from `HSI48`, `12 MHz`) | Yes | N/A | **Yes** | `TIM1` stays free for LCD backlight |
| `XCLK` (`MCO1 HSE` / `TIM1_CH1`) | Yes | N/A | No | Implemented as alternatives |
| `CAM_MODE_CONTINUOUS` (2-buf `CM=1`) | Yes | Yes | **Yes** | `~75 FPS` raw / `49 FPS` with LCD |
| `mirror` / `vflip` / DSP Color Bar | Yes | Yes | **Yes** | Verified on ST7735 preview |
| Timeout short-frame recovery | Yes | Yes | **Yes** | Prevents `start_single` deadlock |
| `QQVGA 160×120` & arbitrary sizes | Yes | Yes | No | Check OV7725 `DSPAUTO` scaling on HW |
| `YUV422_YUYV` / `YUV422_UYVY` | Yes | Yes | No | Verify chroma/luma phase on HW |
| `GRAY8` (Y-only via `DCMI BSM=01`) | Yes | Yes | No | Verify `OEBS` selection on HW |
| `BAYER_RAW8` | Yes | Yes | No | Implemented in `ov7725` + `cam_service` |
| Hardware `DCMI CROP` | Yes | Yes | No | Verify `CAPCNT - 1` behavior on H750 silicon |
| `CAM_MODE_SNAPSHOT` | Yes | Yes | No | Single-frame auto-stop |
| 3–4 buf `DMA DBM` (`CM=0`) & `FCRC` | Yes | Yes | No | `FCRC` applies only in `DBM` (`CM=0`) |
| `D-Cache` mode (`manage_dcache = true`) | Yes | Yes | No | Currently using Non-Cacheable MPU Region 1 |
| `standby` (`PA7 PWDN` / `COM2_SOFT_SLEEP`) | Yes | Yes | No | `PA7` active only when `SB1` is bridged |

---

## Pinout (`WeAct MiniSTM32H750VBT6`)

| Camera Signal | MCU Pin | Alternate Function / Mode | Notes |
| :--- | :---: | :--- | :--- |
| `DVP_D0` | `PC6` | `AF13` (`DCMI_D0`) | Input, no pull |
| `DVP_D1` | `PC7` | `AF13` (`DCMI_D1`) | Input, no pull |
| `DVP_D2` | `PE0` | `AF13` (`DCMI_D2`) | Input, no pull |
| `DVP_D3` | `PE1` | `AF13` (`DCMI_D3`) | Input, no pull |
| `DVP_D4` | `PE4` | `AF13` (`DCMI_D4`) | Input, no pull |
| `DVP_D5` | `PD3` | `AF13` (`DCMI_D5`) | Input, no pull |
| `DVP_D6` | `PE5` | `AF13` (`DCMI_D6`) | Input, no pull |
| `DVP_D7` | `PE6` | `AF13` (`DCMI_D7`) | Input, no pull |
| `DVP_HSYNC` (`HREF`) | `PA4` | `AF13` (`DCMI_HSYNC`) | Blanking = LOW (`HSPOL = 0`) |
| `DVP_PCLK` | `PA6` | `AF13` (`DCMI_PIXCLK`) | Sample rising edge (`PCKPOL = 1`) |
| `DVP_VSYNC` | `PB7` | `AF13` (`DCMI_VSYNC`) | `COM10_VSYNC_NEG` (`VSPOL = 0`) |
| `DVP_XCLK` | `PA8` | `AF0` (`RCC_MCO_1`) | `HSI48 / 4 = 12 MHz` output |
| `DVP_SCL` | `PB8` | `AF4` (`I2C1_SCL`) | Open-Drain, ~100 kHz SCCB |
| `DVP_SDA` | `PB9` | `AF4` (`I2C1_SDA`) | Open-Drain, ~100 kHz SCCB |
| `DVP_RST` | `NRST` | `SYS_RESET` | Tied to MCU reset; SW reset via `COM7_RESET` |
| `DVP_PWDN` | `PA7` | GPIO Output (optional) | Connected via solder bridge `SB1` |

---

## Memory Map & MPU Configuration

| Region | Address | Size | `DMA1/2` | Cache Attribute | Usage |
| :--- | :---: | :---: | :---: | :--- | :--- |
| `RW_AXI_DMA` (`RAM_D1`) | `0x24000000` | 320 KB | Yes | **Non-Cacheable (MPU Region 1)** | `.axi_sram_dma` (`2 × 153 600 B` framebuffers + 20 KB spare) |
| `RW_RAM0` (`RAM_D1`) | `0x24050000` | 192 KB | Yes | Cacheable Write-Back (default) | `.data`/`.bss`, RTX5 pool, startup stack/heap |
| `RW_RAM1` (`RAM_D2`) | `0x30000000` | 288 KB | Yes | Default (`UNINIT`, explicit only) | Reserved (enable `SRAM1/2/3EN` before use) |
| `RW_RAM2` (`RAM_D3`) | `0x38000000` | 64 KB | BDMA | Default (`UNINIT`, explicit only) | Reserved |
| `DTCMRAM` | `0x20000000` | 128 KB | **No** | Zero wait-state | Unallocated by linker (free for future use) |

**MPU Region 1 (overrides Region 0 background guard):**
* Base: `0x24000000`, Size: `512KB`, **SubRegion Disable: `0xE0`** (keeps lower `5 × 64 KB = 320 KB` Non-Cacheable; upper `192 KB` stays Cacheable)
* `TEX = level 1`, `C = DISABLE`, `B = DISABLE`, `S = DISABLE` (**Normal Non-Cacheable** — not Strongly Ordered)
* `AP = ALL ACCESS PERMITTED`, `XN = DISABLE`

---

## Performance & Release Footprint

### Measured Throughput (`QVGA 320 × 240 RGB565_BE`, `XCLK = 12 MHz`, `PCLK ≈ 24 MHz`)
* **Raw Camera Capture (no LCD, bright light):** **`~75 FPS`** (`~11.5 MB/s` into `AXI SRAM`, matching the OV7725 datasheet theoretical limit of `74.94 FPS` at `278 × 576 × 2 = 320 256 PCLK/frame`, zero overruns in 2-buffer `CM = 1` mode).
* **Live ST7735S Preview (`160 × 80`, 2× subsample, `SPI4 = 12.5 MHz`, Debug `-O0`):** **`49 FPS`** in bright light (~80% utilization of the raw SPI bus; theoretical SPI wire limit for `25 600 B` is `16.4 ms ≈ 61 FPS`).
* **Low-Light Behavior:** Drops to `~18 FPS` indoors when OV7725 auto frame-rate / night mode (`COM5 = 0xF5`) is active.
* **Color Bar Test Pattern:** All 8 vertical bars verified in exact `RGB565_BE` order (White → Yellow → Cyan → Green → Magenta → Red → Blue → Black).

### Release Firmware Size (`h750DCMI.Release+STM32H750VBTx`, 128 KB Internal Flash)

| Optimization | `Code` (B) | `RO-data` (B) | Total Flash | Flash Used | `RW-data` (B)* | `ZI-data` (B)** |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Min Size** | `22 152` | `3 408` | **`25 560 B` (~25.0 KB)** | **19.5%** | `307 368` | `40 392` |
| **Max Speed** | `43 576` | `3 456` | **`47 032 B` (~45.9 KB)** | **35.9%** | `307 368` | `40 392` |

*\*Includes the two zero-initialized framebuffers (`2 × 153 600 = 307 200 B`) placed in custom section `.axi_sram_dma` (which AC6 reports under `RW-data` unless prefixed with `.bss.` or marked `UNINIT`) plus **`168 B`** of actual initialized `.data`.*
*\*\*Includes the default `32 KB` Keil RTX5 dynamic memory pool.*

---

## Unit Testing & CI Pipeline

### Unity Test Suite (`CameraTests.Debug+FVP_M7`) — `61 Tests 0 Failures 0 Ignored OK`

| Test Suite | Tests | Coverage |
| :--- | :---: | :--- |
| `test_cam_types.c` | **4** | `cam_pixfmt_bpp()` for all formats/invalid, `cam_is_aligned()` power-of-2 & zero |
| `test_cam_frame_pool.c` | **17** | Init/overlap/alignment validation, FIFO & ring wraparound, `reclaim_oldest_ready`, `abort_dma`, double-release & tampered-pointer guards, `reset`, balanced critical sections |
| `test_ov7725.c` | **20** | `probe` ID & **no `0xFF` bank write**, `reset` (**`DSP_CTRL4 == 0x00` regression**), full `COM7[3:0]` mask, `YUYV`/`UYVY`/`GRAY8`/`RAW8`, QVGA/VGA windows & odd `EXHCH` LSBs, `vflip` realignment, colorbar, `standby`, `set_clock`, `apply_config` single resize + **150 ms `t_S:REG` delay** |
| `test_cam_service.c` | **20** | Init/deinit rollback, auto 32-B align for D-Cache, `crop` math (`RGB565`/`GRAY8`/`BAYER`), `snapshot` auto-stop & D-Cache invalidation, 2-buf ping-pong pause/resume & drop policy, 3-buf `DBM` swapping & failures, `OVERRUN`/`SYNC`/`DMA` recovery, **`svc_recover_on_timeout` regression**, spurious wakeups, late ISR after `stop()` |
| **Total** | **61** | **Pure Cortex-M7 FVP (no hardware required)** |

### GitHub Actions Workflow (`.github/workflows/ci.yml`)
1. **Stage 1 — `Unit Tests (FVP Cortex-M7)`:** Builds `CameraTests.Debug+FVP_M7` via `cbuild --packs --frozen-packs --rebuild`, executes on `FVP_MPS2_Cortex-M7`, asserts zero `:FAIL` and valid `N Tests 0 Failures` + `OK` summary, converts output via `scripts/unity_to_junit.py`, publishes JUnit check report (`mikepenz/action-junit-report@v6`), and uploads logs/XML artifacts.
2. **Stage 2 — `Build Firmware (STM32H750VBTx Release)`:** Runs **only if Stage 1 passes** (`needs: unit-tests`), builds `h750DCMI.Release+STM32H750VBTx`, writes `Program Size:` summary to `GITHUB_STEP_SUMMARY` and `build-info.txt`, and uploads `.axf`, `.hex`, `.map`, and `build-info.txt`.

---

## Toolchain & Environment

* **Environment:** VS Code (Keil MDK v6)
* **Toolchain:** Arm Compiler for Embedded 6.24 (`AC6 V6.24.0`, `armclang` / `armlink`)
* **Build System:** CMSIS-Toolbox `2.16.0` (`csolution` / `cbuild`, CMake + Ninja managed via `vcpkg-configuration.json`)
* **Target MCU & Board:** `STM32H750VBT6` (LQFP100, Arm Cortex-M7, 128 KB Internal Flash, 512 KB AXI SRAM + 288 KB D2 SRAM + 64 KB D3 SRAM + 128 KB DTCM, WeAct MiniSTM32H750)
  * **Clock Tree:** `SYSCLK = 150 MHz`, `HSE = 25 MHz`, `HCLK / AXI = 150 MHz`, `APB1 / APB2 = 75 MHz` (`APB1/2 Timers = 150 MHz`)
  * **Camera Bus (`DCMI` + `DMA1_Stream0`):** 8-bit parallel (`AF13`), hardware sync (`HREF`/`VSYNC`), `DMAMUX1` request `75`, 32-bit word P2M, 4-word FIFO + `INCR4` memory burst, High priority
  * **Camera Control (`I2C1` SCCB):** `PB8`/`PB9` (`AF4`), Open-Drain, `PCLK1 = 75 MHz`, calculated `TIMINGR ≈ 100 kHz`
  * **Camera Clock (`XCLK`):** `PA8` (`MCO1`, `AF0`), `HSI48 / 4 = 12 MHz` (optional `HSE / 2 = 12.5 MHz` or `TIM1_CH1`)
  * **SPI4 Display Bus:** `12.5 MHz` (for onboard preview)
* **Camera Module:** OmniVision **OV7725** (8-bit `D[9:2]` mapped to `DCMI_D[7:0]`, `RGB565` / `YCbCr 4:2:2` / `RAW8`, up to VGA `640 × 480`)
* **Display Panel:** 0.96″ IPS TFT **80 × 160** RGB565, controller **ST7735S** (`HannStar` preset)
* **Drivers & Runtime:**
  * **Camera Stack:** Custom hardware-independent `cam_types`, `cam_frame_pool`, `ov7725`, `cam_service` (`ov7725_core.clayer.yml`) + zero-HAL CMSIS ports (`port_stm32h750_sccb`, `port_stm32h750_xclk`, `port_stm32h750_dcmi_dma`, `port_osal_rtx5`)
  * **Display Stack:** Custom hardware-independent `st7735`, `st7735_fonts`, `st7735_gfx`, `st7735_draw`, `st7735_ui` (`st7735_core.clayer.yml`)
  * **RTOS:** `Keil RTX5` (CMSIS-RTOS2, `OS_TICK_FREQ = 1000 Hz`)
* **Virtual Test Platform:** `FVP_MPS2_Cortex-M7` (`ARM::CMSDK_CM7_DP_VHT`, Arm Virtual Hardware / Fixed Virtual Platform)
* **Unit Test Framework:** `Arm-Packs::Unity@1.0.0` (`Test:Unity&Classic@2.5.0`)
* **CMSIS Packs (locked in `h750DCMI.cbuild-pack.yml`):**
  * `ARM::CMSIS@6.4.0`
  * `ARM::CMSIS-RTX@5.9.1`
  * `Arm-Packs::Unity@1.0.0`
  * `Keil::STM32H7xx_DFP@4.1.3`
  * `Keil::V2M-MPS2_CMx_BSP@1.8.2`
* **Debugger / Probe:** `CMSIS-DAP@pyOCD` over SWD (`10 MHz`)

---

## Build & Run Commands

```bash
# Build and run unit tests on Arm FVP Cortex-M7
cbuild h750DCMI.csolution.yml --context CameraTests.Debug+FVP_M7 --packs --frozen-packs --rebuild
FVP_MPS2_Cortex-M7 -f ./CamTest/fvp_config.txt --simlimit 60 -a out/CameraTests/FVP_M7/Debug/CameraTests.axf

# Build STM32H750VBT6 Release firmware
cbuild h750DCMI.csolution.yml --context h750DCMI.Release+STM32H750VBTx --packs --frozen-packs --rebuild
```

---

## Key Hardware Bring-Up Findings

* **`DSP_CTRL4 (0x67) = 0x48` kills `HREF`:** The common WeAct/OpenMV table writes `0x48` into reserved bits `[6]` and `[3]`, which silences `HREF` on OV7725 silicon (datasheet v1.1 default is `0x00`). WeAct accidentally masked this by overwriting `0x67` with `0x00` in `set_pixformat()`. Fixed at the root (`0x00`) and locked with a unit test.
* **First Transition Frame Deadlock (`t_S:REG`):** Immediately arming `CM = 1` capture after switching `VGA → QVGA` catches an incomplete frame (`1078` words instead of `38 400`), clearing `CAPTURE` without raising `DMA TCIF0`. Fixed by adding the datasheet `t_S:REG` settling delay (`150 ms`) and timeout re-arm recovery (`svc_recover_on_timeout`).
* **SCCB Requires `STOP`:** OV7725 requires a real `STOP` condition between register-address write and data read (handled natively via `I2C_CR2_AUTOEND` in two phases).
* **Arm Linker `L6465E`:** Combining `.ANY (+RW +ZI)` with `ImageLength(...)` in the same execution region limit is disallowed in `armlink`; use `*(+RW +ZI)` for `RW_RAM0` after explicit `RW_AXI_DMA` placement.

---

## Roadmap

* Hardware validation of `GRAY8` (Y-only), `QQVGA 160 × 120`, `DCMI CROP`, `CAM_MODE_SNAPSHOT`, and 3-buffer `DMA DBM` + `FCRC`
* Rename `.axi_sram_dma` → `.bss.axi_sram_dma` (or mark `RW_AXI_DMA` as `UNINIT`) so `RW-data` reflects only initialized `.data` (`168 B`)
* High-level camera controls in `cam_service` (night mode `COM5`, manual exposure/gain, brightness/contrast)
* Consumer pipelines on top of `cam_frame_t`: on-device neural network preprocessing & inference, USB / Ethernet video streaming

## License

Copyright (c) 2026 DrGebb

The original code in this repository (`ov7725_core`, `st7735_corelayers`, STM32H750 ports, CamTest suite, scripts, and documentation) is released under the **MIT License**. See [LICENSE](LICENSE).

---

### Third-party components

Build-time dependencies consumed via CMSIS Packs remain under their respective licenses and are not relicensed under MIT.

| Component | Pack | License |
|---|---|---|
| CMSIS-Core / CMSIS-DSP | `ARM::CMSIS@6.4.0` | Apache-2.0 |
| CMSIS-RTOS2 (RTX5) | `ARM::CMSIS-RTX@5.9.1` | Apache-2.0 |
| Unity test framework | `Arm-Packs::Unity@1.0.0` | Per-pack license |
| STM32H7xx device headers & startup | `Keil::STM32H7xx_DFP@4.1.3` | Per-pack license (ST) |
| MPS2 Cortex-M7 BSP | `Keil::V2M-MPS2_CMx_BSP@1.8.2` | Per-pack license (Keil) |

When redistributing source code or binaries, retain the applicable third-party license notices.

### Prebuilt CI artifacts

The `.axf`, `.hex`, `.map` (and `.bin`, if produced) artifacts uploaded by the GitHub Actions workflow are provided **as-is, for evaluation and non-commercial use only**.

They were built with Arm Compiler for Embedded under the **MDK-Community non-commercial license** and contain linked runtime portions of RTX5 (Apache-2.0) and the Arm C library, which remain subject to their respective licenses.

For commercial use, do not rely on prebuilt CI artifacts. Obtain an appropriate commercial Arm license (MDK Essential / Professional) and rebuild from source.

### Toolchain notice

Built and tested with **Keil MDK v6 (CMSIS-Toolbox)** and **Arm Virtual Hardware (FVP)**.

The MDK build environment was used under the MDK-Community terms for non-commercial use. Commercial use requires an appropriate paid Arm license. Arm Virtual Hardware is subject to its separate EULA.

- [Keil MDK](https://www.keil.arm.com/keil-mdk)
- [Arm Virtual Hardware EULA](https://www.arm.com/company/policies/terms-and-conditions/arm-virtual-hardware-eula)

This notice covers the build tools only and does not affect the license of the original code in this repository.
