# Chat history: adding the external TX radio (LMX2582 + CC2595)

Date: 2026-11-30

---

## 1. User: pinout for the new TX radio

> I am adding an external tx radio to this project, here is the pinout:
>
> - P0.19 (AC15), SYN_SCK: goes through R16 (33R) to U8 pin 16. This is the SPIM1 clock.
> - P0.21 (AC17), SYN_SDI: goes through R17 (33R) to U8 pin 17. This is the SPIM1 data line (MOSI).
> - P0.22 (AD18), SYN_CSB: goes through R18 (33R) to U8 pin 24. It is the chip select, driven as a software-controlled GPIO.
> - P0.20 (AD16), SYN_MUXOUT: connects to U8 pin 20. It reports lock detect and can also serve as MISO for reading registers back.
> - P0.23 (AC19), SYN_CE: connects to U8 pin 1 (chip enable), with a 100k pull-down (R15).
> - P0.02 (A12), PA_EN: connects to U7 CC2595 pin 8 (PAEN), with a 100k pull-down (R35). It should only go high after the synth reports lock.
>
> How can I add it? Make a plan, ask any questions you have.

## 2. Claude: findings and first plan

**Findings**
- The firmware builds for `nrf52840dk/nrf52840`. On the DK, **P0.19–P0.23 are wired to the onboard QSPI flash (MX25R64)**: P0.19 is SCK and P0.20–P0.23 are IO0–IO3. Using those pins on the DK means disabling `&qspi`, plus cutting solder bridges or using your own PCB.
- P0.02 is free on the DK.
- In Zephyr, SPIM1 is the `spi1` node. The DK currently puts it on P0.31, P0.30 and P1.08, so it needs new pin assignments.
- 2.4 GHz TX on the same board as the BLE scanner will desensitize reception while it's on. TX and RX need to be time-shared.

**First plan**
1. Overlay: disable QSPI (DK only), set up spi1 pins, `cs-gpios` on P0.22, and a synth child node with `ce-gpios`, `muxout-gpios`, `pa-en-gpios` and `ref-freq-hz`. Add a binding YAML.
2. `prj.conf`: `CONFIG_SPI=y`, `CONFIG_GPIO=y`.
3. `synth.c` / `synth.h`: init, set frequency, wait for lock, TX on/off with the PA_EN-after-lock interlock, and a lock-loss monitor.
4. `main.c`: JSON host commands for TX and frequency.
5. Bring-up: scope SPI, check lock with the PA off, spectrum analyzer, then PA into an attenuator.

**Questions asked:** synth part number, hardware target, what to transmit, how to use MUXOUT.

## 3. User answers

- Synth: **TI LMX2582** + CC2595 PA
- Hardware: **custom PCB**
- TX: **CW carrier**
- MUXOUT: **lock-detect GPIO** (no SPI readback)

## 4. Claude: updated plan (LMX2582, CW, lock-detect GPIO)

1. **Board support:** a custom board definition later. For now, a temporary DK overlay (QSPI disabled, spi1 remapped, no MISO).
2. **Devicetree:**
   ```dts
   &spi1 {
       compatible = "nordic,nrf-spim";
       status = "okay";
       cs-gpios = <&gpio0 22 GPIO_ACTIVE_LOW>;          /* SYN_CSB */
       synth: lmx2582@0 {
           compatible = "ti,lmx2582";
           reg = <0>;
           spi-max-frequency = <4000000>;
           ce-gpios     = <&gpio0 23 GPIO_ACTIVE_HIGH>;  /* SYN_CE */
           muxout-gpios = <&gpio0 20 GPIO_ACTIVE_HIGH>;  /* lock detect */
           pa-en-gpios  = <&gpio0 2  GPIO_ACTIVE_HIGH>;  /* CC2595 PAEN */
           ref-freq-hz  = <...>;
       };
   };
   ```
3. **Driver:**
   - 24-bit SPI frames: R/W bit, 7-bit address, 16 data bits, mode 0, MSB first.
   - Init order: reset, then registers high to low, then R0 with FCAL_EN=1. MUXOUT_SEL=1 selects lock detect.
   - `synth_tx_on()`: calibrate, wait for lock, then raise PA_EN.
   - A MUXOUT falling-edge interrupt drops PA_EN.
   - `tx_off`: PA_EN low first.
4. **main.c:** `{"cmd":"tx","on":true}` and `{"cmd":"freq","hz":...}`, plus lock and TX state in the health log.
5. **Bring-up order:** as in section 2.

Saved to memory: hardware and pinout details plus the PA interlock rule.

## 5. User: second set of answers

- Frequency: **2423.6 MHz** (fixed for now).
- When TX runs (from the spec sheet):
  - Host command, duty-cycled, with a watchdog.
  - PA_EN may only go high once **USB is configured and the synth reports lock**.
  - The host must **re-arm TX every N seconds**, or the firmware turns TX off.
  - Default TX duty is **25–50 %**, **capped at 50 % once the die reaches 60 °C**, with a **hard shutdown at 68 °C**.
  - The **button on P1.09** is a test / start-demo-TX input.
  - N, the period and the schedule within the duty cycle aren't specified.
  - PA and LNA must not be on at the same time until TX-to-RX antenna isolation has been measured, so **TX and RX windows alternate**.
- The PCB hasn't arrived: **start with the temporary DK overlay**.
- No TICS Pro hex list exists yet. Claude should **generate the register values, assuming no frequency hopping**.

## 6. Claude: datasheet work

Downloaded the TI LMX2582 datasheet (SNAS680E). The fixed bits of the register map were parsed from the PDF by column position. The resulting defaults (field defaults included) match the known TICS Pro defaults:

| Reg | Default | Notes |
|---|---|---|
| R0 | 0x221C | LD_EN, ACAL_EN, FCAL_EN, MUXOUT_SEL=1; HPFD/LPFD_ADJ at bits 8:5 |
| R1 | 0x080B | CAL_CLK_DIV[2:0] (=3) |
| R2 | 0x0500 | |
| R4 | 0x1943 | ACAL_CMP_DLY[15:8] = 25 |
| R7 | 0x28B2 | |
| R8 | 0x1084 | |
| R9 | 0x0302 | OSC_2X bit 11, REF_EN bit 9 |
| R10 | 0x10D8 | MULT[11:7] = 1 |
| R11 | 0x0018 | PLL_R[11:4] = 1 |
| R12 | 0x7001 | PLL_R_PRE[11:0] = 1 |
| R13 | 0x4000 | CP_EN bit 14, PFD_CTL[1:0] |
| R14 | — | CP_IDN[11:7], CP_IUP[6:2], CP_ICOARSE[1:0] (datasheet recommends ICOARSE 0 or 2) |
| R19 | 0x0965 | VCO_IDAC = 300 |
| R20 | 0x012C | ACAL_VCO_IDAC_STRT = 300 |
| R22 | 0x2300 | |
| R23 | 0x8842 | |
| R24 | 0x0509 | |
| R25 | 0x0000 | |
| R28 | 0x2924 | |
| R29 | 0x0084 | |
| R30 | 0x0034 | VTUNE_ADJ = 0 for fVCO < 6.5 GHz |
| R31 | 0x0401 | VCO_DISTB_PD=1, VCO_DISTA_PD=0, CHDIV_DIST_PD=0 |
| R32 | 0x210A | |
| R33 | 0x2A0A | |
| R34 | 0xC3EA | CHDIV_EN |
| R35 | 0x021D | CHDIV_SEG1/2 and enables |
| R36 | 0x0411 | CHDIV_DISTA_EN, SEG_SEL, SEG3 |
| R37 | 0x4000 | PLL_N_PRE bit 12 (0 = /2) |
| R38 | — | PLL_N[12:1] |
| R39 | 0x8204 | PFD_DLY[13:8] |
| R40/41 | — | PLL_DEN |
| R42/43 | 0 | MASH_SEED |
| R44/45 | — | PLL_NUM |
| R46 | 0x0FA3 | OUTA_POW[13:8], OUTB_PD, OUTA_PD, MASH_ORDER[2:0] |
| R47 | 0x00C0 | OUTA_MUX[12:11] (0 = channel divider) |
| R48 | 0x03FC | |
| R59 | 0x0000 | MUXOUT_HDRV bit 5 |
| R61 | 0x0001 | LD_TYPE = 1 (Vtune detect) |
| R62 | 0x0000 | |
| R64 | 0x007F | fast-cal options |

**Frequency plan for 2423.6 MHz**
- VCO = 4847.2 MHz, channel divider /2: CHDIV_SEG1 = /2, OUTA_MUX = channel divider.
- Fvco = Fpd × PLL_N_PRE × (PLL_N + NUM/DEN).
- Init sequence: soft reset (R0[1]=1), write registers high to low, then R0 with FCAL_EN=1.
- Changing frequency later: R38, then R45/R44 and R41/R40, then R0 with FCAL_EN.

## 7. Claude: open questions (waiting on the user)

1. **Reference clock (OSCin):** what frequency? (TI EVM default is 100 MHz.) The dividers depend on it. If it isn't chosen yet, use a devicetree placeholder and have the firmware calculate N/NUM/DEN.
2. **Thermal rule:** above 60 °C, does duty drop below 50 %, or is the cap 50 % at all times? Is the "die" the nRF52840's internal TEMP sensor, or a separate sensor near the PA?
3. **Timing defaults:** proposed watchdog N = 5 s, period = 1 s, a TX window of duty × period with BLE scanning stopped, then RX for the rest. All of these settable from the host.

Note: 2423.6 MHz is only 2.4 MHz below BLE advertising channel 38 (2426 MHz). During RX windows, also mute the synth output (OUTA_PD) as well as dropping PA_EN.

## 8. User

> save this chat in a new file chathistory.md
