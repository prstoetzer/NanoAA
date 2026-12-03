NanoAA: antenna analyzer firmware for the NanoVNA-H4
====================================================

NanoAA turns a NanoVNA-H4 into a dedicated antenna analyzer. It boots into a
touch- and jog-switch-driven interface built around the questions you ask at
the feed point: where is the SWR minimum, how wide is the 2:1 bandwidth, which
way do I trim, what does the load look like, and how far down the cable is the
problem. The full NanoVNA-D vector network analyzer UI is still there, one
menu tap away.

NanoAA is built on [NanoVNA-D](https://github.com/DiSlord/NanoVNA-D) 1.2.52 by
DiSlord, which supplies the hardware drivers, DSP, calibration math and the
classic UI. NanoAA adds a new user interface and analysis layer in `aa/`.

![NanoAA screens](doc/nanoaa/screens.png)

> **Status: 1.0.0, first release.** The firmware builds for the STM32F303 with
> room to spare, the analysis code passes 4,223 unit checks, and every screen
> was exercised in a host simulator that runs the same UI code against
> modelled antennas and cables. It has **not yet been run on a physical
> NanoVNA-H4**, so treat the first flash as a test and keep a NanoVNA-D image
> handy (see [Recovery](#recovery)).

Features
--------

**SWR, R/X and Smith views** (VIEW cycles between them)
- Minimum SWR and its frequency, interpolated between sweep points
- 2:1 (or 1.5:1) SWR bandwidth with its edges, plus an estimated Q
- Trim hint against the band centre or a target you set: LENGTHEN x %,
  SHORTEN x % or ON TARGET (the resonant frequency of wire antennas scales
  inversely with length, so the percentage is a first-cut trim)
- Resonances (X = 0 crossings) with their resistance
- Cursor readout: SWR, R + jX, return loss, equivalent L or C, |Z|, phase,
  parallel equivalent Rp || Xp on the Smith view
- Ham band shading and a band picker for IARU Region 1, 2 or 3 (2200 m to
  23 cm), plus HF overview and custom start/stop entry
- COMPARE: store the current SWR curve as a reference and see the next
  adjustment against it

**METER**: single-frequency analyzer. A large SWR readout with bar, return
loss and mismatch loss, R, X, |Z|, phase, L/C, reflection coefficient, Q and
parallel R, and an SWR trend line so you can watch the effect of an
adjustment while you make it. Tune with the jog switch in 1 kHz to 1 MHz
steps or type a frequency.

**MULTI-BAND**: scans every amateur band in your region and draws the best
SWR in each as a bar (taller bar = better match). Tap a band twice, or select
it and press OPEN, to jump to its SWR graph. Handy for fan dipoles, EFHWs and
multiband verticals.

**CABLE**: time-domain reflectometry from the S11 sweep. Pick a cable type
(RG-58, RG-8X, RG-213, LMR-240/400, RG-6, H-155, 9913, ladder line) or enter a
velocity factor, choose a range, and read the distance to each reflection,
with open/high-Z or short/low-Z indicated by the sign. Use it to measure cable
length or find a fault.

**L-MATCH**: up to four L-network solutions that match the load at the cursor
frequency to 50 Ω (or 75 Ω), drawn as schematics with component values and
labelled low-pass or high-pass.

**CALIBRATE**: a guided OPEN / SHORT / LOAD wizard with preset ranges
(0.05 to 60, 200, 450 or 900 MHz, or the current view) at 401 points, saved
to any of the seven NanoVNA-D calibration slots.

**SAVE**: writes the current sweep as a Touchstone .s1p file and a BMP
screenshot to the microSD card (`AA_<date>_<time>.*`).

**Display**: dark and daylight (high-contrast) themes, large bold fonts
readable at arm's length, flicker-free partial redraws, battery gauge, HOLD
to freeze a sweep.

**Speed**: by default only the reflection channel is measured, which roughly
halves the sweep time compared with a full two-port sweep.

Controls
--------

| Where | Touch | Jog switch |
|---|---|---|
| Graph | Tap or drag to place the cursor | Left/right moves the cursor (hold to accelerate) |
| Graph y-axis (SWR view) | Tap to change scale: 1-2, 1-3, 1-5, 1-10, \|Γ\| | |
| SWR panel, MIN SWR | Tap to make the cursor follow the minimum | |
| SWR panel, bandwidth | Tap to zoom onto the resonance | |
| SWR panel, trim hint | Tap to set a target frequency (0 = band centre) | |
| SWR panel, cursor block | Tap for the L-network match at the cursor | |
| Bottom bar | BAND, VIEW, ZOOM-/ZOOM+, HOLD, MENU | |
| Anywhere | | Push opens the menu; its bottom row repeats the current screen's buttons |
| Menus and keypads | Tap a button | Left/right moves the highlight, push selects |
| Meter | FREQ keypad, F-/F+, STEP | Left/right tunes |
| Multi-band | Tap a bar to select, tap again to open | Left/right selects; push twice opens the band |

Everything can be reached with the jog switch alone, including TOUCH CAL,
so a unit with a badly calibrated touch panel is still usable.

Getting started
---------------

1. Flash the firmware (below) and power on. NanoAA starts on the 20 m SWR
   graph.
2. If the status bar shows **NO CAL**, run MENU > CALIBRATE. Pick the range
   you work in, connect OPEN, SHORT and LOAD to the CH0 port when asked, and
   save to a slot. **CAL!** in amber means the current view extends past the
   calibrated range.
3. Connect the antenna to CH0, pick a band with BAND, and read the panel on
   the right. Use METER while adjusting a tuner or trimming an element.

Settings
--------

MENU > SETTINGS. Changes are saved to flash when you leave the screen.

| Setting | Choices |
|---|---|
| POINTS | 51, 101 (default), 201, 401 per sweep |
| IF BW | 4 kHz, 2 kHz, 1 kHz, 333 Hz, 100 Hz (narrower is slower and quieter) |
| SWR REF | 50 Ω or 75 Ω reference for SWR, return loss and matching |
| BW LIMIT | SWR 2.0 or 1.5 for the bandwidth figure |
| REGION | IARU R2 Americas (default), R1 Europe/Africa, R3 Asia/Pacific |
| UNITS | metres or feet (cable tool) |
| THEME | dark or daylight |
| BRIGHTNESS | 10 to 100 % |
| SWEEP | S11 only (fast, default) or S11 + S21 |
| TOUCH CAL | touch panel calibration |
| FLIP | rotate the display 180° |
| START IN | analyzer (default) or classic VNA at power-on |
| CAL RESET | clear the active calibration from RAM |
| DFU | reboot into the bootloader for a firmware update |
| ABOUT | version, base firmware and active calibration |

Flashing
--------

Files in `build/` (or in the release zip):

| File | Use with |
|---|---|
| `NanoAA-H4.bin` | dfu-util, STM32CubeProgrammer (address 0x08000000) |
| `NanoAA-H4.hex` | STM32CubeProgrammer |
| `NanoAA-H4.dfu` | DfuSe Demo, STM32CubeProgrammer, dfu-util |

Put the H4 in DFU mode by holding the jog switch pushed in while switching
the power on (the screen stays dark), or with SETTINGS > DFU in NanoAA or
CONFIG > DFU > RESET AND ENTER DFU in NanoVNA-D. Then connect USB and, for
example:

    dfu-util -d 0483:df11 -a 0 -s 0x08000000:leave -D NanoAA-H4.bin

**What is kept.** NanoAA uses the same configuration and calibration storage
as NanoVNA-D 1.2.40 and later, so flashing over NanoVNA-D keeps your touch
calibration, settings and saved calibrations, as long as the flashing tool
only erases the pages it writes (the default for dfu-util and
STM32CubeProgrammer; do not choose a full chip erase). Coming from other
firmware, run TOUCH CAL and CALIBRATE once.

### Recovery

The DFU bootloader lives in the STM32's ROM, so a bad firmware image cannot
brick the H4. Enter DFU mode with the jog switch held at power-on and flash a
NanoVNA-D release from <https://github.com/DiSlord/NanoVNA-D/releases>.

Classic VNA mode and PC software
--------------------------------

MENU > VNA MODE switches to the full NanoVNA-D interface with your current
sweep range. Its top-level menu gains an **ANALYZER** entry to switch back,
and SETTINGS > START IN chooses which interface appears at power-on.

The USB serial command set is unchanged, and `info` reports the NanoAA
version. Switch to VNA MODE before using NanoVNA-Saver, NanoVNA-App or other
PC software, so the analyzer does not restart its own sweeps between theirs.

Differences from NanoVNA-D
--------------------------

To fit the analyzer UI into the H4's flash, the classic UI's MEASURE module
(LC matching, cable and resonance calculations on the trace) is compiled out;
NanoAA's L-MATCH and CABLE tools and resonance search replace it. TIFF
screenshots and firmware dumping to SD are also omitted. Everything else in
the classic UI is unchanged.

Building
--------

Requires `arm-none-eabi-gcc` (tested with 13.2) and `make`; Python 3 for the
.dfu file.

    make                # build/NanoAA-H4.bin, .hex, .elf
    make dfufile        # build/NanoAA-H4.dfu
    make flash          # flash with dfu-util

The firmware uses about 135 KB of the 142 KB code area that NanoVNA-D leaves
in front of the calibration slots.

### Simulator and tests

`sim/` compiles the NanoAA UI for the host with a framebuffer display,
modelled antennas (dipole, fan dipole, EFHW, vertical) and cables, and a small
script language for taps, jog switch events and screenshots.

    make -C sim test    # analysis unit tests
    make -C sim shots   # run sim/scripts/*.txt, PNGs in sim/out/

Source layout
-------------

| Path | Contents |
|---|---|
| `aa/aa_core.c` | SWR, impedance, minimum and bandwidth search, resonances, L-network, TDR |
| `aa/aa_bands.c` | IARU band plans and view ranges |
| `aa/aa_ui.c` | screens, panels, menus, keypads, calibration wizard |
| `aa/aa_gfx.c`, `aa/aa_fonts.c` | themes, tile renderer, fonts |
| `aa/aa_port_nanovna.c`, `ui.c` | glue to the NanoVNA-D firmware |
| `tools/gen_fonts.py` | font generator; `tools/bin2dfu.py` DfuSe packer |
| `sim/` | host simulator, test scripts, unit tests |

The changes to NanoVNA-D's own files are small and guarded by
`__ANTENNA_ANALYZER__` (see `git diff 794c04b`); NanoVNA-D's original README
is in `README.NanoVNA-D.md`.

License and credits
-------------------

GPL-3.0-or-later, like NanoVNA-D and the original NanoVNA (full text in `COPYING`).

- NanoVNA by @edy555 (Takahiro Tomita), NanoVNA-H and H4 hardware by
  @hugen79, NanoVNA-D firmware by @DiSlord
- Fonts rendered from DejaVu Sans Condensed Bold; see `aa/FONT-LICENSE.txt`
