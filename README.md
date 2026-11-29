*Maintaining and building on the code from http://wiki.openmusiclabs.com/wiki/Digix0x, as found at https://www.modwiggler.com/forum/viewtopic.php?t=289244*

# digix0x TB-303 Emulator

A digital emulation of the Roland TB-303 synthesizer. This project recreates the iconic 303 sound with real-time audio synthesis, envelope shaping, accent and slide features, and a step sequencer.

> **Current development (branch `feature/esp32-dual-target`):** the synth engine now runs on both the original SAMD51 M4 boards and ESP32 (classic/S3/C6 family) from one codebase, with MIDI I/O and I2S audio running concurrently with 5 analog pot inputs. Board selection is configuration-only — see [BUILDING.md](BUILDING.md). The original single-target M4 code remains on `main`.

## Features

-   Classic TB-303 style sawtooth oscillator (plus per-note square wavetable)
-   Four-pole resonant diode ladder filter emulation
-   Accent and slide (portamento) handling
-   Step sequencer with rest, accent, and slide flags
-   MIDI input: notes (velocity > 64 = accent, legato = slide), pitch bend, CC control of all 5 knobs, external clock/start/stop (24 ppqn) with internal-sequencer fallback
-   Real-time synthesis: timer ISR on SAMD51, I2S-DMA task on ESP32

## Listen

<video src="host/test_sweep.mp4" controls title="digix0x cutoff/resonance sweep"></video>

▶ Lossless master: **[test_sweep.wav](host/test_sweep.wav)** — the internal pattern rendered by the exact firmware engine (float output path, 50 kHz):

-   0:00–3.84 — hold (cutoff 50, resonance 50)
-   3.84–7.68 — cutoff sweep 0 → 100
-   7.68–9.60 — cutoff back to 50
-   9.60–13.44 — resonance sweep 0 → 100

Regenerate with the host harness (see [BUILDING.md](BUILDING.md)); play it live with keys in the Mac simulator (`make -C host sim`).

## Hardware Considerations

Everything in this section is configuration, not code: board, DAC, MIDI transport and sample rate are selected in `config.h` / `platformio.ini`, and the same firmware runs on every target below.

### Supported hardware

| Board | Audio | MIDI | Notes |
|---|---|---|---|
| Adafruit Metro / Feather / ItsyBitsy M4 (SAMD51) | Onboard 12-bit DAC (A0) and/or I2S | USB (MIDIUSB) + UART (Serial1) | The original target; Feather M4 is the current hardware prototype |
| ESP32 (WROOM DevKit) | I2S | UART | No USB device port |
| ESP32-S3 DevKit | I2S | UART + native USB | Planned final form |
| ESP32-C6 DevKit | I2S | UART | Single-core; no USB MIDI (USB is debug/serial) |
| Mac (simulator) | CoreAudio | Keyboard + CoreMIDI | No hardware needed — see below |

-   **Controls:** 5 potentiometers (or CV sources) for Accent / Resonance / Cutoff / Decay / Envelope Modulation, sampled concurrently with audio and MIDI. SAMD pins A1–A5; ESP32 ADC1 pins auto-selected per chip in `config.h`. Plus a saw/square toggle switch (MIDI CC 70 also switches waveform).
-   **MIDI wiring:** DIN/TRS via the standard optocoupler input circuit into the board UART (31250 baud). USB MIDI where the chip supports it.
-   **Power:**  3.3V logic throughout (check your board’s requirements).

### Audio output / supported DACs

**1. I2S DAC (recommended)** — any config-free I2S DAC, 32-bit frames at the configured sample rate (48 kHz on ESP32/simulator, 50 kHz on the Feather build): **PCM5102A** breakout (line-level, target part), MAX98357A (speaker amp, bench use), UDA1334A. No MCLK or register setup needed; PLL parts lock to the sample rate. I2S receives the full-resolution float render (the 12-bit path below measures ~27 dB more quantization hiss — A/B files: `host/compare_12bit.wav` vs `host/compare_32bit.wav`, rendered by the host harness).

**2. Onboard DAC (SAMD51 only)** — 12-bit DAC on A0 with a simple RC low-pass (e.g. 1kΩ series + 10nF to GND). Zero extra parts; this is the legacy path and its output value is bit-identical to the original code.

DACs needing I2C register init (PCM5122, ES9038, WM8731) are not yet supported — see Future Work. Note: ItsyBitsy M4 doesn't support I2S DACs like PCM5102 [source](https://www.mouser.com/pdfdocs/introducing-adafruit-itsybitsy-m4.pdf?srsltid=AfmBOopDvCFJST56uh57h6QK3D61dIotFfml4tWEUYYRJc_unQqp5E1G) — use its onboard DAC.

### Ideal hardware (dedicated-board reference build)

If you are spinning a purpose-built board rather than prototyping on dev boards, this is the configuration the firmware and the noise guidance below are aimed at:

-   **MCU: ESP32-S3** (module or bare chip) — dual-core 240 MHz, native USB for MIDI, enough ADC1 channels for all 5 pots alongside I2S. ESP32-C6 and classic ESP32 remain supported fallbacks (UART MIDI only); SAMD51 stays supported for the original M4 hardware.
-   **DAC: PCM5102A on-board, in PLL mode (no MCLK)** — line-level, config-free, locks at 48 kHz. Give it its own low-noise 3.3 V LDO (see noise section) instead of the MCU rail; add a proper headphone amp stage if headphones are a primary output, rather than driving them from the line output.
-   **MIDI: both** — native USB MIDI for the DAW, plus opto-isolated DIN (or TRS) MIDI in on the UART as the ground-noise-proof performance input. Classic ESP32/C6 builds are DIN/UART only.
-   **Controls:** 5 panel pots on ADC1 (Accent / Resonance / Cutoff / Decay / Envelope Modulation) plus a saw/square toggle switch, with MIDI CC takeover and pot pickup as implemented in firmware — no extra panel electronics needed beyond RC filtering at the ADC pins.
-   **Power/layout:** USB-C or 5 V input at one board edge, MCU next to it, DAC and output jack at the opposite edge on a solid ground plane, clean filtered DAC rail, radio (Wi-Fi/BT) disabled in firmware if unused. Details and rationale in the noise section below — this layout is what gets idle noise from "audible under OTT" to below −90 dBFS.

The Feather M4 + GY-PCM5102 perfboard prototype remains the cheap way to validate all of this in hardware before committing to a board; expect it to be noisier than the reference build for the wiring/power reasons below, not because of any firmware difference.

### USB noise, power & grounding

A breadboard/perfboard prototype (Feather M4 + GY-PCM5102, USB-powered, headphones straight off the DAC) can sound hissy/whiny, especially with heavy downstream processing (e.g. OTT or any upward compression, which raises low-level noise into audibility). Measurement says this is **hardware coupling, not the synth engine**:

- With the engine stopped, the Feather's idle output captured via an audio interface is essentially digital silence (≈ −69 dBFS RMS at the capture gain, peak 82/32768 — the core renders zeros when idle).
- The residual spectrum has tonal peaks at **8 kHz and 16 kHz** (plus faint harmonics around 1.4/2.8/4.1 kHz). 8 kHz is the USB microframe rate — a fingerprint of computer USB power/ground noise reaching the DAC. Nothing in the DSP runs at 8 kHz, and the old software hiss source (12-bit output quantization) was already removed by the float I2S render path.
- It is loudest on headphones because they hang directly off a DAC whose supply and ground are the computer's USB 5 V → Feather 3.3 V rail, at high sensitivity. An interface input on its own supply hears the same noise far less. Perfboard makes it worse: long unshielded wires, shared ground runs, no local regulation/decoupling at the DAC, and multiple ground paths (Mac → USB → Feather → DAC → headphones/interface).

**Quick diagnosis (30 s each):** power the board from a USB power bank/charger with no computer attached — if the whine vanishes or changes, it is USB-borne; unplug the interface cable while listening on headphones to remove a ground-loop leg; move the mouse / send bursts of MIDI and listen for the noise modulating with bus activity.

**Mitigations on the prototype:** ferrite bead + local decoupling (100 µF + 100 nF) on the DAC's 3.3 V feed; power the DAC from a clean regulator or battery rather than the Feather rail; short, single-point (star) grounding between Feather, DAC and output; a USB isolator dongle between computer and board if USB MIDI is needed; and a small headphone amp stage rather than driving phones from the line output.

**For a dedicated PCB** (the fix that makes the source of power stop mattering; target idle noise below −90 dBFS):

- **Clean DAC rail:** never power the DAC from the MCU regulator. Give the PCM5102 its own low-noise LDO (TPS7A20 / LP5907 / TPS7A47 class) from 5 V, plus a ferrite bead + 10 µF/100 nF filtering between the digital 3.3 V and the DAC's digital supply, decoupling within a few mm of the pins. Any switching regulator lives at the board edge and only ever feeds the analog rail through an LDO.
- **Partitioned layout, one solid ground plane:** USB connector + ESP32 at one edge, DAC + output jack at the opposite edge. Don't split the plane; keep noise currents in their own neighbourhood by placement. Route USB D+/D− and I2S clocks (22–33 Ω series resistors at the source) short and never across the analog section, keep the PCM5102 in PLL mode (no MCLK to route), keep output traces short with the datasheet RC low-pass at the DAC pins, feed the 5 pots from the filtered side of the rail with a small RC at each ADC pin, and keep the DAC clear of the ESP32 antenna (Wi-Fi/BT bursts couple like USB noise — disable the radio in firmware if unused).
- **Break the ground path for true silence:** filtering gets most of the way, but USB MIDI forces a ground wire to the computer. Either fit a USB isolator between connector and ESP32-S3 (ADuM3160/3165 class — S3 USB is full-speed, so these work; isolated DC/DC for power, routed slot under the barrier, no copper crossing it), or make opto-isolated DIN MIDI the performance input and treat USB as a programming port, as most commercial synths do. With a metal enclosure, tie the jack ground and USB shell to chassis at the connector rather than across the board.

## Software Requirements

-   **PlatformIO** (recommended): `platformio.ini` provides `esp32-c6`, `esp32-s3`, `esp32` and `metro_m4` environments; all verified building. Libraries resolve automatically.
-   **Arduino IDE** also works for the SAMD build: “Adafruit SAMD Boards” via Boards Manager, plus `SAMD51_InterruptTimer`, `MIDIUSB`, and (only for I2S output) Adafruit Zero I2S. Open `digix0x.ino`.
-   **Host tools (Mac/Linux):** a C compiler for the simulator/tests; Python 3 + numpy/scipy in `.venv` for the hardware-validation scripts.

All lookup tables and sources must stay together in the sketch folder (`303filt_*.h`, `midi_note_table_48k_invert3.h`, `saw_edge2.h`, `sqwavs.h`, `sinetable.h`, `tb303_core.c`, …).

## Setup and Usage

**No hardware (Mac simulator):**
```
make -C host sim && ./host/sim
```
Realtime playback with keyboard piano, knob keys, a 16-step sequencer/editor and CoreMIDI input — see [BUILDING.md](BUILDING.md) for the key map.

**ESP32:**
```
pio run -e esp32-c6 -t upload   # or esp32-s3 / esp32
```
Wire the I2S DAC and up to 5 pots per `config.h` (defaults per chip are in that file), connect DIN MIDI via optocoupler, power up — the internal pattern plays immediately; send MIDI clock/notes from a DAW to take over.

**SAMD51:** open `digix0x.ino` in Arduino IDE (or `pio run -e metro_m4 -t upload`), select your M4 board, upload. Pots on A1–A5, audio from A0 and/or I2S per `config.h`.

Full wiring, build and validation instructions: [BUILDING.md](BUILDING.md).

## How It Works

-   The DSP engine is platform-free C99 in `tb303_core.c`: oscillator, diode ladder filter, envelope generators, accent, slide, sequencer and MIDI note/clock handling. It renders one sample per call at 50 kHz (filter internally oversampled 4× with 5 µs steps).
-   Hardware access goes through a small HAL (`platform.h`): `platform_samd51.h` (timer ISR + DAC/I2S + USB/UART MIDI) and `platform_esp32.h` (I2S-DMA audio task + UART/USB MIDI + ADC pots). I/O selection and pin maps live in `config.h`.
-   Patterns can be edited in the pattern headers (`everybody303.h`, `default.h`, `riser.h`) or replaced at runtime via `tb303_set_sequence()`.

## Hardware Validation (303wavs)

The `303wavs/` folder holds raw VCO captures from a real 303 (saw + square, MIDI notes 12–76, 96 kHz). `host/validate_vco.py` renders our oscillator for every note (`make -C host validate`) and compares pitch, period-averaged waveform shape, and harmonic content:

-   Waveform correlation vs hardware: **median 0.9985, minimum 0.987** across 108 matched notes; harmonic error median **0.21 dB**. The oscillator emulation is solid.
-   The comparison found a real bug: MIDI input played **~1030 cents flat** (the inherited `-23` note offset). Now fixed (`MIDI_NOTE_OFFSET 13` + an 18-step tuning trim in `tb303_core.c`); MIDI pitch error is now **median −2 cents**, guarded by the regression test `host/test_tuning.c` (`make -C host test`).
-   Note the note table stores `(increment, inverse)` pairs — tuning offsets must stay even or pitch inverts. See comments in `tb303_core.c`.
-   Through-filter comparison is still open: the captures are VCO-only, so filter validation awaits full-synth hardware recordings (play the `host/test_midi.wav` phrase on both, dial the hardware knobs to match, record, compare).

## Future Work

-   **Sample-rate move (48/96 kHz):** currently 50 kHz because the filter coefficient table (`303filt_coeff_5us.h`, 1024 cutoff steps × 6 gains) is tuned for 5 µs steps. Moving rates means rescaling that table by `Ts_new/Ts_old` (gains are linear in `Ts`) **plus** every other per-sample constant: note-table increments, decay multipliers (`m_new = m_old^(Fs_old/Fs_new)`), accent/slide gains, envelope timer counts, sequencer tempo. Recommended approach: refactor the core to derive constants from sample rate at init, then golden-master A/B against 50 kHz renders and re-run the 303wavs validation. Standard rates only matter for fixed-rate codecs/USB audio; PLL DACs (e.g. PCM5102A) lock at 50 kHz today.
-   **ESP32-S3 as final form:** native USB MIDI (already gated in code), dual core at 240 MHz. ESP32-C6 works now via UART MIDI (no USB device peripheral; BLE MIDI is a possible later addition).
-   **Configurable I/O growth:** DACs needing register setup (PCM5122, ES9038, WM8731) need an I2C init path in the HAL.
-   **Filter hardware captures** for through-filter validation (see above).

## Customization

-   **Patterns:** edit the pattern headers (`everybody303.h` is the default; `default.h`, `riser.h` are alternates) or call `tb303_set_sequence()` at runtime. Pattern bytes are `note | accent<<6 | slide<<7`, note 0 = rest.
-   **I/O selection:** everything lives in `config.h` — audio out (DAC / I2S / both), MIDI sources (USB / UART), sample rate, and all pin assignments (ESP32 defaults auto-select per chip).
-   **MIDI control:** CC 71/74/75/76/77 drive Resonance/Cutoff/Env-Mod/Decay/Accent with pot pickup (a pot re-takes its parameter when swept through the live value); CC 70 switches waveform (<64 saw, ≥64 square, physical switch re-takes on toggle); velocity > 64 accents; overlapping notes slide.
-   **Filter/envelope behaviour:** coefficients and tables are in `303filt_coeff_5us.h` and `303_vcf_decay_table.h` — see the tuning/validation notes above before touching them.
-   **Trying sounds without hardware:** the Mac simulator (`host/sim.c`) and offline renders (`make -C host test`) run the identical engine.

## References

-   [Roland TB-303](https://en.wikipedia.org/wiki/Roland_TB-303)  background
-   [Adafruit Metro M4 Express](https://www.adafruit.com/product/3382)
-   [BUILDING.md](BUILDING.md) — wiring, builds, simulator keys, validation workflow
