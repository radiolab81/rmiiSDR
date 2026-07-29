# rmiiSDR

![rmiiSDR — FPGA-only Ethernet-to-RF bridge](www/rmiisdr_banner.svg)

**An FPGA-only, RMII-based Software-Defined-Radio bridge for continuous, elastic-buffered sample streaming over Ethernet/UDP.**

rmiiSDR is the FPGA-only sibling of [radiolab81](https://github.com/radiolab81/)'s `smiSDR` and `parlioSDR` projects. Where `smiSDR` (Secondary Memory Interface) and `parlioSDR` (Parallel I/O) target microcontroller/SoC peripherals (e.g. ESP32-class PARLIO / Raspberry PI SMI interfaces) to move HF sample streams between a host and a DAC/ADC front-end, **rmiiSDR replaces the host-side peripheral with a small, self-contained FPGA design** that speaks raw **RMII Ethernet** directly to a low-cost 10/100 PHY. No embedded CPU, no MAC IP core, no soft-core processor, and no operating system are involved — the entire Ethernet → IPv4 → UDP → command/sample pipeline down to the elastic RAM buffer and the DDS-paced DAC output is built from scratch in synthesizable Verilog-2001, verified with a cycle-accurate Verilator testbench.

The design goal is a **generalist SDR building block ("Baukasten")**: any host application capable of sending raw UDP packets (GNU Radio's `UDP Sink`, custom Python/C tools, etc.) can stream 8-bit or 16-bit interleaved I/Q or real samples to the FPGA, control the target sample rate and word width with simple ASCII commands, and rely on a configurable elastic buffer to survive network jitter and short outages (tens of milliseconds) without dropping samples — all without needing any driver, embedded stack, or vendor SDK beyond a plain Ethernet PHY and (optionally) an external SRAM/SDRAM/PSRAM chip.

---

## Table of contents

1. [Project background](#project-background)
2. [System architecture](#system-architecture)
3. [Data path walkthrough](#data-path-walkthrough)
4. [Clock domains and CDC](#clock-domains-and-cdc)
5. [Module reference](#module-reference)
6. [Protocol / wire format](#protocol--wire-format)
7. [Command interface (port 5000)](#command-interface-port-5000)
8. [Sample interface (port 1234)](#sample-interface-port-1234)
9. [Elastic buffering strategy](#elastic-buffering-strategy)
10. [Top-level parameters and ports](#top-level-parameters-and-ports)
11. [Testbench (`sim_main.cpp`)](#testbench-sim_maincpp)
12. [Test cases](#test-cases)
13. [Building and running the simulation](#building-and-running-the-simulation)
14. [Repository layout](#repository-layout)
15. [Porting to a real FPGA](#porting-to-a-real-fpga)
16. [Compatibility with smiSDR's DUC gateware](#compatibility-with-smisdrs-duc-gateware)
17. [Known limitations / simplifications](#known-limitations--simplifications)
18. [Roadmap ideas](#roadmap-ideas)

---

## Project background

`smiSDR` and `parlioSDR` (radiolab81) stream SDR samples between a host PC and a microcontroller-class DAC/ADC bridge using the ESP32's PARLIO or Rasberry Pi SMI peripherals. rmiiSDR asks: *what if the bridge itself were a small, cheap FPGA (Cyclone II/IV/10-class) with nothing but an RMII Ethernet PHY attached, and no embedded processor at all?*

The result is a fully combinational-plus-clocked pipeline that:

- Terminates 10/100 Mbit Ethernet at the RMII pin level (`REF_CLK`, `CRS_DV`, `RXD[1:0]`) — receive-only, no MAC IP core.
- Parses Ethernet II frames, IPv4 headers and UDP datagrams entirely in custom state machines.
- Splits traffic by UDP destination port into a **sample channel** (default port 1234) and a **command channel** (default port 5000).
- Reassembles the sample byte stream into 8-bit or 16-bit words.
- Buffers samples in a large elastic FIFO backed by an external (or internal reference) synchronous RAM, to absorb network gaps of 10–20+ ms.
- Drains that buffer at an **absolute, arbitrary target sample rate** (not just an integer divider of the system clock) using a DDS/NCO-style phase accumulator, and drives a parallel DAC bus.

Everything downstream of the RMII pins is FPGA-fabric-only: no NIOS/soft CPU, no third-party Ethernet MAC/PHY IP, no RTOS.

---

## System architecture

```
                 ref_clk (50 MHz, RMII)                         sys_clk (100 MHz, configurable)
        ┌────────────────────────────────┐        ┌───────────────────────────────────────────────────────────┐
        │                                │        │                                                           │
CRS_DV ─┤                                │        │                                                           │
RXD[1:0]┤   rmii_phy_rx.v                │        │                                                           │
        │   (RMII dibit deserializer)    │        │                                                           │
        │        │ byte + sof/eof        │        │                                                           │
        │        ▼                       │        │                                                           │
        │   cdc_fifo_async.v  ───────────┼────────►   eth_frame_rx.v                                          │
        │   (Gray-code async FIFO,       │        │   (Preamble/SFD/MAC/EtherType/FCS, extracts IP payload)   │
        │    ref_clk → sys_clk bridge)   │        │        │                                                  │
        └────────────────────────────────┘        │        ▼                                                  │
                                                  │   ipv4_udp_rx.v                                           │
                                                  │   (IHL/fragmentation/protocol check, extracts UDP payload)│
                                                  │        │                                                  │
                                                  │        ▼                                                  │
                                                  │   port_router.v                                           │
                                                  │   (splits by UDP dst port)                                │
                                                  │     │              │                                      │
                                                  │  sample port    cmd port                                  │
                                                  │  (1234)          (5000)                                   │
                                                  │     │              │                                      │
                                                  │     ▼              ▼                                      │
                                                  │ sample_assembler.v  cmd_parser.v                          │
                                                  │ (8/16-bit sample    ("rate <MSps>",                       │
                                                  │  reassembly + FIFO)  "width 8|16")                        │
                                                  │     │                    │                                │
                                                  │     ▼                    │  rate_hz_o, width_is16_o,      │
                                                  │ ext_ram_fifo.v ◄─────────┘  cfg_update_o                  │
                                                  │ (elastic buffer, external  │                              │
                                                  │  or internal sync RAM)     │                              │
                                                  │     │                      │                              │
                                                  │     ▼                      ▼                              │
                                                  │           universal_dac.v                                 │
                                                  │  (DDS/NCO phase accumulator, absolute Hz rate,            │
                                                  │   width adaptation, underrun counting)                    │
                                                  │                    │                                      │
                                                  │                    ▼                                      │
                                                  │        dac_data_o / dac_clk_o / dac_data_valid_           │
                                                  └───────────────────────────────────────────────────────────┘
```

Top-level integration of all of the above lives in **`rmii_udp_top.v`**.

---

## Data path walkthrough

1. **`rmii_phy_rx.v`** samples `CRS_DV`/`RXD[1:0]` every `REF_CLK` edge (50 MHz), assembles 2-bit "dibits" LSB-first into bytes, and produces `rx_byte`/`rx_byte_vld` plus a `rx_frame_end` pulse when carrier sense drops. Purely combinational framing (no preamble/SFD awareness) — this keeps the module small and independently testable.
2. **`cdc_fifo_async.v`** carries that byte stream (plus a 9th "end-of-frame" marker bit) across the clock domain boundary into `sys_clk`, using the classical Cliff Cummings dual-clock, Gray-coded pointer FIFO with double-flop synchronizers.
3. **`eth_frame_rx.v`** scans for the Ethernet preamble (`0x55`...) and SFD (`0xD5`), consumes destination/source MAC and EtherType, filters for `0x0800` (IPv4) and (optionally) the local MAC, then streams the IP payload out while holding back the last 4 bytes of the frame in a delay line (since Ethernet II has no explicit payload-length field, the FCS trailer is only recognizable once the frame has ended). CRC-32 (`crc32_eth.v`) is computed continuously and checked against a known magic residue (`0xDEBB20E3`) purely for diagnostics — a mismatch increments a counter but does not drop the frame.
4. **`ipv4_udp_rx.v`** parses the IPv4 header (variable IHL, fragmentation flags, protocol field), rejects non-UDP/fragmented/wrong-destination packets, then extracts the UDP destination port, payload length and the raw UDP payload byte stream. IP/UDP checksums are intentionally *not* validated (see [Limitations](#known-limitations--simplifications)).
5. **`port_router.v`** demultiplexes the UDP payload stream into two channels based on `udp_dst_port`: the **sample channel** (default 1234) and the **command channel** (default 5000).
6. **`cmd_parser.v`** parses ASCII commands such as `rate 5`, `rate 12.5`, `width 8`, `width 16` from the command channel, one datagram = one command, and pulses `cfg_update_o` whenever a register changes.
7. **`sample_assembler.v`** reassembles the sample channel byte stream into 8-bit or 16-bit (little-endian, GNU-Radio-style "interleaved short") words according to the currently configured width, and buffers them into a small on-chip FIFO exposed as a standard Valid/Ready stream. Byte-pair alignment is reset at every UDP datagram boundary (`sof`) to avoid a permanent 1-byte shift if a datagram is ever lost.
8. **`ext_ram_fifo.v`** is a large elastic buffer that fronts an external (or, by default, internal reference) synchronous single-port RAM (`ram_addr/wdata/we/re/rdata`, 1-cycle read latency, one access per cycle). It arbitrates reads (prefetch, prioritized — the DAC side is latency-critical) and writes, exposes fill level / almost-full / almost-empty flags, and counts overflow/underflow events.
9. **`universal_dac.v`** drains the elastic buffer at an **absolute target rate in Hz** (not a clock divider!) using a DDS-style phase accumulator (`phase_inc = round(rate_hz · 2^ACC_WIDTH / SYS_CLK_HZ)`, computed once per rate change via a sequential shift-subtract divider). Every accumulator overflow emits one sample on the parallel DAC bus (`dac_data_o`, `dac_clk_o`/`dac_data_valid_o`), adapting 8-bit or 16-bit significant samples to the configured `DAC_WIDTH`. Underruns (tick due, no valid sample) hold the last output value and increment a counter rather than jumping to zero.

---

## Clock domains and CDC

| Domain      | Frequency (typical)      | Modules                                                              |
|-------------|---------------------------|------------------------------------------------------------------------|
| `ref_clk`   | 50 MHz (RMII REF_CLK)     | `rmii_phy_rx.v`, write side of `cdc_fifo_async.v`                     |
| `sys_clk`   | 100 MHz (parameterizable via `SYS_CLK_HZ`) | Everything else: `eth_frame_rx.v` → `universal_dac.v`   |

The **only** clock-domain crossing in the design is the single asynchronous FIFO in `cdc_fifo_async.v`. It uses independent asynchronous resets per side (`wr_rst_n` / `rd_rst_n`), Gray-coded binary pointers, and 2-flop synchronizers, with full/empty flags deliberately derived only from *already-registered* pointers (not look-ahead) to avoid a combinational ring dependency that Verilator would flag as `UNOPTFLAT`. `sys_clk` need not be frequency- or phase-related to `ref_clk` at all.

---

## Module reference

| File | Role |
|---|---|
| `rmii_phy_rx.v` | RMII pin-level receiver: dibit deserialization into bytes, carrier-sense-based frame-end detection. |
| `cdc_fifo_async.v` | Generic asynchronous dual-clock FIFO (Gray-code pointers) for the `ref_clk` → `sys_clk` crossing. |
| `eth_frame_rx.v` | Ethernet II frame parser: preamble/SFD detection, MAC/EtherType filtering, FCS delay-line + diagnostic CRC check, extraction of the IP payload stream. |
| `crc32_eth.v` | Combinational, one-byte-per-cycle reflected CRC-32 update function (Ethernet/zlib polynomial `0xEDB88320`), reusable for both live checking and self-test. |
| `ipv4_udp_rx.v` | IPv4 header parser (variable IHL, fragmentation/protocol checks, optional destination-IP filter) and UDP header/payload extractor. |
| `port_router.v` | Byte-stream demultiplexer by UDP destination port (sample channel vs. command channel). |
| `cmd_parser.v` | ASCII command parser (`rate <MSps>`, `width 8|16`) driving the runtime configuration registers. |
| `sample_assembler.v` | Reassembles the sample byte stream into 8/16-bit words and buffers them in a small synchronous FIFO with a Valid/Ready output. |
| `ext_ram_fifo.v` | Large elastic-buffer FIFO fronting an external (or internal) synchronous single-port RAM; arbitrates a 2-deep skid/prefetch buffer for FWFT-style read latency hiding. |
| `generic_sync_ram.v` | Default/reference synchronous single-port RAM (infers on-chip BRAM); drop-in placeholder for a real external SRAM/SDRAM/PSRAM controller with the same interface. |
| `universal_dac.v` | DDS/NCO-based sample-rate generator and parallel DAC output driver; rate is an absolute Hz value, independent of `SYS_CLK_HZ`'s relationship to it. |
| `rmii_udp_top.v` | Top-level integration of the entire pipeline, with configurable filtering, port numbers, buffer sizes, RAM source selection, and DAC/system clock parameters. |
| `sim_main.cpp` | Verilator C++ testbench: Ethernet/IPv4/UDP packet construction, RMII bus modeling, pacing/gap injection, DAC output capture, and pass/fail diagnostics. |
| `Makefile` | Builds the Verilator simulation binary and defines the automated test targets described below. |

---

## Protocol / wire format

- **Layer 2:** Standard Ethernet II frames (preamble + SFD + 6B dest MAC + 6B src MAC + 2B EtherType + payload + 4B FCS). Only EtherType `0x0800` (IPv4) is accepted. `LOCAL_MAC` and an optional MAC filter (`ENABLE_MAC_FILTER`, accepting the configured MAC or broadcast) are parameters of `eth_frame_rx.v` / `rmii_udp_top.v`.
- **Layer 3:** IPv4 with variable IHL (options are skipped, not interpreted). Only protocol `17` (UDP) is accepted; fragmented packets (`MF` set or non-zero fragment offset) are dropped — reassembly is intentionally not implemented, since typical GNU Radio UDP sinks send unfragmented datagrams of a sensible size. An optional destination-IP filter (`ENABLE_IP_FILTER`, `LOCAL_IP`) is available.
- **Layer 4:** UDP. Neither the IP header checksum nor the UDP checksum is validated (the latter is optional per RFC 768; `0x0000` — "no checksum used" — is what typical GNU Radio UDP sinks on x86 send anyway).
- **Application layer / channels:**
  - **UDP port 1234 (configurable via `SAMPLE_UDP_PORT`)** — raw sample payload stream (see [Sample interface](#sample-interface-port-1234)).
  - **UDP port 5000 (configurable via `CMD_UDP_PORT`)** — one ASCII command per UDP datagram (see [Command interface](#command-interface-port-5000)).

---

## Command interface (port 5000)

Each UDP datagram sent to the command port must contain **exactly one** ASCII command, digits only (no sign, no exponent notation), with an optional trailing `\n`/`\r` that is tolerated but not required:

| Command | Effect |
|---|---|
| `rate 5` | sets the target sample rate to 5,000,000 Hz |
| `rate 10` | sets the target sample rate to 10,000,000 Hz |
| `rate 12.5` | sets the target sample rate to 12,500,000 Hz (up to 2 decimal places supported) |
| `width 8` | switches to 8-bit samples |
| `width 16` | switches to 16-bit samples |

`cmd_parser.v` is a small ASCII state machine that, on successful parse, pulses `cfg_update_o` for one cycle and updates `rate_hz_o` / `width_is16_o` accordingly. Unrecognized commands or invalid width values increment `cmd_error_count_o` and leave the current configuration unchanged. Defaults after reset are **5 MSa/s, 8-bit**.



---

## Sample interface (port 1234)

The sample channel carries raw sample bytes, no framing beyond UDP datagram boundaries:

- **8-bit mode (`width 8`):** every byte is one independent sample (unsigned, zero-extended into the low byte of the internal 16-bit sample word).
- **16-bit mode (`width 16`):** every two bytes form one 16-bit sample, **little-endian** (first byte = low byte) — matching GNU Radio's "interleaved short" UDP sink on a typical x86 host.

Byte-pair alignment for 16-bit mode is re-synchronized at every new UDP datagram (`sof`), so a lost datagram never causes a permanent one-byte shift for subsequent datagrams. If a datagram ends with an odd byte count while in 16-bit mode (which shouldn't happen with a correctly configured sender), the orphaned low byte is discarded rather than forming a corrupted sample.

---

## Elastic buffering strategy

The whole point of rmiiSDR's downstream pipeline is to decouple **bursty, jittery Ethernet arrival** from a **smooth, precisely-timed DAC output** — even across DAC-side network gaps.

- `sample_assembler.v` provides a small on-chip FIFO (`SAMPLE_FIFO_AWIDTH`, default 1024 samples) as a short-term shock absorber directly after byte reassembly.
- `ext_ram_fifo.v` provides the *real* elastic buffer, sized to hold tens of milliseconds of samples (`RAM_ADDR_WIDTH`, e.g. 17 bits → 131,072 samples ≈ 26 ms at 5 MSa/s). Because on-chip BRAM on small/mid-range FPGAs (Cyclone II/IV/10, etc.) is generally too small for this, the module is designed against a generic **external synchronous RAM interface** (address/data/we/re, 1-cycle read latency, one access per cycle) so that a real SRAM/SDRAM/PSRAM controller can be swapped in without touching any other module (`USE_INTERNAL_REF_RAM=0` at the top level routes the RAM ports to the top-level pins instead of instantiating the on-chip `generic_sync_ram.v` reference implementation).
- `universal_dac.v` drains the buffer at the configured absolute rate regardless of how the RAM is filled, using its own DDS-based clock and reporting underrun counts if the buffer ever empties.

This is why a real-world source (and the testbench, by default) should send with a small constant **headroom** — sending slightly ahead of "just in time" so that the RAM buffer maintains a standing reserve that can absorb short outages without an immediate underrun.

---

## Top-level parameters and ports

Key `rmii_udp_top.v` parameters (see in-file comments for the full/current list):

| Parameter | Default | Meaning |
|---|---|---|
| `ENABLE_MAC_FILTER` / `LOCAL_MAC` | `0` / `00:11:22:33:44:55` | optional destination-MAC filtering |
| `ENABLE_IP_FILTER` / `LOCAL_IP` | `0` / `192.168.1.10` | optional destination-IP filtering |
| `SAMPLE_UDP_PORT` / `CMD_UDP_PORT` | `1234` / `5000` | UDP port assignment for the two channels |
| `CDC_FIFO_AWIDTH` | `6` | depth of the RMII → sys_clk async FIFO (64 bytes) |
| `SAMPLE_FIFO_AWIDTH` | `10` | depth of the small sample-assembler pre-buffer (1024 samples) |
| `RAM_ADDR_WIDTH` | `17` | depth of the elastic RAM buffer (131,072 samples) |
| `USE_INTERNAL_REF_RAM` | `1` | `1` = use on-chip `generic_sync_ram.v`; `0` = drive external RAM ports |
| `DAC_WIDTH` | `16` | width of the parallel DAC output bus |
| `SYS_CLK_HZ` | `100_000_000` | actual `sys_clk` frequency, used by the DDS rate calculation |

Top-level ports expose the RMII PHY interface (`ref_clk`, `ref_rst_n`, `crs_dv`, `rxd[1:0]`), the system clock/reset, the parallel DAC output (`dac_data_o`, `dac_clk_o`, `dac_data_valid_o`), the external RAM interface (address/data/we/re), the live configuration registers (`rate_hz_o`, `width_is16_o`, `cfg_update_o`), and a comprehensive set of diagnostic counters (Ethernet frame/CRC-error counts, UDP packet/drop counts, command-error count, CDC/assembler/RAM-buffer overflow/underflow counts, DAC underrun count and rate-valid flag, RMII link-active flag, and the last parsed UDP payload length).

---

## Testbench (`sim_main.cpp`)

`sim_main.cpp` is a self-contained Verilator C++ testbench for `rmii_udp_top.v` that emulates an entire network path and a GNU-Radio-like data source purely in software, so the full RTL pipeline can be exercised without any real hardware or PHY:

- **Full protocol stack construction:** builds real Ethernet II frames (preamble, SFD, MAC/EtherType, correct IP header + checksum, UDP header, payload, computed CRC-32 FCS with padding to the Ethernet minimum frame size) for both the command channel and the sample channel.
- **RMII bus modeling:** serializes each frame onto the simulated `CRS_DV`/`RXD[1:0]` pins at 2 bits per `REF_CLK` cycle (50 MHz), including inter-packet gaps.
- **Realistic pacing:** by default, the sample input file (`input_samples.bin`, raw binary GNU Radio-style samples) is **not** blasted onto the RMII bus at line rate; instead it is throttled to approximate the configured rate (`--pace-rate`, default = `--rate`), the way a real UDP source would actually behave. `--burst` restores the old line-rate flooding behavior for deliberately testing the overflow protection.
- **Configurable network impairment simulation:**
  - `--headroom-ms <ms>` — sends the stream a fixed number of milliseconds *ahead* of nominal pacing, building up a standing reserve in the elastic buffer.
  - `--gap-ms <ms>` / `--gap-at-ms <ms>` — inserts a simulated Ethernet outage of a given duration at a given (or automatically midpoint-selected) point in the nominal timeline.
- **Command channel priming:** sends the configured `rate`/`width` commands to port 5000 before streaming samples.
- **DAC output capture:** samples `dac_data_o` on every `dac_clk_o`/`dac_data_valid_o` strobe and writes the captured stream to `output_samples.bin`, so the receive path can be verified against the original input for byte-exact equality where applicable.
- **Buffer drain tracking:** after the last packet has been written to the simulated RMII bus, the testbench waits (with a 2-second simulation-time timeout) for `sample_buffer_fill_o` to return to zero before ending the run, so the full elastic-buffer drain behavior is captured.
- **VCD waveform tracing:** full signal trace to `trace.vcd` by default (`--no-vcd` disables it; `--vcd-max-mb` caps trace file growth to avoid filling the disk on long runs).
- **Diagnostics dump and pass/fail verdict:** at the end of every run, the testbench prints all of the top-level diagnostic counters (Ethernet frame/CRC-error counts, UDP packet/drop counts, command errors, CDC/assembler/RAM overflow/underflow counts, DAC underrun count and rate, and a computed underrun ratio) and a final `OK` / `AUFFÄLLIGKEITEN SIEHE OBEN` (anomalies, see above) verdict based on zero unexpected overflow/underflow events, an empty buffer at end-of-run, a valid DAC rate, and an underrun ratio below 1%.

### Command-line options

```
-i, --input <file>      Input file with samples (default: input_samples.bin)
-r, --rate  <MSps>      Value for the "rate" command sent on port 5000 (default: 10)
-w, --width <8|16>      Value for the "width" command sent on port 5000 (default: 16)
    --burst              Send the input file at RMII line rate instead of paced
    --pace-rate <MSps>   Use a send pacing rate different from --rate
    --headroom-ms <ms>   Constant lead time (builds up a standing buffer reserve)
    --gap-ms <ms>        Insert a simulated Ethernet outage of this duration
    --gap-at-ms <ms>     Time of the outage on the nominal timeline (default: stream midpoint)
    --no-vcd              Disable VCD tracing entirely
    --vcd-max-mb <N>      Auto-stop tracing once trace.vcd reaches this size (0 = unlimited, default 500)
-h, --help                Show usage
```

---

## Test cases

Simple test orchestration lives in the `Makefile`, driven by a `RUN_TEST` helper macro that runs the simulator against a given input file and compares `output_samples.bin` byte-for-byte against the original input (`cmp`). Test signal files are expected under `./testsignals/` (`synth_mw_5MS16Bit.hf`, `synth_mw_5MS8Bit.hf`, `synth_mw_10MS16Bit.hf`, `synth_mw_10MS8Bit.hf`, `testsignal_with_IBS_16Bit_1250ks.iq`).

| Target | Purpose | Expected result |
|---|---|---|
| `make test-rate-match` | Five sub-cases where the source pacing rate exactly matches the configured DAC rate: 5 MSa/s @16-bit, 5 MSa/s @8-bit, 10 MSa/s @16-bit (deliberately faster than the RMII link can sustain — exercises bandwidth-limited behavior), 10 MSa/s @8-bit, and a 1.25 MSa/s I/Q-interleaved 16-bit case. | Output byte-identical to input in every case (normal operating condition). |
| `make test-gap-absorbed` | Injects a 15 ms simulated Ethernet outage against 20 ms of configured headroom. | The outage must be fully absorbed by the elastic buffer — **no additional underruns** expected; output still byte-identical to input. |
| `make test-gap-exceeds-headroom` | Injects a 150 ms outage against only 20 ms of headroom (130 ms deficit). | Underruns **are** expected for the uncovered gap portion — this is still considered a **passing** test, because byte-identity of the output stream is independent of timing (see note below); it validates that the buffer degrades gracefully rather than corrupting data. |
| `make test-burst-overflow` | Re-enables the old line-rate burst-send behavior (`--burst`) to deliberately overwhelm the buffer. | No `cmp` comparison is meaningful here (samples are genuinely lost to overflow by design); this target instead exercises and visually/diagnostically confirms the overflow protection itself. |
| `make test` | Runs `test-rate-match`, `test-gap-absorbed`, and `test-gap-exceeds-headroom` in sequence, aborting on the first failure (standard `make` semantics). | All byte-identity ("real") test cases pass. |

> **Why byte-identity holds even across gaps:** the testbench's pass criterion for the timing-sensitive tests is that the *sequence of samples* ultimately delivered to the DAC — not necessarily their exact timing — matches the input exactly, because the elastic buffer neither reorders nor corrupts samples; it can only delay or (under genuine overflow) drop them. A gap that fits within the configured headroom therefore still produces a byte-identical output stream, just delayed internally; a gap that exceeds the headroom produces underrun-padding at the DAC level (repeated last-sample holds) but does not corrupt the sample identity/order once the buffer catches back up, which is why the comparison still passes even in the "gap exceeds headroom" case, while the diagnostic counters correctly reflect the underrun.

Individual test cases can also be invoked standalone, e.g.:

```
make test-gap-absorbed
```

---

## Building and running the simulation

Requirements: [Verilator](https://www.veripool.org/verilator/) and a C++ toolchain.

```bash
# Build and run the default simulation once (input_samples.bin required)
make

# Run the full automated test suite (byte-identity checks)
make test

# Run an individual scenario
make test-rate-match
make test-gap-absorbed
make test-gap-exceeds-headroom
make test-burst-overflow

# Run the simulator binary directly with custom options
./Vrmii_udp_top -i testsignals/synth_mw_5MS16Bit.hf -r 5 -w 16 \
    --headroom-ms 20 --gap-ms 15 --no-vcd
```

Build artifacts (Verilator's `obj_dir/`, the compiled `Vrmii_udp_top` binary, `waveform.vcd`) can be removed with `make clean`.

---

## Repository layout

```
.
├── Makefile               # Verilator build + automated test targets
├── sim_main.cpp            # C++ testbench (protocol generation, RMII bus model, pacing/gap injection, diagnostics)
├── rmii_udp_top.v          # Top-level integration module
├── rmii_phy_rx.v           # RMII pin-level deserializer
├── cdc_fifo_async.v        # Async clock-domain-crossing FIFO
├── eth_frame_rx.v          # Ethernet II frame parser
├── crc32_eth.v              # Combinational CRC-32 (Ethernet/zlib) helper
├── ipv4_udp_rx.v            # IPv4/UDP parser
├── port_router.v            # UDP-port-based channel demultiplexer
├── cmd_parser.v             # ASCII "rate"/"width" command parser
├── sample_assembler.v       # 8/16-bit sample reassembly + small FIFO
├── ext_ram_fifo.v           # Large elastic buffer over an external RAM interface
├── generic_sync_ram.v       # Reference/default synchronous RAM (on-chip BRAM)
├── universal_dac.v          # DDS/NCO-based absolute-rate DAC driver
└── testsignals/             # sample .hf/.iq test signal files used by the Makefile targets
```

---

## Porting to a real FPGA

- Target family: designed with small/mid-range FPGAs such as Intel/Altera Cyclone II/IV/10 in mind, but the RTL is plain, portable Verilog-2001 with no vendor primitives, so it should map to any FPGA toolchain.
- `ref_clk` (RMII `REF_CLK`, 50 MHz) can either come directly from the external PHY or be generated by an on-FPGA PLL and fed to the PHY — check your specific PHY device for which mode it supports.
- Both `ref_rst_n` and `sys_rst_n` are expected to already be debounced and synchronized to their respective clock domains by external/upstream reset logic before reaching this design.
- `SYS_CLK_HZ` **must** match the actual `sys_clk` frequency supplied to the FPGA, or the DAC output rate computed by `universal_dac.v` will be wrong.
- For real 10–20 ms+ buffer depths at high sample rates, set `USE_INTERNAL_REF_RAM = 0` and connect a controller/adapter for real external SRAM/SDRAM/PSRAM to the exposed `ext_ram_*` ports, implementing the same simple one-access-per-cycle, 1-cycle-read-latency protocol that `ext_ram_fifo.v` expects (`generic_sync_ram.v` on-chip BRAM **is only a bring-up/simulation-friendly default** and will be too small on most real FPGAs at the target buffer sizes).
- Real measured example — Sipeed Tang Primer 20K (Gowin GW2A-18): with USE_INTERNAL_REF_RAM = 1 (the default generic_sync_ram.v reference RAM sized for the full elastic buffer), the design consumes all available on-chip BSRAM and around 19k LUTs — i.e. essentially the entire LUT budget of a "20K"-class device — because at that buffer depth the synthesis tool can no longer cleanly map the requested RAM shape onto BSRAM primitives alone and falls back to a large amount of LUT/register-based memory logic. Switching to USE_INTERNAL_REF_RAM = 0 and driving the same buffer depth through an external RAM controller instead drops total project usage to roughly 1.7–1.8k LUTs — over a 10x reduction — since the buffer storage itself moves off-chip entirely and the FPGA only needs to implement the (comparatively tiny) ext_ram_fifo.v arbitration logic plus the external memory controller/adapter.

---

## Compatibility with smiSDR's DUC gateware

Because rmiiSDR's job ends at delivering a clean, elastically-buffered, precisely-timed 16-bit sample stream to a parallel bus (`dac_data_o` / `dac_clk_o` / `dac_data_valid_o`), it is **transport-transparent** to whatever consumes that bus downstream. It is specifically designed to be a drop-in Ethernet/RMII transport layer in front of the FPGA-side **Digital Up-Conversion (DUC) gateware** from the `smiSDR` project: [`radiolab81/smiSDR` → `gateware/`](https://github.com/radiolab81/smisdr/tree/main/gateware). That gateware is itself designed as a *generalized* Verilog core (tested on Cyclone IV/10, MAX 1000, several Lattice and Gowin/Tang Nano/Tang Primer boards) that performs hardware NCO-based DUC on transmit, replacing a purely software-driven mixer with dedicated FPGA hardware — the same architecture direction documented in [Elektor, *"Bridging the Gap Part II: Scaling Low-Cost SDRs via FPGA Gateware"*](https://www.elektormagazine.com/labs/bridging-the-gap-part-ii-scaling-low-cost-sdrs-via-fpga-gatewar).

#### DUC-TX on 49m Shortwave Band (SW) from I/Q @250ksps with In-band signaling (Project COHIRADIA, see https://www.cohiradia.org/en/)
![cohi49m1](https://github.com/radiolab81/smisdr/blob/main/gateware/www/cohi_spec_49m.png)

```console
Frequency	SNR	Country	Programme	TX Site
6005.0 kHz 	- 	SVK 	Radio Slovakia 	Kall-Krekel
6030.0 kHz 	- 	USA 	Radio Marti 	Greenville
6055.0 kHz 	- 	AUT 	Radio Austria (from 12:00: 6070: SM Radio Dessau) 	Moosbrunn
6070.0 kHz 	- 	D 	Channel 292la:de,en,nl,it 	Rohrbach/Waal 93
6085.0 kHz 	- 	D 	various 	Kall/Auf der Heide
6115.0 kHz 	- 	D 	Radio SE-TA 2 	Gera; HFCC: Hartenstein
6130.0 kHz 	- 	HOL 	Radio Europa 	Alpen aan den Rijn
6150.0 kHz 	- 	D 	Europa 24IGHF-Interessengemeinschaft Hochfrequenztechnik e.V. 	Datteln;
6160.0 kHz 	- 	D 	Shortwave Goldcarries Shortwave Radio and other programmes 	Winsen an der Aller
```

### In-band signaling protocol (smiBus / PARLIO 16-bit words)

The smiSDR gateware multiplexes baseband I/Q data and control commands onto the *same* 16-bit parallel word stream ("smiBus" / ESP32 PARLIO), using the two MSBs of every word as a type tag — no separate control bus is required:

| Word type | Bit 15 | Bit 14 | Bits [13:8] | Bits [7:0] |
|---|:---:|:---:|---|---|
| I-Sample | `0` | `0` | 14-bit I-data `[13:0]` (spans into bits 13:0) | |
| Q-Sample | `0` | `1` | 14-bit Q-data `[13:0]` (spans into bits 13:0) | |
| Command Init | `1` | `0` | `111111` (sync/reset index) | 8-bit ASCII command (`R` = rate, `S` = frequency shift) |
| Param Chunk | `1` | `0` | 6-bit byte counter (0, 1, …) | 8-bit parameter data byte |
| Command End | `1` | `1` | ignored / 0 | ASCII `E` |

A typical retune sequence looks like: normal I/Q streaming → `Command Init` (`'S'`, index 63) → one or more `Param Chunk` words carrying the new frequency-shift value byte-by-byte with an explicit running index (so a lost/misordered byte can't silently corrupt the parameter register) → `Command End` (`'E'`) → streaming resumes. The receiving FPGA logic latches the I-sample and combines it with the following Q-sample on the next clock edge to keep I/Q phase alignment exact.

### Why this works transparently over rmiiSDR

rmiiSDR's sample channel (UDP port 1234) is a **byte-transparent pipe**: `sample_assembler.v` only reassembles raw bytes into 8-bit or 16-bit little-endian words based on the configured `width` — it never inspects or interprets bit 15/14 or any other bit of the word. Whatever 16-bit values a `smiSDR`-aware sender places on that channel (plain I/Q samples, `Command Init`/`Param Chunk`/`Command End` words, or any mix thereof) pass through the entire RMII → Ethernet → IPv4/UDP → elastic-buffer (`ext_ram_fifo.v`) → DAC-bus pipeline **unmodified and strictly in order**. Since the buffer only ever delays or (under genuine overflow) drops whole samples — it never reorders or splits them — the 16-bit word boundaries required for correct in-band-signaling parsing on the FPGA side are always preserved.

### Practical tooling: `gr-smisdr` (GNU Radio OOT module)

Producing and validating this exact word stream by hand is tedious, which is why the `smiSDR` project also ships [`gateware/gr-smisdr`](https://github.com/radiolab81/smisdr/tree/main/gateware/gr-smisdr), a GNU Radio 3.10 out-of-tree module with two blocks:

- **`smisdr.encoder`** — takes a normal complex I/Q stream plus a configured/live-triggerable sample rate and NCO shift, and emits the raw 16-bit protocol word stream (I/Q pairs interleaved with in-band `'R'`/`'S'`/`'E'` command sequences), clipped and scaled to the protocol's native 14-bit sample resolution.
- **`smisdr.decoder`** — the inverse: parses a raw 16-bit protocol word stream back into a normalized complex I/Q output, and republishes every decoded `'R'`/`'S'` command as a message-port event (useful for confirming live reconfiguration end-to-end, e.g. in a GUI).

![gnuradiooot](https://github.com/radiolab81/smisdr/blob/main/gateware/gr-smisdr/www/loopback_grc.png)

Because both blocks operate on a plain GNU Radio `short` (16-bit) stream — exactly the wire format `sample_assembler.v` expects when `width` is set to 16 — `smisdr.encoder`'s output can be pointed straight at a **UDP Sink** targeting rmiiSDR's sample port (1234) instead of at a File Sink or a smiBus/PARLIO-attached microcontroller, with no protocol conversion required on either side. On the receive/verification side, a `smisdr.decoder` fed from a UDP Source on the same port reconstructs the original I/Q stream for inspection (spectrum/waterfall, or the decoded `'R'`/`'S'` command values) — a convenient way to sanity-check a live rmiiSDR link against real in-band-signaling traffic without needing the actual `smiSDR` DUC/DDC FPGA hardware on the receiving end at all. This is functionally the same role played by `testsignals/testsignal_with_IBS_16Bit_1250ks.iq` in the testbench (see below) — a pre-recorded, `gr-smisdr`-compatible protocol word stream — except `gr-smisdr` additionally allows generating and decoding that stream live from an arbitrary GNU Radio flowgraph rather than a fixed test file.

This is already exercised concretely in the testbench: the `test-rate-match` target includes a dedicated case using `testsignals/testsignal_with_IBS_16Bit_1250ks.iq` (1.25 MSa/s, 16-bit, I/Q-interleaved, **including in-band signaling command words**) run at `-r 2.5 -w 16`, and — like every other `test-rate-match` sub-case — the captured DAC output is verified **byte-identical** to the input file. This confirms end-to-end that in-band `Command Init`/`Param Chunk`/`Command End` sequences survive the full rmiiSDR transport path without reordering, splitting, or corruption, making rmiiSDR directly usable as the Ethernet-side front end for a `smiSDR`-style hardware DUC/DDC chain within the same FPGA fabric — the sender (e.g. a `smi_tcp_streaming_dac.c`-compatible source) simply targets UDP port 1234 with the width set to 16-bit, exactly as it would drive the smiBus/PARLIO bus directly.

> Note: the DUC/DDC gateware itself is a separate project/repository and is not bundled here; this section documents *transport compatibility*, not an included integration. rmiiSDR does not interpret, generate, or validate the in-band command words (`R`/`S`/`E` etc.) — it only guarantees ordered, word-exact, byte-exact delivery of whatever 16-bit stream the sender constructs.

---

## Known limitations / simplifications

These are documented, deliberate simplifications rather than bugs:

- **No IP/UDP checksum validation.** The IPv4 header checksum and the UDP checksum are not verified; UDP checksum is optional per RFC 768 and typical GNU Radio UDP sinks send `0x0000` anyway.
- **No IP fragmentation reassembly.** Fragmented IPv4 packets are dropped rather than reassembled, since expected traffic sources send appropriately-sized unfragmented datagrams.
- **Ethernet FCS is diagnostic-only.** A CRC mismatch increments `eth_crc_error_count_o` but does **not** drop the frame — a bug in the residue constant would otherwise be able to silently stall the entire data path.
- **RMII receive-only.** There is currently no transmit path (no TX MAC/PHY logic) — the design is intended purely as a receiver/bridge into the FPGA-side SDR chain.
- **One command per UDP datagram.** `cmd_parser.v` assumes exactly one ASCII command per datagram sent to the command port.
- **Single-port external RAM assumption.** `ext_ram_fifo.v` assumes a RAM that supports either a read or a write per cycle (not both simultaneously) with a fixed 1-cycle read latency and no burst protocol — a genuine SDRAM with refresh/bursts needs an adapter in front of it that exposes exactly this simplified interface.

---

## Roadmap ideas

- Optional IPv4/UDP checksum validation for stricter deployments.
- IP fragmentation reassembly (if a target source can't guarantee unfragmented datagrams).
- A transmit-side RMII path for a bidirectional (RX + TX) bridge.
- Native driver/adapter modules for common external SRAM/SDRAM/PSRAM parts to complement `generic_sync_ram.v`.
- Multi-channel sample support (multiple concurrent sample ports/streams).

---

## Credits

rmiiSDR builds on the design philosophy of radiolab81's `smiSDR` and `parlioSDR` projects, reimplementing the SDR bridge concept as a self-contained, FPGA-only design with no embedded processor in the data path.
