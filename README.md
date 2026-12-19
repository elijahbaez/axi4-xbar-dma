# AXI4-Lite Crossbar & Async Scatter-Gather DMA

RTL design and verification of a 2x2 AXI4-Lite crossbar, a dual-clock Gray-code AXI4-Stream FIFO, and a linked-list scatter-gather DMA engine, targeting simulation (Vivado `xsim` UVM 1.2), formal verification (SymbiYosys), and a Digilent Basys 3 (Artix-7 `xc7a35tcpg236-1`).

![Basys 3 running the HIL testbench](docs/images/basys3_hil.jpg)

## Architecture

Two clock domains generated on hardware from a single `MMCME2_BASE` (100 MHz input on `W5`):

- **100 MHz (`clk_axi`):** 2x2 AXI4-Lite crossbar, 16 KB/64 KB BRAM slave, SG DMA engine, and host controller.
- **66.67 MHz (`clk_axis`):** AXI4-Stream producer writing into the dual-clock FIFO.

```text
  Host / CPU (S0) ----+
                      |---> axi4_lite_xbar_2x2 ---> M0: bram_axi_slave (0x0000_0000..0x0000_FFFF)
  SG DMA Master (S1) -+                        |--> M1: axi_sg_dma CSR (0x4000_0000..0x4000_0FFF)
                                               +--> Internal DECERR (2'b11) responder

  66.67 MHz Stream ---> async_axis_fifo (depth 16, Gray pointers) ---> axi_sg_dma (100 MHz)
```

### RTL Modules (`rtl/`)

- **`axi4_lite_xbar_2x2.sv`:** Per-master AW/W/AR capture buffers so AW and W can arrive in any order without combinational `ready`/`valid` loops. Read and write channels use separate per-target FSMs (`M0`, `M1`, and `DECERR`), allowing a read on `M0` and write on `M1` to proceed in parallel. `arb_mode` selects round-robin (updates only when `B` or `R` completes) or fixed priority (`S1` over `S0`).
- **`async_axis_fifo.sv`:** Depth-16 distributed-RAM FIFO with 4-bit binary / 5-bit Gray-code pointers and `(* ASYNC_REG = "TRUE" *)` 2-FF synchronizers. Uses FWFT read timing gated so `m_axis_tvalid` cannot drop while stalled (`!m_axis_tready`).
- **`axi_sg_dma.sv`:** Fetches 16-byte linked-list descriptors (`next_desc`, `dst_addr`, `byte_len`, `ctrl_flags`) over AXI4-Lite, drains packets from the stream FIFO to BRAM, writes back `DONE`/`ERR` status bits, and raises `dma_irq`.
  - CSRs at `0x4000_0000`: `CTRL` (`0x00`), `STATUS` (`0x04`, W1C for `DONE`/`ERR`), `CUR_DESC_ADDR` (`0x08`), `WORDS_WRITTEN` (`0x0C`), `DESC_DONE_CNT` (`0x10`), `LAST_RESP` (`0x14`), `VERSION` (`0x18`).
- **`bram_axi_slave.sv`:** Byte-strobe AXI4-Lite block RAM slave (`MEM_WORDS = 16384` default in sim, `4096` / 16 KB on Basys 3) with configurable wait states.
- **`basys3_hil_top.sv`:** Self-driving hardware wrapper with a stream generator, host FSM looping 2-descriptor DMA chains and readback checks, synthesizable AXI4-Lite stability monitors on all four crossbar ports, 7-segment counters, and status LEDs.

## Verification

### 1. Assertions (`dv/sva/`)

Three reusable modules (`axi4_lite_sva.sv`, `async_fifo_sva.sv`, `xbar_arbiter_sva.sv`) support concurrent SVA in simulation and immediate assertions under `` `ifdef FORMAL `` for Yosys/SymbiYosys:

- `VALID`/payload stability (`AW`, `W`, `B`, `AR`, `R`), no-X checks when `VALID` is high, and low `VALID` during reset.
- Gray-code equivalence to binary, at most 1-bit transition per clock, no overflow/underflow, and `m_axis_tvalid` low when empty.
- Crossbar mutual exclusion, single-target exclusivity per master, address decode bounds, and `DECERR` response routing.

### 2. Formal Verification (`dv/formal/`)

Run in WSL2 using YosysHQ OSS CAD Suite (`yosys 0.72`, `sby v0.71`, `boolector 3.2.4`, `bitwuzla 0.9.1`). The async FIFO harness uses `multiclock on` with `$global_clock` and clock-hold bounds that allow `1:1`, `1:2`, `2:3` (66.67 / 100 MHz), `3:2`, and arbitrary phase shifts.

| Target | Task | Solver | Depth | Result | Time |
| :--- | :--- | :--- | :---: | :---: | :---: |
| `xbar_formal.sby` | `bmc` | boolector | 30 | PASS | 12s |
| `xbar_formal.sby` | `prove` | boolector | 12 | PASS (k-induction) | 7s |
| `xbar_formal.sby` | `cover` | boolector | 20 | PASS | 6s |
| `async_fifo_formal.sby` | `bmc` | bitwuzla | 22 | PASS | 21s |
| `async_fifo_formal.sby` | `prove` | bitwuzla | 12 | PASS (k-induction) | 1s |
| `async_fifo_formal.sby` | `cover` | bitwuzla | 40 | PASS | 2s |

![SymbiYosys formal verification run](docs/images/formal_summary.png)

*Crossbar cover trace (`xbar_formal_cover/engine_0/trace2.vcd`) showing simultaneous `M0` read and `M1` write grants (`rd_m0_grant = 01`, `wr_m1_grant = 01`):*

![GTKWave concurrent M0 read and M1 write trace](docs/images/gtkwave_xbar_concurrent.png)

Note on induction scope: crossbar bounded liveness (`<= 28` cycles in round-robin under 2-cycle max slave/ready wait) and FIFO memory-backed occupancy/data checks run in BMC from reset, while k-induction covers protocol stability, mutual exclusion, decode bounds, pointer encoding, and full/empty safety.

### 3. UVM 1.2 Simulation (`dv/uvm/`)

Built for Vivado 2026.2 `xsim` (`-L uvm`). `tb_uvm_top.sv` binds `axi4_lite_sva` to all four crossbar ports plus `xbar_arbiter_sva` and `async_fifo_sva`. A mode mux lets crossbar tests drive `S0`/`S1` directly against reactive slave responders, while DMA tests connect the real `axi_sg_dma`, `async_axis_fifo`, and `bram_axi_slave` (or `s0_agent` for mid-DMA `SLVERR` injection).

| Test | Seeds | Status | Scoreboard Matches | Cross Coverage (60 legal bins) |
| :--- | :---: | :---: | :---: | :---: |
| `axi_sanity_test` | 101, 202, 303 | PASS (3/3) | 12 each | 12/60 (20.00%) |
| `axi_contention_stress_test` | 101, 202, 303 | PASS (3/3) | 360 each | 36/60 (60.00%) |
| `axi_sg_dma_chain_test` | 101, 202, 303 | PASS (3/3) | 165 / 155 / 155 | 6/60 (10.00%) |
| `axi_error_injection_test` | 101, 202, 303 | PASS (3/3) | 459 / 461 / 460 | **60/60 (100.00%)** |

Zero `UVM_ERROR`, zero `UVM_FATAL`, zero SVA failures, and zero scoreboard mismatches across all 12 runs (`2,971` transactions checked, `75` async CDC DMA stream beats verified bit-for-bit, `388` `SLVERR` responses including mid-DMA injection, and `432` `DECERR` responses).

The cross-coverage group covers `{Master (S0, S1) x Target (M0, M1, DECERR) x Op (RD, WR) x Stall_Bucket (0, 1-3, 4-15 cycles) x Resp (OKAY, SLVERR, DECERR)}`, ignoring impossible combinations (`DECERR` target with `OKAY`/`SLVERR`, and `M0`/`M1` with `DECERR`). Vivado `xbar_cg.get_coverage()` reports `100.00%` on `axi_error_injection_test`.

![12-run UVM regression summary](docs/images/uvm_regression.png)

### Issues Found During Verification

1. **Shared `DECERR` assertion false positive (formal BMC):** When `S0` completed an `OKAY` read and `S1` completed a `DECERR` read on the same cycle, `xbar_arbiter_sva` flagged the shared `stat_decerr_rd` pulse against `S0`. Fixed the assertion to check that at least one completing master matches `2'b11`.
2. **Async FIFO `empty_next` under stall (formal k-induction):** `m_axis_tvalid` stability failed induction until `empty_next` was gated with `(empty_q || rd_en)`, ensuring a non-empty stalled read cannot transition back to empty without a handshake.
3. **1-cycle stall offset in UVM driver (coverage closure):** The first regression hit `43/60` (`71.67%`) on `axi_error_injection_test`, missing every `0`-stall bin because `axi_master_driver` waited for `BVALID`/`RVALID` before asserting `BREADY`/`RREADY`. Pre-asserting ready when `resp_ready_delay == 0` closed all 60/60 bins.

## FPGA Build & Hardware Results (Basys 3)

Synthesized and implemented in Vivado 2026.2 for `xc7a35tcpg236-1` (`build_vivado.tcl`, 0 errors, 0 DRC errors).

| Metric | Value |
| :--- | :--- |
| `clk_axi` (100.00 MHz) | `WNS = +1.845 ns`, `TNS = 0.000 ns` (0 / 2,455 failing) |
| `clk_axis` (66.67 MHz) | `WNS = +10.260 ns`, `TNS = 0.000 ns` (0 / 386 failing) |
| Pulse width | `WPWS = +3.000 ns`, `TPWS = 0.000 ns` (0 / 1,629 failing) |
| Slice LUTs | 1,171 / 20,800 (5.63%) — 1,147 logic, 24 distributed RAM |
| Slice Registers | 1,565 / 41,600 (3.76%) — 0 latches |
| Block RAM | 4 / 50 `RAMB36E1` (8.00%) |
| CDC report (`impl_cdc.rpt`) | 0 critical/unsafe paths (15 `CDC-3` info, 2 `CDC-6` Gray ptr warnings, 33 `CDC-15` FIFO LUTRAM warnings) |

![Vivado routed device floorplan](docs/images/vivado_floorplan.png)

### Switch & LED Map

- `SW[0]`: `0` = round-robin, `1` = fixed priority (`S1 > S0`)
- `SW[1]`: enable continuous 2-descriptor SG DMA chains over the async FIFO
- `SW[2]`: inject unmapped `0x8000_0000` reads (`DECERR`)
- `SW[3]`: host contention stress
- `SW[7:4]`: BRAM wait states (`0..15`)
- `SW[10:8]`: 7-segment display (`000` DMA words written, `001` `{S0, S1}` upper win counts, `010` descriptors done, `011` `DECERR` count, `100` payload match count)
- `LD0`: MMCM locked, `LD1`: `arb_mode`, `LD2`: `dma_busy`, `LD3`: `dma_irq`, `LD4`: `dma_err`, `LD5`: FIFO full, `LD6`: FIFO empty, `LD7`: sticky HW protocol violation (stays off), `LD8`: sticky payload mismatch (stays off), `LD9`: `DECERR` seen, `LD10`/`LD11`: 100 MHz / 66.67 MHz heartbeats, `LD13:12` / `LD15:14`: `M0` write/read grants

Hardware runs on the Basys 3 stayed clean across live DMA streaming, wait-state sweeps, arbitration mode toggles, and `DECERR` injection, with `LD7` and `LD8` remaining off.

## Reproducing

**Formal verification (WSL2 with OSS CAD Suite):**
```bash
bash scripts/run_formal.sh
```

**UVM 1.2 multi-seed regression (PowerShell, Vivado 2026.2):**
```powershell
.\scripts\run_xsim_uvm.ps1
```

**Basys 3 synthesis, implementation, reports, and bitstream:**
```powershell
C:\AMDDesignTools\2026.2\Vivado\bin\vivado.bat -mode batch -nojournal -source scripts/build_vivado.tcl
```

To flash the board, open Vivado Hardware Manager, connect to `xc7a35t_0`, and program `build/vivado_basys3/basys3_hil_top.bit`. To inspect timing, CDC, or the schematic in the GUI, open `build/vivado_basys3/post_route.dcp`.

## Repository Layout

```text
rtl/          AXI4-Lite/Stream interfaces, crossbar, async FIFO, BRAM slave, SG DMA, Basys 3 top
dv/sva/       Reusable protocol, FIFO, and arbiter assertion modules
dv/formal/    SymbiYosys formal wrappers and .sby configs
dv/uvm/       UVM 1.2 agents, virtual sequencer, sequences, scoreboard, coverage, top TB
constraints/  Basys 3 pinout and CDC timing constraints
scripts/      Formal, xsim UVM regression, and Vivado build scripts
docs/images/  Board photos and tool screenshots
```
