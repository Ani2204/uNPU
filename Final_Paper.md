# Final Paper — uNPU: Micro Neural Processing Unit

## Abstract

uNPU is a parameterized, synthesizable neural-processing accelerator written in Verilog. It combines a 16×16 MAC tile array (256 processing elements) with an AXI-lite control plane, a DMA/BRAM streaming front-end, and a sparsity-aware loader supporting INT8/INT4/INT2/AUTO precision. The design demonstrates per-activation precision selection, dynamic PE scheduling, threshold-based pruning, and fused bias/scale/shift/ReLU post-processing — all verified by Icarus Verilog simulation.

## 1. Introduction

Modern neural inference requires high multiply-accumulate (MAC) throughput with flexible precision and sparsity handling. uNPU targets edge inference workloads by providing:

- A 256-PE MAC array organized as four 8×8 tiles.
- Mixed-precision support (INT8, INT4, INT2, AUTO) with optional high-nibble packing.
- Sparsity pruning via a threshold comparator in the loader.
- Dynamic scheduling of elements to free PEs.
- An AXI-lite CSR interface for CPU configuration and performance monitoring.

## 2. Architecture

### 2.1 Top level (`top_phase3.v`)

Integrates all sub-modules:

```
AXI Master ───▶ axi_csr_if ───▶ dma_bram ───▶ byte_fifo ───▶ batch_buffer ───▶ loader ───▶ mac_array
                                                ▲                                                │
                                                │                                                ▼
                                            CPU preload                                        perf_done
```

- `axi_csr_if`: register bank + BRAM preload bridge + perf counter interface.
- `dma_bram`: on-chip BRAM + DMA engine (byte/nibble streams A and B).
- `byte_fifo` (×2): decouples DMA from batch buffers.
- `batch_buffer` (×2): packs bytes into flat INT8/INT4 vectors.
- `loader`: threshold pruning + dynamic/static PE mapping + gating.
- `mac_array`: 4× 8×8 tiles + reduction tree + fuse/bias/scale/shift/ReLU.

### 2.2 Processing element & precision

Each PE computes `A × B` and contributes to a 64-bit tile sum via a reduction tree. Precision modes:

| mode_sel | Behavior |
|----------|----------|
| 00 | INT8: 8×8 → 16-bit product (DSP) |
| 01 | INT4: 4×4 low nibble (LUT); optional high nibble when `slice_en` and stats allow |
| 10 | INT2: 2×2 → 4-bit product (LUT) |
| 11 | AUTO: INT8 when MSBs present, else INT4 path |

Per-PE `msb_count` tracks activation magnitude to decide INT8 vs INT4 at runtime (AUTO mode).

### 2.3 Loader & sparsity

The loader unpacks flat A/B vectors, compares `|A|`, `|B|` against `threshold`, and:
- Prunes elements below threshold (`pending_mask` cleared).
- Maps surviving elements to PEs: static (direct `elem_idx → PE`) or dynamic (round-robin search for `!pe_busy`).
- Asserts `loader_gate_en` one cycle after data is valid.

### 2.4 Post-processing (mac_array)

```
tile_sum → fuse (acc += total_sum if fuse_en) → +bias → *scale → >>>shift → saturate → ReLU → result
```

All in 64-bit intermediate, saturating to signed 32-bit output.

## 3. Module reference

| File | Module | Purpose |
|------|--------|---------|
| `axi_csr_if.v` | `axi_csr_if` | AXI-lite CSR, BRAM preload, perf regs |
| `batch_buffer.v` | `batch_buffer` | Byte/nibble batching to flat vectors |
| `byte_fifo.v` | `byte_fifo` | Parameterized byte FIFO |
| `dma_bram.v` | `dma_bram` | BRAM + DMA engine (A/B streams) |
| `loader.v` | `loader` | Sparsity pruning + PE gating |
| `mac_array.v` | `mac_array` | 16×16 MAC array (4 tiles) + post-proc |
| `mac_tile_8x8.v` | `mac_tile_8x8` | 8×8 tile + reduction tree |
| `top_phase3.v` | `top_phase3` | Full SoC integration |
| `Testbench.v` | `tb_mac_array_mem` | MAC dot-product test (.mem files) |
| `tb_dma_loader_novelties.v` | `tb_dma_loader_novelties` | Full-chip novelty sweeps |

## 4. Register map

(See README.md for the full register map.)

## 5. Verification

### 5.1 Testbenches

- `tb_dma_loader_novelties.v` — full-chip, self-checking. Runs INT8 base, AUTO mixed-precision, INT4 base/packed, MSB gating, dynamic scheduler ON/OFF, and threshold sweeps.
- `Testbench.v` — MAC-only dot-product; reads `A_8bit.mem` / `B_8bit.mem`, logs CSVs.

### 5.2 Key results

| Test | Mode | Expected | Got | Status |
|------|------|----------|-----|--------|
| N1_INT8_BASE | INT8 | 3840 | 3840 | PASS |
| N1_AUTO_MIX | AUTO | 114 | 114 | PASS |
| N2_INT4_BASE | INT4 | 2816 | 2816 | PASS |
| N2_INT4_PACK | INT4+pack | 2944 | 2944 | PASS |

## 6. Synthesis notes

- All modules carry `(* keep_hierarchy = "yes", dont_touch = "yes" *)` for debug visibility.
- `mac_tile_8x8` uses `(* use_dsp = "yes" *)` on INT8 multipliers and `(* use_dsp = "no" *)` on INT4/INT2.
- BRAM uses `(* ram_style="distributed" *)`; change to block RAM for larger DEPTH.
- `mac_array` initial block errors if ROWS/COLS are not even; `mac_tile_8x8` errors if NUM_PES is not a power of two.

## 7. Limitations & future work

- No standalone AXI-master testbench for `top_phase3` system-level bring-up.
- `Testbench.v` hardcodes CSV output to `D:\project_1\...`; parameterize paths.
- `dma_bram` CPU-write-during-BUSY sets error flag but does not stall.
- Add formal verification (SymbiYosys) for the loader FSM and AXI handshake.

## 8. Conclusion

uNPU demonstrates a complete, tiny NPU datapath from register interface through MAC array, with mixed-precision and sparsity features, verified by simulation. The modular Verilog structure makes it a good baseline for further architecture exploration.
