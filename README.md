# uNPU — Micro Neural Processing Unit

A synthesizable, parameterized neural-processing accelerator written in Verilog. It implements a 16×16 MAC tile array (256 PEs) with INT8/INT4/INT2/AUTO precision, per-PE gating, dynamic scheduling, an AXI-lite CSR register interface, DMA/BRAM streaming, and a sparsity-aware loader with threshold pruning.

## Features

- **MAC array**: 16×16 tile of processing elements, four 8×8 sub-tiles with a reduction tree (64-bit accumulator).
- **Precision modes**: INT8, INT4, INT2, and AUTO (per-activation precision selection with optional high-nibble packing).
- **Sparsity pruning**: loader skips elements below a threshold; dynamic scheduler maps to free PEs.
- **AXI-lite CSR**: memory-mapped control/status registers (mode, bias, scale, shift, gates, DMA, perf counters).
- **DMA + BRAM**: byte/nibble DMA engine with preload interface, byte FIFOs, batch buffers.
- **Perf counters**: cycles, ops accumulated, active PE sum, last latency.

## Repository structure

```
uNPU/
├── README.md                 # this file
├── Final_Paper.md            # design report
├── Final Paper.docx          # original design report (binary)
├── axi_csr_if.v              # AXI-lite CSR + BRAM preload bridge
├── batch_buffer.v            # byte/nibble batching (INT8/INT4)
├── byte_fifo.v               # parameterized byte FIFO
├── dma_bram.v                # DMA engine + BRAM (INT8/INT4 streams)
├── loader.v                  # sparsity-aware loader w/ dynamic scheduling
├── mac_array.v               # top MAC array (4× 8×8 tiles)
├── mac_tile_8x8.v            # 8×8 MAC tile with reduction tree
├── top_phase3.v              # top-level integration (CSR + DMA + loader + MAC)
├── Testbench.v               # MAC-only dot-product testbench (loads .mem files)
└── tb_dma_loader_novelties.v # full-chip novelty testbench (INT8/INT4/AUTO sweeps)
└── .github/workflows/
    └── ci.yml                # Icarus Verilog CI
```

## Data flow

```
CPU writes CSR (AXI-lite)
     │
     ▼
┌─────────────┐      ┌──────────┐      ┌─────────────┐
│ axi_csr_if  │─────▶│ dma_bram │─────▶│ byte_fifo   │
│ (registers) │      │ (BRAM)   │      │ (×2: A,B)   │
└─────────────┘      └──────────┘      └──────┬──────┘
        │                                       │
        │ (flat A/B via batch_buffer)           ▼
        ▼                            ┌─────────────────┐
   ┌─────────────┐                  │ batch_buffer    │
   │   loader    │◀─────────────────│ (flat_out A,B)  │
   │ (prune/gate)│                  └────────┬────────┘
   └──────┬──────┘                           │
          │                                  ▼
          ▼                       ┌─────────────────┐
   ┌─────────────┐                │   mac_array     │
   │   MAC array │◀───────────────│ (4× 8×8 tiles)  │
   │ (result)    │                └────────┬────────┘
   └──────┬──────┘                         │
          │                                ▼
          ▼                       ┌──────────────┐
     perf_done ─────────────────▶│ axi_csr_if   │
                               │ (perf regs)  │
                               └──────────────┘
```

## Register map (AXI-lite, 12-bit address)

| Addr | Name | R/W | Description |
|------|------|-----|-------------|
| 0x000 | MODE_SEL | RW | 00=INT8, 01=INT4, 10=INT2, 11=AUTO |
| 0x004 | FUSE_EN | RW | 1 = accumulate across batches |
| 0x008 | ACT_SEL | RW | activation select |
| 0x00C | BIAS | RW | signed 32-bit bias |
| 0x010 | SCALE | RW | unsigned 4-bit scale multiplier |
| 0x014 | SHIFT | RW | arithmetic right shift |
| 0x020 | MAC_RESULT | RO | last MAC output (signed 32-bit) |
| 0x024 | GATE_EN | RW | global PE gate (CSR mode) |
| 0x02C | THRESHOLD | RW | sparsity pruning threshold |
| 0x030 | DYN_SCHED_EN | RW | 1 = dynamic scheduler |
| 0x034 | SLICE_EN | RW | INT4 high-nibble packing enable |
| 0x038 | MSB_STAT_THRES | RW | MSB-statistics gating threshold |
| 0x03C | RELU_EN | RW | 1 = clamp negatives to zero |
| 0x044 | PERF_CYCLES_LO | RO | perf cycles [31:0] |
| 0x048 | PERF_CYCLES_HI | RO | perf cycles [63:32] |
| 0x04C | PERF_OPS_LO | RO | ops accumulated [31:0] |
| 0x050 | PERF_OPS_HI | RO | ops accumulated [63:32] |
| 0x054 | PERF_ACTIVE_PE_SUM | RO | active PE sum |
| 0x058 | PERF_LAST_LATENCY | RO | last batch latency |
| 0x060 | DMA_CTRL | RW | [0]=start,[1]=clear,[2]=B-stream,[3]=INT4 |
| 0x064 | DMA_ADDR | RW | byte address |
| 0x068 | DMA_LEN | RW | length |
| 0x06C | DMA_STATUS | RO | [1]=busy,[0]=done,[31]=error |
| 0x070 | PERF_START | W | write bit0=1 to start perf counter |
| 0x080 | DATA_SEL | RW | 0=DMA/loader, 1=CSR flats |
| 0x100–0x1FF | A_FLAT[i] | RW | A matrix flat words (BRAM preload) |
| 0x200–0x2FF | B_FLAT[i] | RW | B matrix flat words (BRAM preload) |

## Building & simulation

Requires [Icarus Verilog](http://iverilog.icarus.com/) (`iverilog`, `vvp`).

### Run the novelty testbench (recommended)

Exercises INT8 base, AUTO mixed-precision, INT4 base/packed, MSB gating, dynamic scheduler ON/OFF, and threshold sweeps:

```bash
iverilog -o unpu_novelties tb_dma_loader_novelties.v loader.v mac_array.v mac_tile_8x8.v
vvp unpu_novelties
```

Expected results:
- `N1_INT8_BASE` → `3840` (256 × 5 × 3)
- `N1_AUTO_MIX` → `114` (−1 + 112 + 3)
- `N2_INT4_BASE` → `2816`
- `N2_INT4_PACK` → `2944`

### Run the MAC-only dot-product testbench

Reads `A_8bit.mem` and `B_8bit.mem`, logs `perf_mac_array.csv` and `perf_mac_array_timeline.csv`:

```bash
iverilog -o unpu_tb Testbench.v mac_array.v mac_tile_8x8.v
vvp unpu_tb
```

Note: `Testbench.v` writes CSVs to `D:\project_1\...` by default; edit `CSV_SUMMARY_PATH` / `CSV_TIMELINE_PATH` if needed.

### Top-level (`top_phase3`)

Connect an AXI-lite master to `top_phase3`. It wires `axi_csr_if → dma_bram → byte_fifo → batch_buffer → loader → mac_array`. No standalone testbench drives the AXI master yet; add one for full system-level bring-up.

## CI

GitHub Actions runs `iverilog` + `vvp` on `tb_dma_loader_novelties.v` on every push/PR (see `.github/workflows/ci.yml`).

## License

Not specified. Add a `LICENSE` file if you intend to open-source.
