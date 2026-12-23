# Ramu-mode oracle sweep (hbm-1ch,hbm-2ch,hbm-4ch,hbm-8ch), layered memory L2

Binary: `build/obj_core32mem/sim_core32mem`  
Oracle: Ramulator 2.0 HBM2_2Gbps, FRFCFS, open-row, per-config channel count, ratio = oracle cycles per core cycle. Every cell is the full core32 bench (T28-T32, 67 checks); steady is cycles per block.

| policy | ratio | T30cle | T30ran | T31 | T32 | oracle avg_rd_lat | retries | errors |
|--------|-------|--------|--------|-----|-----|-------------------|---------|--------|
| hbm-1ch | 1/1 | 186 | 187 | 94 | 125 | 20.50 | 0 | 0 |
| hbm-1ch | 2/1 | 115 | 117 | 65 | 87 | 18.87 | 0 | 0 |
| hbm-2ch | 1/1 | 179 | 183 | 91 | 121 | 21.88 | 0 | 0 |
| hbm-2ch | 2/1 | 111 | 116 | 63 | 84 | 19.82 | 0 | 0 |
| hbm-4ch | 1/1 | 151 | 155 | 85 | 105 | 14.75 | 0 | 0 |
| hbm-4ch | 2/1 | 90 | 101 | 61 | 77 | 12.42 | 0 | 0 |
| hbm-8ch | 1/1 | 125 | 136 | 85 | 101 | 12.30 | 0 | 0 |
| hbm-8ch | 2/1 | 89 | 101 | 61 | 77 | 12.24 | 0 | 0 |

