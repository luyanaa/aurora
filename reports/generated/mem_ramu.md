# Ramu-mode DDR4-oracle sweep (layered memory L2)

Binary: `build/obj_core32mem/sim_core32mem`  
Oracle: Ramulator 2.0 DDR4-3200AA single channel, FRFCFS, closed/open row policy, ratio = oracle cycles per core cycle. Every cell is the full core32 bench (T28-T32, 67 checks); steady is cycles per block.

| policy | ratio | T30cle | T30ran | T31 | T32 | oracle avg_rd_lat | retries | errors |
|--------|-------|--------|--------|-----|-----|-------------------|---------|--------|
| closed-row | 1/1 | 491 | 495 | 234 | 305 | 97.29 | 0 | 0 |
| closed-row | 2/1 | 290 | 250 | 115 | 195 | 96.32 | 0 | 0 |
| closed-row | 4/1 | 145 | 171 | 88 | 103 | 85.24 | 0 | 0 |
| open-row | 1/1 | 335 | 341 | 210 | 203 | 49.56 | 0 | 0 |
| open-row | 2/1 | 191 | 198 | 99 | 150 | 48.87 | 0 | 0 |
| open-row | 4/1 | 130 | 122 | 79 | 99 | 46.50 | 0 | 0 |

