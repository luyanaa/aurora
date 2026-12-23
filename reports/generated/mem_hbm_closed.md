# Ramu-mode DDR4-oracle sweep (layered memory L2)

Binary: `build/obj_core32mem/sim_core32mem`  
Oracle: Ramulator 2.0 DDR4-3200AA single channel, FRFCFS, closed/open row policy, ratio = oracle cycles per core cycle. Every cell is the full core32 bench (T28-T32, 67 checks); steady is cycles per block.

| policy | ratio | T30cle | T30ran | T31 | T32 | oracle avg_rd_lat | retries | errors |
|--------|-------|--------|--------|-----|-----|-------------------|---------|--------|
| hbmc-1ch | 1/1 | ? | ? | ? | ? | 0.00 | ? | -1 |
| hbmc-1ch | 2/1 | ? | ? | ? | ? | 0.00 | ? | -1 |
| hbmc-2ch | 1/1 | ? | ? | ? | ? | 0.00 | ? | -1 |
| hbmc-2ch | 2/1 | ? | ? | ? | ? | 0.00 | ? | -1 |
| hbmc-4ch | 1/1 | ? | ? | ? | ? | 0.00 | ? | -1 |
| hbmc-4ch | 2/1 | ? | ? | ? | ? | 0.00 | ? | -1 |
| hbmc-8ch | 1/1 | ? | ? | ? | ? | 0.00 | ? | -1 |
| hbmc-8ch | 2/1 | ? | ? | ? | ? | 0.00 | ? | -1 |

