# SPM-mode banked scratchpad sweep, layered memory

Binary: `build/obj_core32mem/sim_core32mem`  
SPM: banks interleaved at 64B windows, width in bits, occupancy 512/width cycles per window, fixed access latency in core cycles. Every cell is the full core32 bench (T28-T32, 67 checks); steady is cycles per block. The b1w128l2/b*w64l2 cells are the bank-count x width interaction corners.

| cell | banks | width | lat | T30cle | T30ran | T31 | T32 | send-stalls | errors |
|------|-------|-------|-----|--------|--------|-----|-----|-------------|--------|
| b1w512l2 | 1 | 512 | 2 | 71 | 80 | 49 | 65 | 0 | 0 |
| b2w512l2 | 2 | 512 | 2 | 71 | 80 | 49 | 65 | 0 | 0 |
| b4w512l2 | 4 | 512 | 2 | 71 | 80 | 49 | 65 | 0 | 0 |
| b8w512l2 | 8 | 512 | 2 | 71 | 80 | 49 | 65 | 0 | 0 |
| b4w512l8 | 4 | 512 | 8 | 107 | 120 | 73 | 89 | 0 | 0 |
| b4w512l16 | 4 | 512 | 16 | 155 | 174 | 105 | 121 | 0 | 0 |
| b1w128l2 | 1 | 128 | 2 | 89 | 101 | 61 | 77 | 0 | 0 |
| b4w128l2 | 4 | 128 | 2 | 89 | 101 | 61 | 77 | 0 | 0 |
| b8w128l2 | 8 | 128 | 2 | 89 | 101 | 61 | 77 | 0 | 0 |
| b1w64l2 | 1 | 64 | 2 | 113 | 131 | 77 | 93 | 0 | 0 |
| b2w64l2 | 2 | 64 | 2 | 113 | 131 | 77 | 93 | 0 | 0 |
| b4w64l2 | 4 | 64 | 2 | 113 | 131 | 77 | 93 | 0 | 0 |
| b8w64l2 | 8 | 64 | 2 | 113 | 131 | 77 | 93 | 0 | 0 |

