// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// GENERATED FILE — DO NOT EDIT.
// Produced by generator/sxrvgen (python -m sxrvgen emit) from generator/config/baseline.json.
// Design point 'SX-RV baseline', fingerprint ec52d469db516817.
//
//   node 16/14nm, 4 cores x 8 lanes, VLEN 16384 (256 x 64-bit elements)
//   1.41 GHz derated, 89.6 mm², 59.3 W, 90.1 GF peak
//
// Change the design point, not this file: `make generator` rewrites it and
// `make check` fails when the checked-in copy is stale.

`ifndef SXRV_CONFIG_SVH
`define SXRV_CONFIG_SVH

`define SXRV_CFG_XLEN               64       // scalar width
`define SXRV_CFG_CORES              4        // SX-RV vector cores on the die
`define SXRV_CFG_LANES              8        // lanes per core
`define SXRV_CFG_VLEN_BITS          16384    // one architectural vector register
`define SXRV_CFG_VRF_REG_BITS       2048     // bits per architectural vector register, per lane
`define SXRV_CFG_ELEN               64       // widest element the datapath carries (vsew)
`define SXRV_CFG_VL_ELEMS           256      // 64-bit elements per architectural vector register
`define SXRV_CFG_ELEMS_PER_LANE     32       // elements a lane holds at ELEN=64; one pass of the VFU
`define SXRV_CFG_FREQ_MHZ           1408     // derated target clock
`define SXRV_CFG_VIQ_DEPTH          16       // vector issue queue entries
`define SXRV_CFG_DISP_PORTS         2        // vector issue ports (1i-2p)
`define SXRV_CFG_SCALAR_ISSUE_WIDTH 1        // CVA6 stays single issue
`define SXRV_CFG_ARCH_VREGS         32       // architectural vector registers
`define SXRV_CFG_PHYS_VREGS         192      // physical vector registers (rename width)
`define SXRV_CFG_LLC_KB             16384    // shared last-level cache
`define SXRV_CFG_MEM_UNITS          4        // GDDR7-32000 channels/units
`define SXRV_CFG_ID_W               8        // CV-X-IF transaction id width
`define SXRV_CFG_DMA_TAGS           8        // async 2D DMA completion tags
`define SXRV_CFG_NUM_FU             8        // VFU, MXU, SFU, HBLSU, HOLSU, DMA, PERM, reserved
`define SXRV_CFG_TLB_ENTRIES        64       // shared L2 TLB entries (128 when the die allows)
`define SXRV_CFG_TLB_WAYS           4        // shared L2 TLB associativity
`define SXRV_CFG_PTW_PORTS          3        // page-table walker arbitration ports
`define SXRV_CFG_SFU_MODE           0        // SFU implementation: 0 = PWL (path B), 1 = micro-sequenced (path A)

`endif // SXRV_CONFIG_SVH
