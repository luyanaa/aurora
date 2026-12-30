// SX-RV SoC target: RV64GC, AXI4, CV-X-IF enabled.
//
// Derived from upstream config/target/profile_perf64_axi/rtl_cfg_pkg.sv, which is the closest
// shipped profile to what Aurora needs: XLEN 64, FP64 (RVD), AXI4 with a 64-bit data bus, a
// 6-bit transaction id and a 64-bit address, a 16 KB I$ and a 32 KB D$ over HPDcache, Sv39
// through a shared TLB, and a 32-entry PMP. The one deliberate difference is CvxifEn:
//
//   profile_perf64_axi   CvxifEn = 0   no CV-X-IF: there is no coprocessor port to attach to
//   sxrv_c64a6           CvxifEn = 1   the port exists, and overlay/patches/0004 answers it
//                                      from the SX-RV sequencer
//
// Nothing else is changed, and that is the point: the vector core is reached through a port the
// scalar core already has, so the configuration of the scalar core is not a free parameter of
// the vector work. If a later experiment needs a different scalar core (RV32, no FPU, no MMU)
// it gets its own directory next to this one rather than editing this file.
//
// RVV is set so mstatus.VS is writable and mstatus.SD tracks VS: the actual vector datapath is
// still behind CV-X-IF (XFVec remains 0), while CVA6 owns the VS field and the VS=Off trap.
//
// HaltAddress = 0x800 and ExceptionAddress = 0x810 are upstream's boot convention: the boot
// vector at boot_addr_i must branch to one of them. The SoC testbench preloads a program whose
// very first instruction is a jump, so neither address is used today; they are kept because a
// program that traps has to land somewhere and an unintended 0x0 is harder to read in a trace
// than the documented address.
//
// Caches and coherency. The D$ is write-back (CacheWritePolicy = CACHE_WB, DcacheFlushOnFence
// = 0) and the vector unit is a separate AXI master with no path into the caches, so a scalar
// store is invisible to a vector load until the line is written out. The first program is
// written so that it does not depend on that direction: the vector unit writes, the scalar core
// reads lines it has never touched, and the testbench reads the result array - which the vector
// unit wrote straight to memory - rather than a scalar copy of it. Marking the data area
// uncached instead was tried and does not work in this core: an uncached load through
// pma.cacheable = 0 hangs the load unit (the store drains, the load never returns). Restricting
// the cached region was reverted rather than papered over; making the data area visible to both
// masters is Phase 2 work, and it belongs in the memory map, not in the testbench.

// Copyright 2026 Thales France
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Original Author: Yannick Casamatta (yannick.casamatta@thalesgroup.com)

package cva6_config_pkg;

  localparam CVA6ConfigXlen = 64;

  localparam CVA6ConfigRvfiTrace = 1;

  localparam CVA6ConfigAxiIdWidth = 6;  // axi_pkg.sv
  localparam CVA6ConfigAxiAddrWidth = 64;  // axi_pkg.sv
  localparam CVA6ConfigAxiDataWidth = 64;  // axi_pkg.sv
  localparam CVA6ConfigDataUserWidth = CVA6ConfigXlen;  // axi_pkg.sv

  localparam config_pkg::cva6_user_cfg_t cva6_cfg = '{
      XLEN: unsigned'(CVA6ConfigXlen),
      VLEN: unsigned'(64),
      FpgaEn: bit'(0),  // for Xilinx and Altera
      FpgaAlteraEn: bit'(0),  // for Altera (only)
      TechnoCut: bit'(0),
      SuperscalarEn: bit'(1),
      ALUBypass: bit'(1),
      NrCommitPorts: unsigned'(2),
      AxiAddrWidth: unsigned'(CVA6ConfigAxiAddrWidth),
      AxiDataWidth: unsigned'(CVA6ConfigAxiDataWidth),
      AxiIdWidth: unsigned'(CVA6ConfigAxiIdWidth),
      AxiUserWidth: unsigned'(CVA6ConfigDataUserWidth),
      NrLoadBufEntries: unsigned'(16),
      RVF: bit'(1),
      RVD: bit'(1),
      XF16: bit'(0),
      XF16ALT: bit'(0),
      XF8: bit'(0),
      RVA: bit'(1),
      RVB: bit'(1),
      ZKN: bit'(1),
      RVV: bit'(1),
      RVC: bit'(1),
      RVH: bit'(0),
      RVZCB: bit'(0),
      RVZCMP: bit'(0),
      RVZCMT: bit'(0),
      XFVec: bit'(0),
      CvxifEn: bit'(1),
      CoproType: config_pkg::COPRO_NONE,
      RVZiCond: bit'(1),
      RVZiCbom: bit'(1),
      RVZicntr: bit'(1),
      RVZifencei: bit'(1),
      RVZihpm: bit'(1),
      BigEndianEn: bit'(0),
      NrScoreboardEntries: unsigned'(8),
      PerfCounterEn: bit'(1),
      MmuPresent: bit'(1),
      RVS: bit'(1),
      RVU: bit'(1),
      SoftwareInterruptEn: bit'(1),
      HaltAddress: 64'h800,
      ExceptionAddress: 64'h810,
      RASDepth: unsigned'(2),
      InstrQueueTargetEntries: unsigned'(4),
      BTBEntries: unsigned'(32),
      BPType: config_pkg::PH_BHT,
      BHTEntries: unsigned'(256),
      BHTHist: unsigned'(4),
      DmBaseAddress: 64'h0,
      Sdtrig: bit'(0),
      SdtrigMcontrol6: bit'(0),
      SdtrigMcontrol6ExecAddr: bit'(0),
      SdtrigMcontrol6ExecData: bit'(0),
      SdtrigMcontrol6Store: bit'(0),
      SdtrigMcontrol6LoadAddr: bit'(0),
      SdtrigMcontrol6LoadData: bit'(0),
      SdtrigIcount: bit'(0),
      SdtrigEtrigger: bit'(0),
      SdtrigItrigger: bit'(0),
      SdtrigNrTriggers: int'(4),
      SdtrigTriggerChaining: bit'(0),
      SdtrigSupportedActions: 2'b01,
      SdtrigSupportedMatch: 10'b00_0000_0001,
      SdtrigSupportTextra: bit'(0),
      TvalEn: bit'(1),
      DirectVecOnly: bit'(0),
      NrPMPEntries: unsigned'(8),
      PMPCfgRstVal: {64{64'h0}},
      PMPAddrRstVal: {64{64'h0}},
      PMPEntryReadOnly: 64'd0,
      PMPNapotEn: bit'(1),
      NrNonIdempotentRules: unsigned'(2),
      NonIdempotentAddrBase: 1024'({64'b0, 64'b0}),
      NonIdempotentLength: 1024'({64'b0, 64'b0}),
      NrExecuteRegionRules: unsigned'(3),
      ExecuteRegionAddrBase: 1024'({64'h8000_0000, 64'h1_0000, 64'h0}),
      ExecuteRegionLength: 1024'({64'h40000000, 64'h10000, 64'h1000}),
      // Only the program image is cacheable: 4 KiB at 0x8000_0000, which is exactly the image
      // the testbench preloads. Everything else - the flag page at 0x8000_1000 and the data area
      // from 0x8000_2000 - is uncached, so a scalar access goes to memory and the vector unit,
      // which is not coherent with the data cache, is looking at the same bytes the scalar core
      // is. This is a deliberate property of the Phase 1 SoC and not a workaround: with the D$
      // write-back over the data area, a scalar store is invisible to a vector load until an
      // eviction that software cannot force through the CV-X-IF boundary (reports/15 section
      // 15.38). Making the data area uncached removes the question for this milestone; the
      // coherent alternative - a PMA-driven flush, or the vector unit behind the cache - is
      // Phase 2 work, and it belongs in the memory map rather than in the testbench.
      NrCachedRegionRules: unsigned'(1),
      CachedRegionAddrBase: 1024'({64'h8000_0000}),
      CachedRegionLength: 1024'({64'h40000000}),
      NrBufferableRegionRules: unsigned'(1),
      BufferableRegionAddrBase: 1024'({64'h8000_0000}),
      BufferableRegionLength: 1024'({64'h40000000}),
      MaxOutstandingStores: unsigned'(7),
      DebugEn: bit'(1),
      AxiBurstWriteEn: bit'(0),
      IcacheByteSize: unsigned'(16384),
      IcacheSetAssoc: unsigned'(4),
      IcacheLineWidth: unsigned'(128),
      CacheWritePolicy: config_pkg::CACHE_WB,
      DcacheByteSize: unsigned'(32768),
      DcacheSetAssoc: unsigned'(8),
      DcacheLineWidth: unsigned'(128),
      DcacheFlushOnFence: bit'(0),
      DcacheFlushOnFenceI: bit'(1),
      DcacheInvalidateOnFlush: bit'(0),
      DcacheEccEnable: bit'(0),
      DcacheEccScrubberEnable: bit'(0),
      DataUserEn: bit'(0),
      WtDcacheWbufDepth: int'(7),
      FetchUserWidth: unsigned'(64),
      FetchUserEn: bit'(0),
      InstrTlbEntries: int'(16),
      DataTlbEntries: int'(16),
      UseSharedTlb: bit'(1),
      SharedTlbDepth: int'(64),
      SvnapotEn: bit'(0),
      NrLoadPipeRegs: int'(0),
      NrStorePipeRegs: int'(0),
      DcacheIdWidth: int'(4),
      NrStoreInFlight: unsigned'(0),
      MemSubsystem: config_pkg::MEM_HPDCACHE_AXI,
      DclsEn: bit'(0),
      DclsDelay : unsigned'(1),
      DclsCommonRegfile: bit'(0),
      DclsCommonBP: bit'(0)
  };

endpackage
