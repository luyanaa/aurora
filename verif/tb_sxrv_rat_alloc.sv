// Focused verification for the parallel RAT allocator and free-list updates.
`timescale 1ns/1ps
module tb_sxrv_rat_alloc;
  import sxrv_pkg::*;
  localparam int unsigned ARCH = 32;
  localparam int unsigned PHYS = 64;
  localparam int unsigned PW   = $clog2(PHYS);

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;

  logic flush_i;
  logic alloc_valid_i;
  logic [3:0] alloc_nregs_i;
  pr_group_t alloc_g_o;
  logic alloc_ok_o;
  logic remap_valid_i;
  logic [3:0] remap_nregs_i;
  logic [AR_BITS-1:0] remap_arch_i;
  pr_group_t remap_g_i;
  logic commit_valid_i;
  logic [3:0] commit_nregs_i;
  logic [AR_BITS-1:0] commit_arch_i;
  pr_group_t commit_g_i;
  logic free_valid_i;
  logic [3:0] free_nregs_i;
  pr_group_t free_g_i;
  logic rollback_valid_i;
  logic [3:0] rollback_nregs_i;
  logic [AR_BITS-1:0] rollback_arch_i;
  pr_group_t rollback_g_i;
  logic [AR_BITS-1:0] lookup_base_i [3];
  pr_group_t lookup_g_o [3];
  logic [PR_BITS-1:0] lookup_mask_pr_o;
  logic [PHYS-1:0] arch_bm_o;
  logic [7:0] free_count_o;

  sxrv_rat #(.ARCH(ARCH), .PHYS(PHYS), .AR_BITS(AR_BITS), .PR_BITS(PR_BITS)) dut (
      .clk_i(clk), .rst_ni(rst_n), .flush_i,
      .alloc_valid_i, .alloc_nregs_i, .alloc_g_o, .alloc_ok_o,
      .remap_valid_i, .remap_nregs_i, .remap_arch_i, .remap_g_i,
      .commit_valid_i, .commit_nregs_i, .commit_arch_i, .commit_g_i,
      .free_valid_i, .free_nregs_i, .free_g_i,
      .rollback_valid_i, .rollback_nregs_i, .rollback_arch_i, .rollback_g_i,
      .lookup_base_i, .lookup_g_o, .lookup_mask_pr_o,
      .arch_bm_o, .free_count_o
  );

  logic [PHYS-1:0] model_free;
  logic [ARCH-1:0][PR_BITS-1:0] model_arch;
  int unsigned checks = 0, errors = 0;

  task automatic check_alloc(input int n);
    int unsigned cnt, p, got;
    begin
      cnt = 0;
      if ((n < 1) || (n > 8)) begin
        if (alloc_ok_o !== 1'b0) begin
          $display("FAIL alloc_ok for n=%0d", n);
          errors++;
        end
      end else begin
        for (p = 0; p < PHYS; p++)
          if (model_free[p]) cnt++;
        if (alloc_ok_o !== (cnt >= n)) begin
          $display("FAIL alloc_ok n=%0d free=%0d ok=%0b", n, cnt, alloc_ok_o);
          errors++;
        end
        if (cnt >= n) begin
          int unsigned k;
          k = 0;
          for (p = 0; p < PHYS; p++) begin
            if (model_free[p] && (k < n)) begin
              got = alloc_g_o.r[k];
              if (got != p) begin
                $display("FAIL n=%0d member=%0d got=%0d want=%0d free=%h", n, k, got, p, model_free);
                errors++;
              end
              k++;
            end
          end
          if (alloc_g_o.n != n[3:0]) begin
            $display("FAIL alloc_g_o.n n=%0d got=%0d", n, alloc_g_o.n);
            errors++;
          end
        end
      end
      checks++;
    end
  endtask

  task automatic chk_status;
    begin
      int unsigned cnt;
      logic [PHYS-1:0] abm;
      cnt = 0;
      for (int p = 0; p < PHYS; p++) cnt += model_free[p];
      abm = '0;
      for (int a = 0; a < ARCH; a++) abm[model_arch[a]] = 1'b1;
      if (free_count_o !== 8'(cnt)) begin
        $display("FAIL free_count got=%0d want=%0d", free_count_o, cnt);
        errors++;
      end
      if (arch_bm_o !== abm) begin
        $display("FAIL arch_bm got=%h want=%h", arch_bm_o, abm);
        errors++;
      end
      checks++;
    end
  endtask

  task automatic do_alloc(input int n, input bit consume);
    int unsigned k, p;
    begin
      @(negedge clk);
      alloc_nregs_i  = n[3:0];
      alloc_valid_i  = consume;
      #1;
      check_alloc(n);
      if (consume && alloc_ok_o && (n >= 1) && (n <= 8)) begin
        for (k = 0; k < n; k++) model_free[alloc_g_o.r[k]] = 1'b0;
      end
      @(posedge clk);
      #1;
      chk_status();
    end
  endtask

  task automatic do_free(input int n, input pr_group_t g);
    begin
      @(negedge clk);
      alloc_valid_i = 1'b0;
      free_valid_i  = 1'b1;
      free_nregs_i  = n[3:0];
      free_g_i      = g;
      for (int k = 0; k < n; k++) model_free[g.r[k]] = 1'b1;
      @(posedge clk);
      #1;
      free_valid_i = 1'b0;
      chk_status();
    end
  endtask

  task automatic do_flush;
    begin
      @(negedge clk);
      alloc_valid_i = 1'b0;
      flush_i = 1'b1;
      model_free = '1;
      for (int a = 0; a < ARCH; a++) model_free[model_arch[a]] = 1'b0;
      @(posedge clk);
      #1;
      flush_i = 1'b0;
      chk_status();
    end
  endtask

  function automatic pr_group_t mk_grp(input logic [2:0] start);
    pr_group_t g;
    begin
      g = '0;
      g.n = 4'd1;
      g.r[0] = PR_BITS'(start);
      return g;
    end
  endfunction

  initial begin
    flush_i = 0; alloc_valid_i = 0; alloc_nregs_i = 0; alloc_g_o = '0;
    remap_valid_i = 0; remap_nregs_i = 0; remap_arch_i = 0; remap_g_i = '0;
    commit_valid_i = 0; commit_nregs_i = 0; commit_arch_i = 0; commit_g_i = '0;
    free_valid_i = 0; free_nregs_i = 0; free_g_i = '0;
    rollback_valid_i = 0; rollback_nregs_i = 0; rollback_arch_i = 0; rollback_g_i = '0;
    for (int i = 0; i < 3; i++) lookup_base_i[i] = '0;
    rst_n = 0;
    repeat (3) @(posedge clk);
    rst_n = 1;
    model_free = '1;
    for (int a = 0; a < ARCH; a++) begin
      model_arch[a] = PR_BITS'(a);
      model_free[a] = 1'b0;
    end
    @(posedge clk); #1; chk_status();

    // Deterministic first-free order and free-list shapes.
    do_alloc(1, 1);
    do_alloc(8, 1);
    do_alloc(7, 1);
    do_alloc(8, 0);
    begin
      pr_group_t tmp;
      // Free the last allocation (seven members 41..47) one at a time in reverse.
      for (int k = 6; k >= 0; k--) begin
        tmp = '0; tmp.n = 4'd1; tmp.r[0] = PR_BITS'(41 + k);
        do_free(1, tmp);
      end
      // Free 8..15 as a group; allocation must return them ascending.
      tmp = '0; tmp.n = 4'd8;
      for (int k = 0; k < 8; k++) tmp.r[k] = PR_BITS'(8 + k);
      do_free(8, tmp);
      do_alloc(8, 1);
      do_flush();
      // Fill all free registers with size 8, check exhaustion and a single high-index hole.
      for (int k = 0; k < 4; k++) do_alloc(8, 1);
      do_alloc(1, 0);
      begin
        pr_group_t one; one = '0; one.n = 4'd1; one.r[0] = PR_BITS'(63);
        do_free(1, one);
        do_alloc(1, 1);
        if (alloc_ok_o) ; // checked inside
      end
      do_flush();
      // Commit a remapped arch[0] -> PR 40, remap arch[1] -> PR 41, then flush uses arch_bm.
      begin
        pr_group_t cg, rg;
        cg = '0; cg.n = 4'd1; cg.r[0] = PR_BITS'(40);
        commit_valid_i = 1'b1; commit_nregs_i = 4'd1; commit_arch_i = AR_BITS'(0); commit_g_i = cg;
        model_arch[0] = PR_BITS'(40);
        @(posedge clk); #1; commit_valid_i = 1'b0; chk_status();
        rg = '0; rg.n = 4'd1; rg.r[0] = PR_BITS'(41);
        remap_valid_i = 1'b1; remap_nregs_i = 4'd1; remap_arch_i = AR_BITS'(1); remap_g_i = rg;
        @(posedge clk); #1; remap_valid_i = 1'b0;
        do_flush();
      end

    end
    $display("tb_sxrv_rat_alloc checks=%0d errors=%0d", checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_rat_alloc");
    else             $display("FAIL tb_sxrv_rat_alloc");
    $finish;
  end
endmodule
