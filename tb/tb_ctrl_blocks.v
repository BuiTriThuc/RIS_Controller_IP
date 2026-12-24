`timescale 1ns / 1ps

// ============================================================================
// Testbench   : tb_ctrl_blocks
// Description : Kiem thu tu dong 3 khoi clk_gate_ctrl, host_if_spi va main_fsm
// ============================================================================
module tb_ctrl_blocks;

    localparam integer NUM_LANES      = 16;
    localparam integer LANE_BITS      = 16;
    localparam integer CODEBOOK_DEPTH = 64;
    localparam integer PID_W          = $clog2(CODEBOOK_DEPTH);
    localparam integer LANE_IDX_W     = $clog2(NUM_LANES);
    localparam real    CLK_PERIOD     = 20.0;   // 50 MHz
    localparam real    SPI_HALF_T     = 100.0;  // 5 MHz SPI

    reg clk;
    reg rst_n;

    integer err_cnt;
    integer total_tests;

    initial clk = 1'b0;
    always #(CLK_PERIOD / 2.0) clk = ~clk;

    // ========================================================================
    // 1. DUT 1: clk_gate_ctrl (kiem tra doc lap)
    // ========================================================================
    reg  cg_en_gating;
    reg  cg_req;
    wire cg_clk_out;
    wire cg_clk_active;

    clk_gate_ctrl #(.HOLD_CYCLES(2)) u_cg_unit (
        .clk_in        (clk),
        .rst_n         (rst_n),
        .en_clk_gating (cg_en_gating),
        .clk_req       (cg_req),
        .clk_out       (cg_clk_out),
        .clk_active    (cg_clk_active)
    );

    reg     cg_cnt_clr;
    integer cg_edge_cnt;
    always @(posedge cg_clk_out or posedge cg_cnt_clr) begin
        if (cg_cnt_clr)
            cg_edge_cnt <= 0;
        else
            cg_edge_cnt <= cg_edge_cnt + 1;
    end

    // ========================================================================
    // 2. DUT 2: host_if_spi (kiem tra 4 lenh SPI)
    // ========================================================================
    reg                   spi_sclk;
    reg                   spi_cs_n;
    reg                   spi_mosi;

    wire                  spi_cmd_start;
    wire                  spi_cmd_mode;
    wire [PID_W-1:0]      spi_pattern_id;
    wire                  direct_wr_en;
    wire [LANE_IDX_W-1:0] direct_lane_idx;
    wire [LANE_BITS-1:0]  direct_wr_data;
    wire                  cb_wr_en;
    wire [PID_W-1:0]      cb_wr_pattern_id;
    wire [LANE_IDX_W-1:0] cb_wr_lane_idx;
    wire [LANE_BITS-1:0]  cb_wr_data;
    wire                  cb_wr_done;
    wire                  spi_cfg_valid;
    wire                  spi_cfg_delta;
    wire                  spi_cfg_clkgate;
    wire                  spi_cfg_oe_en;
    wire                  spi_busy;

    host_if_spi #(
        .NUM_LANES      (NUM_LANES),
        .LANE_BITS      (LANE_BITS),
        .CODEBOOK_DEPTH (CODEBOOK_DEPTH)
    ) u_spi (
        .clk              (clk),
        .rst_n            (rst_n),
        .spi_sclk         (spi_sclk),
        .spi_cs_n         (spi_cs_n),
        .spi_mosi         (spi_mosi),
        .spi_cmd_start    (spi_cmd_start),
        .spi_cmd_mode     (spi_cmd_mode),
        .spi_pattern_id   (spi_pattern_id),
        .direct_wr_en     (direct_wr_en),
        .direct_lane_idx  (direct_lane_idx),
        .direct_wr_data   (direct_wr_data),
        .cb_wr_en         (cb_wr_en),
        .cb_wr_pattern_id (cb_wr_pattern_id),
        .cb_wr_lane_idx   (cb_wr_lane_idx),
        .cb_wr_data       (cb_wr_data),
        .cb_wr_done       (cb_wr_done),
        .spi_cfg_valid    (spi_cfg_valid),
        .spi_cfg_delta    (spi_cfg_delta),
        .spi_cfg_clkgate  (spi_cfg_clkgate),
        .spi_cfg_oe_en    (spi_cfg_oe_en),
        .spi_busy         (spi_busy)
    );

    // Monitor ghi nhan cac xung 1 chu ky tu host_if_spi
    reg                  mon_clr;
    integer              mon_cmd_cnt, mon_direct_cnt, mon_cb_cnt, mon_cfg_cnt, mon_cb_done_cnt;
    reg                  mon_last_mode;
    reg [PID_W-1:0]      mon_last_pid;
    reg [PID_W-1:0]      mon_last_cb_pid;
    reg [2:0]            mon_last_cfg;
    reg [LANE_BITS-1:0]  mon_direct_buf [0:NUM_LANES-1];
    reg [LANE_BITS-1:0]  mon_cb_buf     [0:NUM_LANES-1];

    always @(posedge clk) begin
        if (!rst_n || mon_clr) begin
            mon_cmd_cnt     <= 0;
            mon_direct_cnt  <= 0;
            mon_cb_cnt      <= 0;
            mon_cfg_cnt     <= 0;
            mon_cb_done_cnt <= 0;
            mon_last_mode   <= 1'b0;
            mon_last_pid    <= {PID_W{1'b0}};
            mon_last_cb_pid <= {PID_W{1'b0}};
            mon_last_cfg    <= 3'b000;
        end else begin
            if (spi_cmd_start) begin
                mon_cmd_cnt   <= mon_cmd_cnt + 1;
                mon_last_mode <= spi_cmd_mode;
                mon_last_pid  <= spi_pattern_id;
            end
            if (direct_wr_en) begin
                mon_direct_cnt                  <= mon_direct_cnt + 1;
                mon_direct_buf[direct_lane_idx] <= direct_wr_data;
            end
            if (cb_wr_en) begin
                mon_cb_cnt                 <= mon_cb_cnt + 1;
                mon_last_cb_pid            <= cb_wr_pattern_id;
                mon_cb_buf[cb_wr_lane_idx] <= cb_wr_data;
            end
            if (cb_wr_done) begin
                mon_cb_done_cnt <= mon_cb_done_cnt + 1;
            end
            if (spi_cfg_valid) begin
                mon_cfg_cnt  <= mon_cfg_cnt + 1;
                mon_last_cfg <= {spi_cfg_oe_en, spi_cfg_clkgate, spi_cfg_delta};
            end
        end
    end

    // Task phat 1 byte SPI Mode 0 (MSB-first)
    task spi_send_byte;
        input [7:0] data_byte;
        integer b;
        begin
            for (b = 7; b >= 0; b = b - 1) begin
                spi_mosi = data_byte[b];
                #(SPI_HALF_T);
                spi_sclk = 1'b1;
                #(SPI_HALF_T);
                spi_sclk = 1'b0;
            end
        end
    endtask

    // ========================================================================
    // 3. DUT 3: main_fsm ghep noi truc tiep voi clk_gate_ctrl + stub khoi con
    // ========================================================================
    reg                  fsm_oe_en;
    reg                  fsm_cfg_start;
    reg                  fsm_cfg_mode;
    reg  [PID_W-1:0]     fsm_pattern_id;

    reg                  stub_fetch_done;
    reg                  stub_cmp_done;
    reg                  tb_any_dirty;
    reg  [NUM_LANES-1:0] tb_lane_dirty;
    reg                  stub_tx_done;

    wire                 fsm_fetch_start;
    wire [PID_W-1:0]     fsm_fetch_pid;
    wire                 fsm_cmp_start;
    wire                 fsm_tx_clk_req;
    wire                 fsm_tx_start;
    wire                 fsm_state_commit;
    wire [NUM_LANES-1:0] fsm_commit_mask;
    wire                 fsm_oe_n;
    wire                 fsm_busy;
    wire                 fsm_done;
    wire [2:0]           fsm_state;

    wire                 fsm_clk_tx;
    wire                 fsm_clk_tx_active;

    main_fsm #(
        .NUM_LANES      (NUM_LANES),
        .CODEBOOK_DEPTH (CODEBOOK_DEPTH)
    ) u_fsm (
        .clk              (clk),
        .rst_n            (rst_n),
        .oe_enable        (fsm_oe_en),
        .cfg_start        (fsm_cfg_start),
        .cfg_mode         (fsm_cfg_mode),
        .pattern_id       (fsm_pattern_id),
        .fetch_done       (stub_fetch_done),
        .cmp_done         (stub_cmp_done),
        .any_dirty        (tb_any_dirty),
        .lane_dirty       (tb_lane_dirty),
        .tx_done          (stub_tx_done),
        .fetch_start      (fsm_fetch_start),
        .fetch_pattern_id (fsm_fetch_pid),
        .cmp_start        (fsm_cmp_start),
        .tx_clk_req       (fsm_tx_clk_req),
        .tx_start         (fsm_tx_start),
        .state_commit     (fsm_state_commit),
        .commit_mask      (fsm_commit_mask),
        .oe_n             (fsm_oe_n),
        .busy             (fsm_busy),
        .done             (fsm_done),
        .fsm_state        (fsm_state)
    );

    clk_gate_ctrl #(.HOLD_CYCLES(2)) u_cg_fsm (
        .clk_in        (clk),
        .rst_n         (rst_n),
        .en_clk_gating (1'b1),
        .clk_req       (fsm_tx_clk_req),
        .clk_out       (fsm_clk_tx),
        .clk_active    (fsm_clk_tx_active)
    );

    // Stub mo phong codebook_mem (3 chu ky), delta_detector (1 chu ky)
    reg [1:0] stub_fetch_cnt;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            stub_fetch_cnt  <= 2'd0;
            stub_fetch_done <= 1'b0;
            stub_cmp_done   <= 1'b0;
        end else begin
            stub_fetch_done <= 1'b0;
            stub_cmp_done   <= fsm_cmp_start;
            if (fsm_fetch_start) begin
                stub_fetch_cnt <= 2'd3;
            end else if (stub_fetch_cnt > 2'd1) begin
                stub_fetch_cnt <= stub_fetch_cnt - 2'd1;
            end else if (stub_fetch_cnt == 2'd1) begin
                stub_fetch_cnt  <= 2'd0;
                stub_fetch_done <= 1'b1;
            end
        end
    end

    // Stub mo phong parallel_serial_tx CHAY BANG XUNG CONG HOA fsm_clk_tx!
    reg [2:0] stub_tx_cnt;
    always @(posedge fsm_clk_tx or negedge rst_n) begin
        if (!rst_n) begin
            stub_tx_cnt  <= 3'd0;
            stub_tx_done <= 1'b0;
        end else begin
            stub_tx_done <= 1'b0;
            if (fsm_tx_start) begin
                stub_tx_cnt <= 3'd4;
            end else if (stub_tx_cnt > 3'd1) begin
                stub_tx_cnt <= stub_tx_cnt - 3'd1;
            end else if (stub_tx_cnt == 3'd1) begin
                stub_tx_cnt  <= 3'd0;
                stub_tx_done <= 1'b1;
            end
        end
    end

    // Bo giam sat hoat dong cua main_fsm
    reg                  fsm_mon_clr;
    integer              fsm_fetch_cnt, fsm_tx_cnt, fsm_commit_cnt, fsm_done_cnt, fsm_gclk_cnt;
    reg [NUM_LANES-1:0]  fsm_last_commit_mask;
    reg [PID_W-1:0]      fsm_last_fetch_pid;

    always @(posedge clk) begin
        if (!rst_n || fsm_mon_clr) begin
            fsm_fetch_cnt        <= 0;
            fsm_tx_cnt           <= 0;
            fsm_commit_cnt       <= 0;
            fsm_done_cnt         <= 0;
            fsm_last_commit_mask <= {NUM_LANES{1'b0}};
            fsm_last_fetch_pid   <= {PID_W{1'b0}};
        end else begin
            if (fsm_fetch_start) begin
                fsm_fetch_cnt      <= fsm_fetch_cnt + 1;
                fsm_last_fetch_pid <= fsm_fetch_pid;
            end
            if (fsm_tx_start)     fsm_tx_cnt     <= fsm_tx_cnt + 1;
            if (fsm_state_commit) begin
                fsm_commit_cnt       <= fsm_commit_cnt + 1;
                fsm_last_commit_mask <= fsm_commit_mask;
            end
            if (fsm_done)         fsm_done_cnt   <= fsm_done_cnt + 1;
        end
    end

    always @(posedge fsm_clk_tx or posedge fsm_mon_clr) begin
        if (fsm_mon_clr)
            fsm_gclk_cnt <= 0;
        else
            fsm_gclk_cnt <= fsm_gclk_cnt + 1;
    end

    // ========================================================================
    // KICH BAN KIEM THU CHINH
    // ========================================================================
    integer i, lane_err;
    reg [15:0] exp_word;

    initial begin
        rst_n          = 1'b0;
        cg_en_gating   = 1'b1;
        cg_req         = 1'b0;
        cg_cnt_clr     = 1'b1;
        spi_sclk       = 1'b0;
        spi_cs_n       = 1'b1;
        spi_mosi       = 1'b0;
        mon_clr        = 1'b1;
        fsm_oe_en      = 1'b1;
        fsm_cfg_start  = 1'b0;
        fsm_cfg_mode   = 1'b0;
        fsm_pattern_id = {PID_W{1'b0}};
        tb_any_dirty   = 1'b0;
        tb_lane_dirty  = {NUM_LANES{1'b0}};
        fsm_mon_clr    = 1'b1;
        err_cnt        = 0;
        total_tests    = 0;

        repeat (4) @(posedge clk);
        rst_n       = 1'b1;
        cg_cnt_clr  = 1'b0;
        mon_clr     = 1'b0;
        fsm_mon_clr = 1'b0;
        repeat (2) @(posedge clk);

        $display("================================================================================");
        $display("  BAT DAU KIEM THU 3 KHOI: clk_gate_ctrl, host_if_spi, main_fsm");
        $display("================================================================================");

        // --------------------------------------------------------------------
        // TEST 1: clk_gate_ctrl
        // --------------------------------------------------------------------
        $display("\n--- [TEST 1] Kiem tra clk_gate_ctrl (HOLD_CYCLES=2) ---");

        // 1A: Gating ON, clk_req=0 -> phai co 0 xung ra
        total_tests = total_tests + 1;
        cg_en_gating = 1'b1;
        cg_req       = 1'b0;
        cg_cnt_clr   = 1'b1; #1; cg_cnt_clr = 1'b0;
        repeat (10) @(posedge clk);
        #2;
        if (cg_edge_cnt == 0 && cg_clk_active == 1'b0)
            $display("[PASS] Clock Gating ON (Idle): 0 xung ra trong 10 chu ky.");
        else begin
            err_cnt = err_cnt + 1;
            $display("[FAIL] Clock Gating ON (Idle): thu duoc %0d xung (mong doi 0)!", cg_edge_cnt);
        end

        // 1B: Gating ON, clk_req=1 trong 5 chu ky -> 5 + 2 (hold) = 7 xung roi tat han
        total_tests = total_tests + 1;
        cg_cnt_clr = 1'b1; #1; cg_cnt_clr = 1'b0;
        @(posedge clk); #1;
        cg_req = 1'b1;
        repeat (5) @(posedge clk); #1;
        cg_req = 1'b0;
        repeat (8) @(posedge clk); #2;
        if (cg_edge_cnt == 7 && cg_clk_active == 1'b0)
            $display("[PASS] Clock Gating Burst (5 chu ky + 2 hold): dung %0d xung va tu tat.", cg_edge_cnt);
        else begin
            err_cnt = err_cnt + 1;
            $display("[FAIL] Clock Gating Burst: thu duoc %0d xung, active=%0d (mong doi 7, 0)!",
                     cg_edge_cnt, cg_clk_active);
        end

        // 1C: Gating OFF (Baseline bypass) -> chay lien tuc 10 xung trong 10 chu ky
        total_tests = total_tests + 1;
        @(posedge clk); #1;
        cg_en_gating = 1'b0;
        repeat (2) @(posedge clk); #1;
        cg_cnt_clr = 1'b1; #1; cg_cnt_clr = 1'b0;
        repeat (10) @(posedge clk); #2;
        if (cg_edge_cnt == 10 && cg_clk_active == 1'b1)
            $display("[PASS] Clock Gating OFF (Bypass): chay lien tuc %0d/10 xung.", cg_edge_cnt);
        else begin
            err_cnt = err_cnt + 1;
            $display("[FAIL] Clock Gating OFF: thu duoc %0d xung (mong doi 10)!", cg_edge_cnt);
        end

        // --------------------------------------------------------------------
        // TEST 2: host_if_spi (4 loai lenh)
        // --------------------------------------------------------------------
        $display("\n--- [TEST 2] Kiem tra host_if_spi (4 goi lenh SPI Mode 0) ---");

        // 2A: CMD_CONFIG_CTRL (0xC5 -> opcode=11, oe=1, clkgate=0, delta=1 -> 3'b101)
        total_tests = total_tests + 1;
        mon_clr = 1'b1; @(posedge clk); mon_clr = 1'b0;
        spi_cs_n = 1'b0; #(SPI_HALF_T);
        spi_send_byte(8'hC5);
        #(SPI_HALF_T); spi_cs_n = 1'b1;
        repeat (5) @(posedge clk);
        if (mon_cfg_cnt == 1 && mon_last_cfg == 3'b101)
            $display("[PASS] SPI CMD_CONFIG_CTRL (0xC5): oe=%0d, clkgate=%0d, delta=%0d.",
                     mon_last_cfg[2], mon_last_cfg[1], mon_last_cfg[0]);
        else begin
            err_cnt = err_cnt + 1;
            $display("[FAIL] SPI CMD_CONFIG_CTRL: cnt=%0d, cfg=%b (mong doi 1, 101)!",
                     mon_cfg_cnt, mon_last_cfg);
        end

        // 2B: CMD_LOAD_CODEBOOK (pattern 25 -> 8'h19)
        total_tests = total_tests + 1;
        mon_clr = 1'b1; @(posedge clk); mon_clr = 1'b0;
        spi_cs_n = 1'b0; #(SPI_HALF_T);
        spi_send_byte(8'h19);
        #(SPI_HALF_T); spi_cs_n = 1'b1;
        repeat (5) @(posedge clk);
        if (mon_cmd_cnt == 1 && mon_last_mode == 1'b0 && mon_last_pid == 6'd25)
            $display("[PASS] SPI CMD_LOAD_CODEBOOK (0x19): mode=0, pattern_id=%0d.", mon_last_pid);
        else begin
            err_cnt = err_cnt + 1;
            $display("[FAIL] SPI CMD_LOAD_CODEBOOK: cnt=%0d, mode=%0d, pid=%0d!",
                     mon_cmd_cnt, mon_last_mode, mon_last_pid);
        end

        // 2C: CMD_DIRECT_LOAD (0x40 + 16 kenh x 16 bit)
        total_tests = total_tests + 1;
        mon_clr = 1'b1; @(posedge clk); mon_clr = 1'b0;
        spi_cs_n = 1'b0; #(SPI_HALF_T);
        spi_send_byte(8'h40);
        for (i = 0; i < NUM_LANES; i = i + 1) begin
            exp_word = 16'hD100 + i[15:0];
            spi_send_byte(exp_word[15:8]);
            spi_send_byte(exp_word[7:0]);
        end
        #(SPI_HALF_T); spi_cs_n = 1'b1;
        repeat (6) @(posedge clk);
        lane_err = 0;
        for (i = 0; i < NUM_LANES; i = i + 1) begin
            if (mon_direct_buf[i] !== (16'hD100 + i[15:0]))
                lane_err = lane_err + 1;
        end
        if (mon_direct_cnt == NUM_LANES && lane_err == 0 && mon_cmd_cnt == 1 && mon_last_mode == 1'b1)
            $display("[PASS] SPI CMD_DIRECT_LOAD: ghi du 16/16 kenh chinh xac & kich hoat mode=1.");
        else begin
            err_cnt = err_cnt + 1;
            $display("[FAIL] SPI CMD_DIRECT_LOAD: wr_cnt=%0d, lane_err=%0d, cmd_cnt=%0d, mode=%0d!",
                     mon_direct_cnt, lane_err, mon_cmd_cnt, mon_last_mode);
        end

        // 2D: CMD_WRITE_CODEBOOK (slot 63 -> 0xBF + 16 kenh x 16 bit)
        total_tests = total_tests + 1;
        mon_clr = 1'b1; @(posedge clk); mon_clr = 1'b0;
        spi_cs_n = 1'b0; #(SPI_HALF_T);
        spi_send_byte(8'hBF);
        for (i = 0; i < NUM_LANES; i = i + 1) begin
            exp_word = 16'hC300 + i[15:0];
            spi_send_byte(exp_word[15:8]);
            spi_send_byte(exp_word[7:0]);
        end
        #(SPI_HALF_T); spi_cs_n = 1'b1;
        repeat (6) @(posedge clk);
        lane_err = 0;
        for (i = 0; i < NUM_LANES; i = i + 1) begin
            if (mon_cb_buf[i] !== (16'hC300 + i[15:0]))
                lane_err = lane_err + 1;
        end
        if (mon_cb_cnt == NUM_LANES && mon_last_cb_pid == 6'd63 && lane_err == 0 &&
            mon_cb_done_cnt == 1 && mon_cmd_cnt == 0)
            $display("[PASS] SPI CMD_WRITE_CODEBOOK (slot 63): ghi du 16/16 kenh & bao cb_wr_done.");
        else begin
            err_cnt = err_cnt + 1;
            $display("[FAIL] SPI CMD_WRITE_CODEBOOK: wr_cnt=%0d, pid=%0d, lane_err=%0d, done=%0d!",
                     mon_cb_cnt, mon_last_cb_pid, lane_err, mon_cb_done_cnt);
        end

        // --------------------------------------------------------------------
        // TEST 3: main_fsm ghep noi voi clk_gate_ctrl
        // --------------------------------------------------------------------
        $display("\n--- [TEST 3] Kiem tra main_fsm + clk_gate_ctrl ---");

        // 3A: Codebook mode, any_dirty=1 (Mask=0x00FF)
        total_tests = total_tests + 1;
        fsm_mon_clr = 1'b1; @(posedge clk); fsm_mon_clr = 1'b0;
        @(negedge clk);
        tb_any_dirty   = 1'b1;
        tb_lane_dirty  = 16'h00FF;
        fsm_cfg_mode   = 1'b0;
        fsm_pattern_id = 6'd9;
        fsm_cfg_start  = 1'b1;
        @(negedge clk);
        fsm_cfg_start  = 1'b0;
        wait (fsm_done == 1'b1);
        repeat (6) @(posedge clk);
        if (fsm_fetch_cnt == 1 && fsm_last_fetch_pid == 6'd9 &&
            fsm_tx_cnt == 1 && fsm_commit_cnt == 1 && fsm_last_commit_mask == 16'h00FF &&
            fsm_done_cnt == 1 && fsm_gclk_cnt > 0 && fsm_clk_tx_active == 1'b0 && fsm_oe_n == 1'b0)
            $display("[PASS] FSM Codebook (Dirty=0x00FF): du chu trinh, clk_tx bat (%0d xung) roi tu tat.",
                     fsm_gclk_cnt);
        else begin
            err_cnt = err_cnt + 1;
            $display("[FAIL] FSM Codebook (Dirty): fetch=%0d, tx=%0d, commit=%0d, mask=0x%04h, gclk=%0d, active=%0d!",
                     fsm_fetch_cnt, fsm_tx_cnt, fsm_commit_cnt, fsm_last_commit_mask, fsm_gclk_cnt, fsm_clk_tx_active);
        end

        // 3B: Codebook mode, any_dirty=0 -> bo qua TX, clk_tx = 0 xung!
        total_tests = total_tests + 1;
        fsm_mon_clr = 1'b1; @(posedge clk); fsm_mon_clr = 1'b0;
        @(negedge clk);
        tb_any_dirty   = 1'b0;
        tb_lane_dirty  = 16'h0000;
        fsm_cfg_mode   = 1'b0;
        fsm_pattern_id = 6'd53;
        fsm_cfg_start  = 1'b1;
        @(negedge clk);
        fsm_cfg_start  = 1'b0;
        wait (fsm_done == 1'b1);
        repeat (5) @(posedge clk);
        if (fsm_fetch_cnt == 1 && fsm_tx_cnt == 0 && fsm_commit_cnt == 0 &&
            fsm_done_cnt == 1 && fsm_gclk_cnt == 0)
            $display("[PASS] FSM Codebook (0%% Dirty): bo qua SHIFT/COMMIT, clk_tx = 0 xung!");
        else begin
            err_cnt = err_cnt + 1;
            $display("[FAIL] FSM Codebook (0%% Dirty): tx=%0d, commit=%0d, gclk=%0d (phai la 0)!",
                     fsm_tx_cnt, fsm_commit_cnt, fsm_gclk_cnt);
        end

        // 3C: Direct Load mode (mode=1, Dirty=0x1008) -> bo qua FETCH
        total_tests = total_tests + 1;
        fsm_mon_clr = 1'b1; @(posedge clk); fsm_mon_clr = 1'b0;
        @(negedge clk);
        tb_any_dirty   = 1'b1;
        tb_lane_dirty  = 16'h1008;
        fsm_cfg_mode   = 1'b1;
        fsm_cfg_start  = 1'b1;
        @(negedge clk);
        fsm_cfg_start  = 1'b0;
        wait (fsm_done == 1'b1);
        repeat (6) @(posedge clk);
        if (fsm_fetch_cnt == 0 && fsm_tx_cnt == 1 && fsm_commit_cnt == 1 &&
            fsm_last_commit_mask == 16'h1008 && fsm_done_cnt == 1 && fsm_clk_tx_active == 1'b0)
            $display("[PASS] FSM Direct Load (Dirty=0x1008): bo qua FETCH, commit dung 0x1008 & tat clk_tx.");
        else begin
            err_cnt = err_cnt + 1;
            $display("[FAIL] FSM Direct Load: fetch=%0d, tx=%0d, commit=%0d, mask=0x%04h!",
                     fsm_fetch_cnt, fsm_tx_cnt, fsm_commit_cnt, fsm_last_commit_mask);
        end

        $display("\n================================================================================");
        if (err_cnt == 0)
            $display("  TONG KET: %0d/%0d PASS | 0 FAIL -> MO PHONG THANH CONG 100%%!", total_tests, total_tests);
        else
            $display("  TONG KET: CO %0d LOI / %0d BAI KIEM THU!", err_cnt, total_tests);
        $display("================================================================================");
        $stop;
    end

endmodule