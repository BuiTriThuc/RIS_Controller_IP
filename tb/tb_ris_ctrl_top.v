`timescale 1ns / 1ps

// ============================================================================
// Testbench   : tb_ris_ctrl_top
// Description : Kiem thu khep kin toan he thong IP Core ris_ctrl_top
//               (16x16, 1-bit, K=16, 50 MHz) qua ca cong song song lan SPI,
//               doi chieu truc tiep voi Python Golden Model.
// ============================================================================
module tb_ris_ctrl_top;

    localparam integer ROWS           = 16;
    localparam integer COLS           = 16;
    localparam integer PHASE_BITS     = 1;
    localparam integer NUM_LANES      = 16;
    localparam integer CODEBOOK_DEPTH = 64;
    localparam integer TOTAL_BITS     = ROWS * COLS * PHASE_BITS;
    localparam integer LANE_BITS      = TOTAL_BITS / NUM_LANES;
    localparam integer PID_W          = $clog2(CODEBOOK_DEPTH);
    localparam real    CLK_PERIOD     = 20.0;   // 50 MHz
    localparam real    SPI_HALF_T     = 100.0;  // 5 MHz SPI

    reg                   clk;
    reg                   rst_n;
    reg                   cfg_start;
    reg                   cfg_mode;
    reg  [PID_W-1:0]      pattern_id;
    reg                   en_delta_update;
    reg                   en_clk_gating;
    reg                   spi_sclk;
    reg                   spi_cs_n;
    reg                   spi_mosi;

    wire [NUM_LANES-1:0]  sdata_out;
    wire [NUM_LANES-1:0]  sclk_out;
    wire                  latch_out;
    wire                  oe_n;
    wire                  busy;
    wire                  done;

    // Bo nho Golden Model tu Python
    reg [TOTAL_BITS-1:0]  golden_mem [0:CODEBOOK_DEPTH-1];

    // Mo hinh mang thanh ghi dich + chot ben ngoai (16 x 16-bit 74HC595)
    wire [TOTAL_BITS-1:0] ext_pin_diode_flat;
    wire [31:0]           lane_sclk_cnt [0:NUM_LANES-1];
    reg                   cnt_clr;
    integer               gclk_tx_cnt;

    // Bat xung done an toan khong lo race-condition trong giao dich SPI
    reg                   seen_done;
    reg                   seen_done_clr;

    integer               log_fd;
    integer               err_cnt;
    integer               total_tests;

    // Khoi tao DUT toan he thong
    ris_ctrl_top #(
        .ROWS           (ROWS),
        .COLS           (COLS),
        .PHASE_BITS     (PHASE_BITS),
        .NUM_LANES      (NUM_LANES),
        .CODEBOOK_DEPTH (CODEBOOK_DEPTH),
        .INIT_FILE      ("../python_golden/output_data/codebook_16x16_1b_K16.hex")
    ) u_dut (
        .clk             (clk),
        .rst_n           (rst_n),
        .cfg_start       (cfg_start),
        .cfg_mode        (cfg_mode),
        .pattern_id      (pattern_id),
        .en_delta_update (en_delta_update),
        .en_clk_gating   (en_clk_gating),
        .spi_sclk        (spi_sclk),
        .spi_cs_n        (spi_cs_n),
        .spi_mosi        (spi_mosi),
        .sdata_out       (sdata_out),
        .sclk_out        (sclk_out),
        .latch_out       (latch_out),
        .oe_n            (oe_n),
        .busy            (busy),
        .done            (done)
    );

    // Xung nhip he thong 50 MHz
    initial clk = 1'b0;
    always #(CLK_PERIOD / 2.0) clk = ~clk;

    // Ghi nhan xung done
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n || seen_done_clr)
            seen_done <= 1'b0;
        else if (done)
            seen_done <= 1'b1;
    end

    // Dem so xung clock da cong hoa (u_dut.clk_tx) de kiem chung Clock Gating
    always @(posedge u_dut.clk_tx or posedge cnt_clr) begin
        if (cnt_clr)
            gclk_tx_cnt <= 0;
        else
            gclk_tx_cnt <= gclk_tx_cnt + 1;
    end

    // Mo hinh 16 thanh ghi dich + chot PIN diode ben ngoai
    genvar g;
    generate
        for (g = 0; g < NUM_LANES; g = g + 1) begin : gen_ext_ris_hw
            reg [LANE_BITS-1:0] ext_shift_reg;
            reg [LANE_BITS-1:0] ext_latch_reg;
            reg [31:0]          sclk_pulses;

            always @(posedge sclk_out[g] or negedge rst_n) begin
                if (!rst_n)
                    ext_shift_reg <= {LANE_BITS{1'b0}};
                else
                    ext_shift_reg <= {ext_shift_reg[LANE_BITS-2:0], sdata_out[g]};
            end

            always @(posedge latch_out or negedge rst_n) begin
                if (!rst_n)
                    ext_latch_reg <= {LANE_BITS{1'b0}};
                else
                    ext_latch_reg <= ext_shift_reg;
            end

            always @(posedge sclk_out[g] or posedge cnt_clr) begin
                if (cnt_clr)
                    sclk_pulses <= 32'd0;
                else
                    sclk_pulses <= sclk_pulses + 32'd1;
            end

            assign ext_pin_diode_flat[g*LANE_BITS +: LANE_BITS] = ext_latch_reg;
            assign lane_sclk_cnt[g] = sclk_pulses;
        end
    endgenerate

    // Task gui 1 byte SPI Mode 0 (MSB-first)
    task spi_send_byte;
        input [7:0] bval;
        integer b;
        begin
            for (b = 7; b >= 0; b = b - 1) begin
                spi_mosi = bval[b];
                #(SPI_HALF_T);
                spi_sclk = 1'b1;
                #(SPI_HALF_T);
                spi_sclk = 1'b0;
            end
        end
    endtask

    // Task tong hop thong so va doi chieu ngot ra voi Golden Model
    task check_result;
        input [8*24-1:0] tag;
        input integer    golden_pid;
        input integer    cycles_taken;
        input integer    exp_active_lanes; // -1: khong rang buoc so kenh
        input            log_to_file;
        integer          i, total_sclk, active_lanes;
        reg              lane_ok;
        begin
            total_tests = total_tests + 1;
            total_sclk   = 0;
            active_lanes = 0;
            for (i = 0; i < NUM_LANES; i = i + 1) begin
                total_sclk = total_sclk + lane_sclk_cnt[i];
                if (lane_sclk_cnt[i] > 0)
                    active_lanes = active_lanes + 1;
            end

            lane_ok = (exp_active_lanes < 0) || (active_lanes == exp_active_lanes);

            if ((ext_pin_diode_flat === golden_mem[golden_pid]) && lane_ok) begin
                $display("[PASS] %-18s | GoldPID=%2d | Active=%2d/16 | SCLK=%3d | clk_tx=%2d | Cycles=%2d",
                         tag, golden_pid, active_lanes, total_sclk, gclk_tx_cnt, cycles_taken);
            end else begin
                err_cnt = err_cnt + 1;
                $display("[FAIL] %-18s | GoldPID=%2d | Active=%2d (exp %0d) | SCLK=%3d | clk_tx=%2d",
                         tag, golden_pid, active_lanes, exp_active_lanes, total_sclk, gclk_tx_cnt);
                if (ext_pin_diode_flat !== golden_mem[golden_pid]) begin
                    $display("       Mong doi : %064h", golden_mem[golden_pid]);
                    $display("       Thu duoc : %064h", ext_pin_diode_flat);
                end
            end

            if (log_to_file) begin
                $fwrite(log_fd, "%0d %064h\n", golden_pid, ext_pin_diode_flat);
            end
        end
    endtask

    // Task chay cau hinh qua cong song song (Codebook Mode)
    task run_parallel_codebook;
        input [8*24-1:0] tag;
        input integer    pid;
        input            use_delta;
        input            use_clkgate;
        input integer    exp_active_lanes;
        input            log_to_file;
        integer          cyc;
        begin
            repeat (5) @(posedge clk); // Cho clk_tx tu giao dich truoc tat han
            cnt_clr       = 1'b1;
            seen_done_clr = 1'b1;
            @(posedge clk);
            cnt_clr       = 1'b0;
            seen_done_clr = 1'b0;

            @(negedge clk);
            en_delta_update = use_delta;
            en_clk_gating   = use_clkgate;
            cfg_mode        = 1'b0;
            pattern_id      = pid[PID_W-1:0];
            cfg_start       = 1'b1;
            cyc             = 0;

            @(negedge clk);
            cfg_start = 1'b0;

            while (!seen_done) begin
                @(posedge clk);
                cyc = cyc + 1;
                if (cyc > 300) begin
                    $display("[TIMEOUT] Parallel Pattern %0d bi treo!", pid);
                    $stop;
                end
            end
            repeat (5) @(posedge clk); // Cho hold cycles ket thuc de dem du gclk_tx_cnt

            check_result(tag, pid, cyc, exp_active_lanes, log_to_file);
        end
    endtask

    // Task chay nap Codebook 1 byte qua SPI (CMD_LOAD_CODEBOOK)
    task run_spi_codebook;
        input [8*24-1:0] tag;
        input integer    slot_pid;
        input integer    golden_pid;
        input integer    exp_active_lanes;
        input            log_to_file;
        integer          wait_cyc;
        begin
            repeat (5) @(posedge clk);
            cnt_clr       = 1'b1;
            seen_done_clr = 1'b1;
            @(posedge clk);
            cnt_clr       = 1'b0;
            seen_done_clr = 1'b0;

            spi_cs_n = 1'b0; #(SPI_HALF_T);
            spi_send_byte({2'b00, slot_pid[5:0]});
            #(SPI_HALF_T); spi_cs_n = 1'b1;

            wait_cyc = 0;
            while (!seen_done) begin
                @(posedge clk);
                wait_cyc = wait_cyc + 1;
                if (wait_cyc > 300) begin
                    $display("[TIMEOUT] SPI Load Slot %0d bi treo!", slot_pid);
                    $stop;
                end
            end
            repeat (5) @(posedge clk);

            check_result(tag, golden_pid, wait_cyc, exp_active_lanes, log_to_file);
        end
    endtask

    // Task gui payload toan mang qua SPI cho CMD_DIRECT_LOAD hoac CMD_WRITE_CODEBOOK
    task spi_send_pattern_payload;
        input [7:0]            cmd_byte;
        input [TOTAL_BITS-1:0] pat_vec;
        integer                k;
        reg   [LANE_BITS-1:0]  lane_word;
        begin
            spi_cs_n = 1'b0; #(SPI_HALF_T);
            spi_send_byte(cmd_byte);
            for (k = 0; k < NUM_LANES; k = k + 1) begin
                lane_word = pat_vec[k*LANE_BITS +: LANE_BITS];
                spi_send_byte(lane_word[15:8]);
                spi_send_byte(lane_word[7:0]);
            end
            #(SPI_HALF_T); spi_cs_n = 1'b1;
        end
    endtask

    // ========================================================================
    // KICH BAN KIEM THU CHINH TOAN HE THONG
    // ========================================================================
    integer p;
    integer exp_lanes_tbl [53:59];
    integer wait_c;

    initial begin
        $readmemh("../python_golden/output_data/expected_16x16_1b_K16.hex", golden_mem);
        log_fd = $fopen("rtl_top_captured.txt", "w");

        exp_lanes_tbl[53] = 0;
        exp_lanes_tbl[54] = 1;
        exp_lanes_tbl[55] = 2;
        exp_lanes_tbl[56] = 4;
        exp_lanes_tbl[57] = 8;
        exp_lanes_tbl[58] = 12;
        exp_lanes_tbl[59] = 16;

        rst_n           = 1'b0;
        cfg_start       = 1'b0;
        cfg_mode        = 1'b0;
        pattern_id      = {PID_W{1'b0}};
        en_delta_update = 1'b0;
        en_clk_gating   = 1'b1;
        spi_sclk        = 1'b0;
        spi_cs_n        = 1'b1;
        spi_mosi        = 1'b0;
        cnt_clr         = 1'b1;
        seen_done_clr   = 1'b1;
        err_cnt         = 0;
        total_tests     = 0;

        repeat (5) @(posedge clk);
        rst_n         = 1'b1;
        cnt_clr       = 1'b0;
        seen_done_clr = 1'b0;
        repeat (3) @(posedge clk);

        $display("====================================================================================");
        $display("  BAT DAU KIEM THU TOAN HE THONG ris_ctrl_top (16x16, 1-bit, K=16, 50 MHz)");
        $display("====================================================================================");

        // --------------------------------------------------------------------
        // TEST 1: Cong song song - 4 mau phan cung bien (Delta OFF, ClkGate ON)
        // --------------------------------------------------------------------
        $display("\n--- [TEST 1] Cong song song: Pattern 0..3 (Delta=0, ClkGate=1) ---");
        run_parallel_codebook("PAR_PAT_0", 0, 1'b0, 1'b1, 16, 1'b1);
        run_parallel_codebook("PAR_PAT_1", 1, 1'b0, 1'b1, 16, 1'b1);
        run_parallel_codebook("PAR_PAT_2", 2, 1'b0, 1'b1, 16, 1'b1);
        run_parallel_codebook("PAR_PAT_3", 3, 1'b0, 1'b1, 16, 1'b1);

        // --------------------------------------------------------------------
        // TEST 2: Giao tiep SPI CMD_LOAD_CODEBOOK (1 byte) - Mau lai bup song
        // --------------------------------------------------------------------
        $display("\n--- [TEST 2] SPI CMD_LOAD_CODEBOOK: Pattern 4, 9, 25 (Delta=1, ClkGate=1) ---");
        en_delta_update = 1'b1;
        en_clk_gating   = 1'b1;
        run_spi_codebook("SPI_LOAD_4",  4,  4,  -1, 1'b1);
        run_spi_codebook("SPI_LOAD_9",  9,  9,  -1, 1'b1);
        run_spi_codebook("SPI_LOAD_25", 25, 25, -1, 1'b1);

        // --------------------------------------------------------------------
        // TEST 3: Benchmark Delta Update + Clock Gating (Pattern 52 -> 53..59)
        // --------------------------------------------------------------------
        $display("\n--- [TEST 3] Benchmark Delta + Clock Gating (52 -> 53..59) ---");
        for (p = 53; p <= 59; p = p + 1) begin
            run_parallel_codebook("RELOAD_REF_52", 52, 1'b0, 1'b1, 16, 1'b0);
            run_parallel_codebook("DELTA_BENCH",   p,  1'b1, 1'b1, exp_lanes_tbl[p], 1'b1);
            if (p == 53) begin
                total_tests = total_tests + 1;
                if (gclk_tx_cnt == 0)
                    $display("[PASS] Xac nhan 0%% Dirty (52->53): clk_tx = 0 xung (Clock Gating tat tuyet doi!).");
                else begin
                    err_cnt = err_cnt + 1;
                    $display("[FAIL] 0%% Dirty nhung clk_tx van chay %0d xung!", gclk_tx_cnt);
                end
            end
        end

        // --------------------------------------------------------------------
        // TEST 4: SPI CMD_DIRECT_LOAD (Pattern 60) & CMD_WRITE_CODEBOOK (Slot 63 = Pat 61)
        // --------------------------------------------------------------------
        $display("\n--- [TEST 4] SPI CMD_DIRECT_LOAD (Pat 60) & CMD_WRITE_CODEBOOK (Slot 63 <- Pat 61) ---");
        en_delta_update = 1'b1;
        en_clk_gating   = 1'b1;

        repeat (5) @(posedge clk);
        cnt_clr       = 1'b1;
        seen_done_clr = 1'b1;
        @(posedge clk);
        cnt_clr       = 1'b0;
        seen_done_clr = 1'b0;

        spi_send_pattern_payload(8'h40, golden_mem[60]);
        wait_c = 0;
        while (!seen_done) begin
            @(posedge clk);
            wait_c = wait_c + 1;
            if (wait_c > 300) begin
                $display("[TIMEOUT] SPI Direct Load bi treo!");
                $stop;
            end
        end
        repeat (5) @(posedge clk);
        check_result("SPI_DIRECT_60", 60, wait_c, -1, 1'b1);

        // Ghi de Pattern 61 vao BRAM slot 63 (0x80 | 63 = 0xBF), sau do nap lai slot 63
        spi_send_pattern_payload(8'hBF, golden_mem[61]);
        repeat (5) @(posedge clk);
        run_spi_codebook("SPI_WR_RD_SLOT63", 63, 61, -1, 1'b1);

        // --------------------------------------------------------------------
        // TEST 5: SPI CMD_CONFIG_CTRL (Tat nong Delta & ClkGate -> ep dich lai slot 63)
        // --------------------------------------------------------------------
        $display("\n--- [TEST 5] SPI CMD_CONFIG_CTRL (Cau hinh nong Delta/ClkGate/OE) ---");
        // 0xC4 = 2'b11 (CMD_CONFIG_CTRL), oe=1, clkgate=0, delta=0
        spi_cs_n = 1'b0; #(SPI_HALF_T);
        spi_send_byte(8'hC4);
        #(SPI_HALF_T); spi_cs_n = 1'b1;
        repeat (4) @(posedge clk);

        // Nap lai cung slot 63 (0% doi) -> do SPI da tat Delta nen phai ep dich ca 16/16 kenh!
        run_spi_codebook("SPI_CFG_FULL_63", 63, 61, 16, 1'b0);

        // 0xC3 = oe=0, clkgate=1, delta=1 -> kiem tra chan bao ve oe_n len muc 1
        spi_cs_n = 1'b0; #(SPI_HALF_T);
        spi_send_byte(8'hC3);
        #(SPI_HALF_T); spi_cs_n = 1'b1;
        repeat (5) @(posedge clk);
        total_tests = total_tests + 1;
        if (oe_n === 1'b1)
            $display("[PASS] SPI CMD_CONFIG_CTRL (oe=0): chan bao ve oe_n = 1 (ngat ngo ra an toan).");
        else begin
            err_cnt = err_cnt + 1;
            $display("[FAIL] SPI CMD_CONFIG_CTRL (oe=0): oe_n = %0d (mong doi 1)!", oe_n);
        end

        $fclose(log_fd);

        $display("\n====================================================================================");
        if (err_cnt == 0)
            $display("  TONG KET TOAN HE THONG: %0d/%0d PASS | 0 FAIL -> IP CORE DAT CHUAN 100%%!", total_tests, total_tests);
        else
            $display("  TONG KET TOAN HE THONG: CO %0d LOI / %0d BAI KIEM THU!", err_cnt, total_tests);
        $display("====================================================================================");
        $stop;
    end

endmodule