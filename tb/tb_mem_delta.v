`timescale 1ns / 1ps

// ============================================================================
// Testbench   : tb_mem_delta
// Description : Kiem thu lien hop codebook_mem (M10K BRAM + State Cache) va
//               delta_detector doi chieu voi Python Golden Model (16x16 1-bit)
// ============================================================================
module tb_mem_delta;

    localparam integer NUM_LANES      = 16;
    localparam integer LANE_BITS      = 16;
    localparam integer TOTAL_BITS     = NUM_LANES * LANE_BITS;
    localparam integer CODEBOOK_DEPTH = 64;
    localparam integer PID_W          = $clog2(CODEBOOK_DEPTH);
    localparam integer LANE_IDX_W     = $clog2(NUM_LANES);
    localparam integer CNT_W          = $clog2(NUM_LANES + 1);
    localparam real    CLK_PERIOD     = 20.0; // 50 MHz

    reg                   clk;
    reg                   rst_n;

    // Tin hieu dieu khien codebook_mem
    reg                   wr_en;
    reg  [PID_W-1:0]      wr_pattern_id;
    reg  [LANE_IDX_W-1:0] wr_lane_idx;
    reg  [LANE_BITS-1:0]  wr_data;

    reg                   fetch_start;
    reg  [PID_W-1:0]      pattern_id;

    reg                   direct_wr_en;
    reg  [LANE_IDX_W-1:0] direct_lane_idx;
    reg  [LANE_BITS-1:0]  direct_wr_data;

    reg                   state_commit;
    reg  [NUM_LANES-1:0]  commit_mask;

    wire [TOTAL_BITS-1:0] target_pattern_out;
    wire [TOTAL_BITS-1:0] curr_state_out;
    wire                  fetch_busy;
    wire                  fetch_done;

    // Tin hieu dieu khien delta_detector
    reg                   en_delta_update;
    reg                   tb_force_cmp;
    wire                  cmp_start = fetch_done || tb_force_cmp;

    wire [NUM_LANES-1:0]  lane_dirty;
    wire                  any_dirty;
    wire [CNT_W-1:0]      dirty_count;
    wire                  cmp_done;

    // Du lieu Golden Reference tu Python
    reg [TOTAL_BITS-1:0] golden_mem [0:CODEBOOK_DEPTH-1];

    integer err_cnt;
    integer total_tests;
    integer cycle_cnt;

    // Khoi tao 2 module can kiem thu
    codebook_mem #(
        .NUM_LANES      (NUM_LANES),
        .LANE_BITS      (LANE_BITS),
        .CODEBOOK_DEPTH (CODEBOOK_DEPTH),
        .INIT_FILE      ("../python_golden/output_data/codebook_16x16_1b_K16.hex")
    ) u_mem (
        .clk                (clk),
        .rst_n              (rst_n),
        .wr_en              (wr_en),
        .wr_pattern_id      (wr_pattern_id),
        .wr_lane_idx        (wr_lane_idx),
        .wr_data            (wr_data),
        .fetch_start        (fetch_start),
        .pattern_id         (pattern_id),
        .direct_wr_en       (direct_wr_en),
        .direct_lane_idx    (direct_lane_idx),
        .direct_wr_data     (direct_wr_data),
        .state_commit       (state_commit),
        .commit_mask        (commit_mask),
        .target_pattern_out (target_pattern_out),
        .curr_state_out     (curr_state_out),
        .fetch_busy         (fetch_busy),
        .fetch_done         (fetch_done)
    );

    delta_detector #(
        .NUM_LANES (NUM_LANES),
        .LANE_BITS (LANE_BITS)
    ) u_delta (
        .clk             (clk),
        .rst_n           (rst_n),
        .en_delta_update (en_delta_update),
        .cmp_start       (cmp_start),
        .curr_state_in   (curr_state_out),
        .next_state_in   (target_pattern_out),
        .lane_dirty      (lane_dirty),
        .any_dirty       (any_dirty),
        .dirty_count     (dirty_count),
        .cmp_done        (cmp_done)
    );

    // Xung nhip 50 MHz
    initial clk = 1'b0;
    always #(CLK_PERIOD / 2.0) clk = ~clk;

    // Task doc 1 mau tu BRAM va cho ket qua so sanh cua delta_detector
    task fetch_and_compare;
        input integer pid;
        input         use_delta;
        begin
            @(negedge clk);
            en_delta_update = use_delta;
            pattern_id      = pid[PID_W-1:0];
            fetch_start     = 1'b1;
            cycle_cnt       = 0;

            @(posedge clk);
            #1;
            cycle_cnt = 1;

            @(negedge clk);
            fetch_start = 1'b0;

            while (!cmp_done) begin
                @(posedge clk);
                #1;
                cycle_cnt = cycle_cnt + 1;
                if (cycle_cnt > 100) begin
                    $display("[TIMEOUT] Pattern %0d bi treo!", pid);
                    $stop;
                end
            end
        end
    endtask

    // Task cam ket State Cache bang mat na lane_dirty hien tai
    task commit_current_state;
        begin
            @(negedge clk);
            commit_mask  = lane_dirty;
            state_commit = 1'b1;
            @(posedge clk);
            #1;
            @(negedge clk);
            state_commit = 1'b0;
        end
    endtask

    // Task kiem tra du lieu doc tu BRAM
    task check_bram_pattern;
        input integer pid;
        begin
            total_tests = total_tests + 1;
            fetch_and_compare(pid, 1'b1);
            if (target_pattern_out === golden_mem[pid]) begin
                $display("[PASS] BRAM Fetch Pattern %2d | Cycles(Fetch+Cmp)=%2d | DirtyCnt=%2d/16 | Mask=0x%04h",
                         pid, cycle_cnt, dirty_count, lane_dirty);
            end else begin
                err_cnt = err_cnt + 1;
                $display("[FAIL] BRAM Fetch Pattern %2d sai lech du lieu!", pid);
                $display("       Mong doi : %064h", golden_mem[pid]);
                $display("       Thu duoc : %064h", target_pattern_out);
            end
        end
    endtask

    // Task kiem tra chinh xac mat na Delta Benchmark
    task check_delta_expect;
        input integer               pid;
        input                       use_delta;
        input [NUM_LANES-1:0]       exp_mask;
        input [CNT_W-1:0]           exp_cnt;
        input                       exp_any;
        begin
            total_tests = total_tests + 1;
            fetch_and_compare(pid, use_delta);
            if ((target_pattern_out === golden_mem[pid]) &&
                (lane_dirty === exp_mask) &&
                (dirty_count === exp_cnt) &&
                (any_dirty === exp_any)) begin
                $display("[PASS] Delta 52 -> %2d | Delta=%0d | Mask=0x%04h | DirtyCnt=%2d/16 | any_dirty=%0d",
                         pid, use_delta, lane_dirty, dirty_count, any_dirty);
            end else begin
                err_cnt = err_cnt + 1;
                $display("[FAIL] Delta 52 -> %2d | Mong doi Mask=0x%04h Cnt=%2d Any=%0d | Thu duoc Mask=0x%04h Cnt=%2d Any=%0d",
                         pid, exp_mask, exp_cnt, exp_any, lane_dirty, dirty_count, any_dirty);
            end
        end
    endtask

    integer k_idx;
    reg [TOTAL_BITS-1:0] custom_pat;

    initial begin
        $readmemh("../python_golden/output_data/expected_16x16_1b_K16.hex", golden_mem);

        rst_n           = 1'b0;
        wr_en           = 1'b0;
        wr_pattern_id   = {PID_W{1'b0}};
        wr_lane_idx     = {LANE_IDX_W{1'b0}};
        wr_data         = {LANE_BITS{1'b0}};
        fetch_start     = 1'b0;
        pattern_id      = {PID_W{1'b0}};
        direct_wr_en    = 1'b0;
        direct_lane_idx = {LANE_IDX_W{1'b0}};
        direct_wr_data  = {LANE_BITS{1'b0}};
        state_commit    = 1'b0;
        commit_mask     = {NUM_LANES{1'b0}};
        en_delta_update = 1'b1;
        tb_force_cmp    = 1'b0;
        err_cnt         = 0;
        total_tests     = 0;

        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        $display("================================================================================");
        $display("  BAT DAU KIEM THU codebook_mem (M10K + State Cache) & delta_detector");
        $display("================================================================================");

        // --------------------------------------------------------------------
        // TEST 1: Kiem tra doc 7 mau dai dien tu M10K BRAM
        // --------------------------------------------------------------------
        $display("\n--- [TEST 1] Kiem tra doc M10K BRAM (Pattern 0, 1, 2, 3, 4, 9, 25) ---");
        check_bram_pattern(0);
        check_bram_pattern(1);
        check_bram_pattern(2);
        check_bram_pattern(3);
        check_bram_pattern(4);
        check_bram_pattern(9);
        check_bram_pattern(25);

        // --------------------------------------------------------------------
        // TEST 2: Kiem tra Delta Benchmark (so voi Pattern 52 lam moc)
        // Khop chinh xac bang thong ke trong metadata_16x16_1b_K16.txt
        // --------------------------------------------------------------------
        $display("\n--- [TEST 2] Kiem tra Delta Benchmark (Moc Pattern 52 -> 53..59) ---");
        total_tests = total_tests + 1;
        fetch_and_compare(52, 1'b0); // Nap moc 52 (Full mask)
        commit_current_state();      // Luu moc 52 vao State Cache
        if (curr_state_out === golden_mem[52]) begin
            $display("[PASS] State Cache da luu chinh xac Pattern 52.");
        end else begin
            err_cnt = err_cnt + 1;
            $display("[FAIL] State Cache khong khop Pattern 52!");
        end

        // So sanh lan luot 53..59 voi State Cache (van giu moc 52)
        check_delta_expect(53, 1'b1, 16'h0000, 5'd0,  1'b0); //  0.00%
        check_delta_expect(54, 1'b1, 16'h0001, 5'd1,  1'b1); //  6.25%
        check_delta_expect(55, 1'b1, 16'h0003, 5'd2,  1'b1); // 12.50%
        check_delta_expect(56, 1'b1, 16'h000F, 5'd4,  1'b1); // 25.00%
        check_delta_expect(57, 1'b1, 16'h00FF, 5'd8,  1'b1); // 50.00%
        check_delta_expect(58, 1'b1, 16'h0FFF, 5'd12, 1'b1); // 75.00%
        check_delta_expect(59, 1'b1, 16'hFFFF, 5'd16, 1'b1); // 100.00%

        // Cam ket Pattern 55 (chi 2 kenh 0, 1 doi) va doc lai chinh no
        fetch_and_compare(55, 1'b1);
        commit_current_state();

        total_tests = total_tests + 1;
        if (curr_state_out === golden_mem[55]) begin
            $display("[PASS] Selective State Commit cho Pattern 55 khop 100%%.");
        end else begin
            err_cnt = err_cnt + 1;
            $display("[FAIL] Selective State Commit cho Pattern 55 bi lech!");
        end

        total_tests = total_tests + 1;
        fetch_and_compare(55, 1'b1);
        if (lane_dirty === 16'h0000 && any_dirty === 1'b0 && dirty_count === 5'd0) begin
            $display("[PASS] Doc lai cung Pattern 55 (Delta ON) -> Mask=0x0000, any_dirty=0.");
        end else begin
            err_cnt = err_cnt + 1;
            $display("[FAIL] Doc lai cung Pattern 55 phai cho Mask=0x0000!");
        end

        // --------------------------------------------------------------------
        // TEST 3: Che do Delta OFF tren cung Pattern 55 (phai ep Mask=0xFFFF)
        // --------------------------------------------------------------------
        $display("\n--- [TEST 3] Kiem tra che do Delta OFF (Full Update Override) ---");
        total_tests = total_tests + 1;
        fetch_and_compare(55, 1'b0);
        if (lane_dirty === 16'hFFFF && any_dirty === 1'b1 && dirty_count === 5'd16) begin
            $display("[PASS] Delta OFF tren cung Pattern 55 -> Mask=0xFFFF, DirtyCnt=16/16.");
        end else begin
            err_cnt = err_cnt + 1;
            $display("[FAIL] Delta OFF phai ep Mask=0xFFFF va DirtyCnt=16!");
        end

        // --------------------------------------------------------------------
        // TEST 4: Cap nhat dong BRAM (wr_en) & Nap truc tiep (Direct Load)
        // --------------------------------------------------------------------
        $display("\n--- [TEST 4] Kiem tra ghi dong BRAM (slot 63) & Direct Load ---");
        custom_pat = {TOTAL_BITS{1'b0}};
        for (k_idx = 0; k_idx < NUM_LANES; k_idx = k_idx + 1) begin
            @(negedge clk);
            wr_en         = 1'b1;
            wr_pattern_id = 6'd63;
            wr_lane_idx   = k_idx[LANE_IDX_W-1:0];
            wr_data       = 16'hA500 + k_idx[15:0];
            custom_pat[k_idx*LANE_BITS +: LANE_BITS] = 16'hA500 + k_idx[15:0];
            @(posedge clk);
            #1;
        end
        @(negedge clk);
        wr_en = 1'b0;

        total_tests = total_tests + 1;
        fetch_and_compare(63, 1'b1);
        if (target_pattern_out === custom_pat) begin
            $display("[PASS] Ghi dong BRAM (slot 63) va doc lai khop 100%%.");
        end else begin
            err_cnt = err_cnt + 1;
            $display("[FAIL] Doc lai slot 63 sau khi ghi dong bi sai!");
        end

        // Cam ket slot 63 lam State Cache, sau do Direct Load sua duy nhat Lane 3 va Lane 12
        commit_current_state();
        @(negedge clk);
        direct_wr_en    = 1'b1;
        direct_lane_idx = 4'd3;
        direct_wr_data  = ~custom_pat[3*LANE_BITS +: LANE_BITS];
        @(posedge clk); #1;
        @(negedge clk);
        direct_lane_idx = 4'd12;
        direct_wr_data  = ~custom_pat[12*LANE_BITS +: LANE_BITS];
        @(posedge clk); #1;
        @(negedge clk);
        direct_wr_en    = 1'b0;
        en_delta_update = 1'b1;
        tb_force_cmp    = 1'b1;
        @(posedge clk); #1;
        @(negedge clk);
        tb_force_cmp    = 1'b0;

        total_tests = total_tests + 1;
        // Lane 3 (bit 3 = 0x0008) va Lane 12 (bit 12 = 0x1000) -> 0x1008
        if (lane_dirty === 16'h1008 && dirty_count === 5'd2 && any_dirty === 1'b1) begin
            $display("[PASS] Direct Load sua Lane 3 & 12 -> Mask=0x%04h, DirtyCnt=%0d/16.",
                     lane_dirty, dirty_count);
        end else begin
            err_cnt = err_cnt + 1;
            $display("[FAIL] Direct Load mong doi Mask=0x1008 Cnt=2 | Thu duoc Mask=0x%04h Cnt=%0d.",
                     lane_dirty, dirty_count);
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