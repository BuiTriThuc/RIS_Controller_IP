`timescale 1ns / 1ps

// ============================================================================
// Testbench   : tb_parallel_serial_tx
// Description : Kiem thu tu dong module parallel_serial_tx (16x16, 1-bit, K=16)
//               doi chieu truc tiep voi Python Golden Model (expected_*.hex)
// ============================================================================
module tb_parallel_serial_tx;

    localparam integer NUM_LANES      = 16;
    localparam integer LANE_BITS      = 16;
    localparam integer TOTAL_BITS     = NUM_LANES * LANE_BITS;
    localparam integer CODEBOOK_DEPTH = 64;
    localparam real    CLK_PERIOD     = 20.0; // 50 MHz

    reg                   clk;
    reg                   rst_n;
    reg                   en_delta_update;
    reg                   tx_start;
    reg  [NUM_LANES-1:0]  lane_dirty;
    reg  [TOTAL_BITS-1:0] tx_data_in;

    wire [NUM_LANES-1:0]  sdata_out;
    wire [NUM_LANES-1:0]  sclk_out;
    wire                  latch_out;
    wire                  tx_busy;
    wire                  tx_done;

    // Bo nho chua 64 mau chuan nap tu Python Golden Model
    reg [TOTAL_BITS-1:0] golden_mem [0:CODEBOOK_DEPTH-1];
    reg [TOTAL_BITS-1:0] current_ris_state;

    // Mo hinh phan cung mang thanh ghi dich + chot ben ngoai (16 x 16-bit 74HC595)
    wire [TOTAL_BITS-1:0] ext_pin_diode_flat;
    wire [31:0]           lane_sclk_cnt [0:NUM_LANES-1];
    reg                   sclk_cnt_clr;

    integer log_fd;
    integer err_cnt;
    integer total_tests;
    integer cycle_cnt;

    // Khoi tao DUT (Device Under Test)
    parallel_serial_tx #(
        .NUM_LANES (NUM_LANES),
        .LANE_BITS (LANE_BITS)
    ) u_dut (
        .clk             (clk),
        .rst_n           (rst_n),
        .en_delta_update (en_delta_update),
        .tx_start        (tx_start),
        .lane_dirty      (lane_dirty),
        .tx_data_in      (tx_data_in),
        .sdata_out       (sdata_out),
        .sclk_out        (sclk_out),
        .latch_out       (latch_out),
        .tx_busy         (tx_busy),
        .tx_done         (tx_done)
    );

    // Tao xung nhip he thong 50 MHz
    initial clk = 1'b0;
    always #(CLK_PERIOD / 2.0) clk = ~clk;

    // Mo hinh 16 thanh ghi dich + chot (Shadow Register -> PIN Diode Output)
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

            always @(posedge sclk_out[g] or posedge sclk_cnt_clr) begin
                if (sclk_cnt_clr)
                    sclk_pulses <= 32'd0;
                else
                    sclk_pulses <= sclk_pulses + 32'd1;
            end

            assign ext_pin_diode_flat[g*LANE_BITS +: LANE_BITS] = ext_latch_reg;
            assign lane_sclk_cnt[g] = sclk_pulses;
        end
    endgenerate

    // Ham tinh mat na lane_dirty giua trang thai hien tai va mau moi
    function [NUM_LANES-1:0] calc_dirty_mask;
        input [TOTAL_BITS-1:0] old_vec;
        input [TOTAL_BITS-1:0] new_vec;
        integer idx;
        begin
            for (idx = 0; idx < NUM_LANES; idx = idx + 1) begin
                if (old_vec[idx*LANE_BITS +: LANE_BITS] != new_vec[idx*LANE_BITS +: LANE_BITS])
                    calc_dirty_mask[idx] = 1'b1;
                else
                    calc_dirty_mask[idx] = 1'b0;
            end
        end
    endfunction

    // Task gui 1 mau cau hinh va tu dong kiem tra ket qua
    task send_and_verify;
        input integer pid;
        input         use_delta;
        input         log_to_file;
        integer       i, total_sclk, active_lanes;
        reg [NUM_LANES-1:0] computed_mask;
        begin
            total_tests = total_tests + 1;
            computed_mask = calc_dirty_mask(current_ris_state, golden_mem[pid]);

            // Xoa bo dem xung sclk truoc giao dich
            sclk_cnt_clr = 1'b1;
            #1;
            sclk_cnt_clr = 1'b0;

            @(negedge clk);
            en_delta_update = use_delta;
            lane_dirty      = computed_mask;
            tx_data_in      = golden_mem[pid];
            tx_start        = 1'b1;
            cycle_cnt       = 0;

            @(negedge clk);
            tx_start = 1'b0;

            // Cho toi khi DUT bao tx_done va dem so chu ky thuc hien
            while (!tx_done) begin
                @(posedge clk);
                cycle_cnt = cycle_cnt + 1;
                if (cycle_cnt > 500) begin
                    $display("[TIMEOUT] Pattern %0d bi treo!", pid);
                    $stop;
                end
            end
            #2;

            // Tong hop so xung sclk da phat tren ca 16 kenh
            total_sclk   = 0;
            active_lanes = 0;
            for (i = 0; i < NUM_LANES; i = i + 1) begin
                total_sclk = total_sclk + lane_sclk_cnt[i];
                if (lane_sclk_cnt[i] > 0)
                    active_lanes = active_lanes + 1;
            end

            // So sanh tung bit trang thai PIN diode ben ngoai voi Golden Model
            if (ext_pin_diode_flat === golden_mem[pid]) begin
                $display("[PASS] Pattern %2d | Delta=%0d | DirtyMask=0x%04h | ActiveLanes=%2d/16 | SCLK=%3d | Cycles=%2d",
                         pid, use_delta, computed_mask, active_lanes, total_sclk, cycle_cnt);
            end else begin
                err_cnt = err_cnt + 1;
                $display("[FAIL] Pattern %2d | Sai lech du lieu dau ra!", pid);
                $display("       Mong doi : %064h", golden_mem[pid]);
                $display("       Thu duoc : %064h", ext_pin_diode_flat);
            end

            if (log_to_file) begin
                $fwrite(log_fd, "%0d %064h\n", pid, ext_pin_diode_flat);
            end

            current_ris_state = ext_pin_diode_flat;
            repeat (2) @(posedge clk);
        end
    endtask

    // Kich ban kiem thu chinh
    integer p;
    initial begin
        // Nap du lieu Golden Model tu thu muc python_golden/output_data
        $readmemh("../python_golden/output_data/expected_16x16_1b_K16.hex", golden_mem);
        log_fd = $fopen("rtl_tx_captured.txt", "w");

        rst_n             = 1'b0;
        en_delta_update   = 1'b0;
        tx_start          = 1'b0;
        lane_dirty        = {NUM_LANES{1'b0}};
        tx_data_in        = {TOTAL_BITS{1'b0}};
        current_ris_state = {TOTAL_BITS{1'b0}};
        sclk_cnt_clr      = 1'b1;
        err_cnt           = 0;
        total_tests       = 0;

        repeat (4) @(posedge clk);
        rst_n        = 1'b1;
        sclk_cnt_clr = 1'b0;
        repeat (2) @(posedge clk);

        $display("================================================================================");
        $display("  BAT DAU KIEM THU parallel_serial_tx (16x16, 1-bit, K=16, 50 MHz)");
        $display("================================================================================");

        // Nhom 1: 4 mau kiem thu phan cung bien (Full Update)
        $display("\n--- [TEST 1] Mau phan cung bien (Pattern 0..3, Delta OFF) ---");
        send_and_verify(0, 1'b0, 1'b1);
        send_and_verify(1, 1'b0, 1'b1);
        send_and_verify(2, 1'b0, 1'b1);
        send_and_verify(3, 1'b0, 1'b1);

        // Nhom 2: 3 mau lai bup song vat ly dai dien (Delta ON)
        $display("\n--- [TEST 2] Mau lai bup song vat ly (Pattern 4, 9, 25, Delta ON) ---");
        send_and_verify(4,  1'b1, 1'b1);
        send_and_verify(9,  1'b1, 1'b1);
        send_and_verify(25, 1'b1, 1'b1);

        // Nhom 3: Do luong Delta Update (so voi Pattern 52 lam moc)
        $display("\n--- [TEST 3] Benchmark Delta Update (Tu Pattern 52 -> 53..59) ---");
        for (p = 53; p <= 59; p = p + 1) begin
            send_and_verify(52, 1'b0, 1'b0); // Nap lai moc 52 (khong ghi log)
            send_and_verify(p,  1'b1, 1'b1); // Chuyen sang mau p co Delta Update
        end

        // Nhom 4: 4 mau ngau nhien (Stress Test)
        $display("\n--- [TEST 4] Mau ngau nhien (Pattern 60..63, Delta ON) ---");
        send_and_verify(60, 1'b1, 1'b1);
        send_and_verify(61, 1'b1, 1'b1);
        send_and_verify(62, 1'b1, 1'b1);
        send_and_verify(63, 1'b1, 1'b1);

        $fclose(log_fd);

        $display("\n================================================================================");
        if (err_cnt == 0)
            $display("  TONG KET: %0d/%0d PASS | 0 FAIL -> MO PHONG THANH CONG 100%%!", total_tests, total_tests);
        else
            $display("  TONG KET: CO %0d LOI / %0d BAI KIEM THU!", err_cnt, total_tests);
        $display("================================================================================");
        $stop;
    end

endmodule