`timescale 1ns / 1ps

// ============================================================================
// Module      : ris_ctrl_top
// Description : Mach dinh IP Core dieu khien mang RIS (1-bit / 2-bit PIN diode)
//               Tich hop day du 6 khoi:
//                 1. host_if_spi        : Giao tiep SPI Slave Mode 0 (4 lenh)
//                 2. codebook_mem       : M10K BRAM Codebook + State Cache
//                 3. delta_detector     : Phat hien sai khac song song K kenh
//                 4. main_fsm           : May trang thai trung tam 7 trang thai
//                 5. clk_gate_ctrl      : Clock Gating chong glitch (Cyclone V)
//                 6. parallel_serial_tx : Bo phat song song-noi tiep + Latch
// Target FPGA : Altera/Intel Cyclone V (5CSXFC6D6F31C6 / 5CSEMA5F31C6)
// ============================================================================
module ris_ctrl_top #(
    parameter integer ROWS           = 16,
    parameter integer COLS           = 16,
    parameter integer PHASE_BITS     = 1,
    parameter integer NUM_LANES      = 16,
    parameter integer CODEBOOK_DEPTH = 64,
    parameter         INIT_FILE      = "../python_golden/output_data/codebook_16x16_1b_K16.hex",
    parameter integer PID_W          = (CODEBOOK_DEPTH > 1) ? $clog2(CODEBOOK_DEPTH) : 1
)(
    input  wire                  clk,
    input  wire                  rst_n,

    // Cong dieu khien song song (dung truc tiep hoac kiem thu tren board FPGA)
    input  wire                  cfg_start,
    input  wire                  cfg_mode,          // 0: Codebook BRAM, 1: Direct Load
    input  wire [PID_W-1:0]      pattern_id,
    input  wire                  en_delta_update,   // 1: Bat Delta Update, 0: Full Update
    input  wire                  en_clk_gating,     // 1: Bat Clock Gating, 0: Luon cap xung

    // Giao tiep SPI Slave voi Host / Tram goc / PC
    input  wire                  spi_sclk,
    input  wire                  spi_cs_n,
    input  wire                  spi_mosi,

    // Bus dieu khien mang RIS (34 chan khi K=16 -> vua 1 cong GPIO 40 chan)
    output wire [NUM_LANES-1:0]  sdata_out,
    output wire [NUM_LANES-1:0]  sclk_out,
    output wire                  latch_out,
    output wire                  oe_n,

    // Tin hieu trang thai he thong
    output wire                  busy,
    output wire                  done
);

    localparam integer TOTAL_BITS = ROWS * COLS * PHASE_BITS;
    localparam integer LANE_BITS  = TOTAL_BITS / NUM_LANES;
    localparam integer LANE_IDX_W = (NUM_LANES > 1) ? $clog2(NUM_LANES) : 1;
    localparam integer CNT_W      = $clog2(NUM_LANES + 1);

    // ------------------------------------------------------------------------
    // 1. Cac day noi bo giua 6 khoi chuc nang
    // ------------------------------------------------------------------------
    wire                   spi_cmd_start;
    wire                   spi_cmd_mode;
    wire [PID_W-1:0]       spi_pattern_id;
    wire                   spi_direct_wr_en;
    wire [LANE_IDX_W-1:0]  spi_direct_lane_idx;
    wire [LANE_BITS-1:0]   spi_direct_wr_data;
    wire                   spi_cb_wr_en;
    wire [PID_W-1:0]       spi_cb_wr_pattern_id;
    wire [LANE_IDX_W-1:0]  spi_cb_wr_lane_idx;
    wire [LANE_BITS-1:0]   spi_cb_wr_data;
    wire                   spi_cb_wr_done;
    wire                   spi_cfg_valid;
    wire                   spi_cfg_delta;
    wire                   spi_cfg_clkgate;
    wire                   spi_cfg_oe_en;
    wire                   spi_busy;

    wire                   fetch_start;
    wire [PID_W-1:0]       fetch_pattern_id;
    wire                   fetch_busy;
    wire                   fetch_done;
    wire [TOTAL_BITS-1:0]  target_pattern;
    wire [TOTAL_BITS-1:0]  curr_state;

    wire                   cmp_start;
    wire                   cmp_done;
    wire [NUM_LANES-1:0]   lane_dirty;
    wire                   any_dirty;
    wire [CNT_W-1:0]       dirty_count;

    wire                   tx_clk_req;
    wire                   clk_tx;
    wire                   clk_tx_active;

    wire                   tx_start;
    wire                   tx_busy;
    wire                   tx_done;

    wire                   state_commit;
    wire [NUM_LANES-1:0]   commit_mask;
    wire [2:0]             fsm_state;

    // ------------------------------------------------------------------------
    // 2. Thanh ghi chon nguon cau hinh (Chan ngoai mac dinh, SPI ghi de khi can)
    // ------------------------------------------------------------------------
    reg spi_cfg_override;
    reg reg_spi_delta;
    reg reg_spi_clkgate;
    reg reg_spi_oe_en;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            spi_cfg_override <= 1'b0;
            reg_spi_delta    <= 1'b1;
            reg_spi_clkgate  <= 1'b1;
            reg_spi_oe_en    <= 1'b1;
        end else if (spi_cfg_valid) begin
            spi_cfg_override <= 1'b1;
            reg_spi_delta    <= spi_cfg_delta;
            reg_spi_clkgate  <= spi_cfg_clkgate;
            reg_spi_oe_en    <= spi_cfg_oe_en;
        end
    end

    wire eff_en_delta   = spi_cfg_override ? reg_spi_delta   : en_delta_update;
    wire eff_en_clkgate = spi_cfg_override ? reg_spi_clkgate : en_clk_gating;
    wire eff_oe_enable  = spi_cfg_override ? reg_spi_oe_en   : 1'b1;

    // Gop lenh kich hoat tu cong song song va SPI (SPI uu tien khi trung chu ky)
    wire             eff_cfg_start  = cfg_start || spi_cmd_start;
    wire             eff_cfg_mode   = spi_cmd_start ? spi_cmd_mode   : cfg_mode;
    wire [PID_W-1:0] eff_pattern_id = spi_cmd_start ? spi_pattern_id : pattern_id;

    // ------------------------------------------------------------------------
    // 3. Khoi 1: Giao tiep Host SPI Slave
    // ------------------------------------------------------------------------
    host_if_spi #(
        .NUM_LANES      (NUM_LANES),
        .LANE_BITS      (LANE_BITS),
        .CODEBOOK_DEPTH (CODEBOOK_DEPTH)
    ) u_host_spi (
        .clk              (clk),
        .rst_n            (rst_n),
        .spi_sclk         (spi_sclk),
        .spi_cs_n         (spi_cs_n),
        .spi_mosi         (spi_mosi),
        .spi_cmd_start    (spi_cmd_start),
        .spi_cmd_mode     (spi_cmd_mode),
        .spi_pattern_id   (spi_pattern_id),
        .direct_wr_en     (spi_direct_wr_en),
        .direct_lane_idx  (spi_direct_lane_idx),
        .direct_wr_data   (spi_direct_wr_data),
        .cb_wr_en         (spi_cb_wr_en),
        .cb_wr_pattern_id (spi_cb_wr_pattern_id),
        .cb_wr_lane_idx   (spi_cb_wr_lane_idx),
        .cb_wr_data       (spi_cb_wr_data),
        .cb_wr_done       (spi_cb_wr_done),
        .spi_cfg_valid    (spi_cfg_valid),
        .spi_cfg_delta    (spi_cfg_delta),
        .spi_cfg_clkgate  (spi_cfg_clkgate),
        .spi_cfg_oe_en    (spi_cfg_oe_en),
        .spi_busy         (spi_busy)
    );

    // ------------------------------------------------------------------------
    // 4. Khoi 2: Bo nho bang ma M10K BRAM + State Cache
    // ------------------------------------------------------------------------
    codebook_mem #(
        .NUM_LANES      (NUM_LANES),
        .LANE_BITS      (LANE_BITS),
        .CODEBOOK_DEPTH (CODEBOOK_DEPTH),
        .INIT_FILE      (INIT_FILE)
    ) u_codebook_mem (
        .clk                (clk),
        .rst_n              (rst_n),
        .wr_en              (spi_cb_wr_en),
        .wr_pattern_id      (spi_cb_wr_pattern_id),
        .wr_lane_idx        (spi_cb_wr_lane_idx),
        .wr_data            (spi_cb_wr_data),
        .fetch_start        (fetch_start),
        .pattern_id         (fetch_pattern_id),
        .direct_wr_en       (spi_direct_wr_en),
        .direct_lane_idx    (spi_direct_lane_idx),
        .direct_wr_data     (spi_direct_wr_data),
        .state_commit       (state_commit),
        .commit_mask        (commit_mask),
        .target_pattern_out (target_pattern),
        .curr_state_out     (curr_state),
        .fetch_busy         (fetch_busy),
        .fetch_done         (fetch_done)
    );

    // ------------------------------------------------------------------------
    // 5. Khoi 3: Phat hien sai khac song song K kenh (Delta Detector)
    // ------------------------------------------------------------------------
    delta_detector #(
        .NUM_LANES (NUM_LANES),
        .LANE_BITS (LANE_BITS)
    ) u_delta_detector (
        .clk             (clk),
        .rst_n           (rst_n),
        .en_delta_update (eff_en_delta),
        .cmp_start       (cmp_start),
        .curr_state_in   (curr_state),
        .next_state_in   (target_pattern),
        .lane_dirty      (lane_dirty),
        .any_dirty       (any_dirty),
        .dirty_count     (dirty_count),
        .cmp_done        (cmp_done)
    );

    // ------------------------------------------------------------------------
    // 6. Khoi 4: May trang thai trung tam (Main FSM)
    // ------------------------------------------------------------------------
    main_fsm #(
        .NUM_LANES      (NUM_LANES),
        .CODEBOOK_DEPTH (CODEBOOK_DEPTH)
    ) u_main_fsm (
        .clk              (clk),
        .rst_n            (rst_n),
        .oe_enable        (eff_oe_enable),
        .cfg_start        (eff_cfg_start),
        .cfg_mode         (eff_cfg_mode),
        .pattern_id       (eff_pattern_id),
        .fetch_done       (fetch_done),
        .cmp_done         (cmp_done),
        .any_dirty        (any_dirty),
        .lane_dirty       (lane_dirty),
        .tx_done          (tx_done),
        .fetch_start      (fetch_start),
        .fetch_pattern_id (fetch_pattern_id),
        .cmp_start        (cmp_start),
        .tx_clk_req       (tx_clk_req),
        .tx_start         (tx_start),
        .state_commit     (state_commit),
        .commit_mask      (commit_mask),
        .oe_n             (oe_n),
        .busy             (busy),
        .done             (done),
        .fsm_state        (fsm_state)
    );

   // ------------------------------------------------------------------------
    // 7. Khoi 5: Bo dieu khien Clock Gating (LAB-wide Clock Enable)
    // ------------------------------------------------------------------------
    clk_gate_ctrl #(
        .HOLD_CYCLES (2)
    ) u_clk_gate (
        .clk_in        (clk),
        .rst_n         (rst_n),
        .en_clk_gating (eff_en_clkgate),
        .clk_req       (tx_clk_req),
        .clk_en_out    (clk_tx_en),
        .clk_active    (clk_tx_active)
    );

    // ------------------------------------------------------------------------
    // 8. Khoi 6: Khoi phat song song - noi tiep phan tang (Chung 1 Global Clk)
    // ------------------------------------------------------------------------
    parallel_serial_tx #(
        .NUM_LANES (NUM_LANES),
        .LANE_BITS (LANE_BITS)
    ) u_tx (
        .clk             (clk),
        .rst_n           (rst_n),
        .clk_en          (clk_tx_en),
        .en_delta_update (eff_en_delta),
        .tx_start        (tx_start),
        .lane_dirty      (lane_dirty),
        .tx_data_in      (target_pattern),
        .sdata_out       (sdata_out),
        .sclk_out        (sclk_out),
        .latch_out       (latch_out),
        .tx_busy         (tx_busy),
        .tx_done         (tx_done)
    );
endmodule