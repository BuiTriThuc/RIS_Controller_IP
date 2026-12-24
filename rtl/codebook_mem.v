`timescale 1ns / 1ps

// ============================================================================
// Module      : codebook_mem
// Description : Bo nho bang ma bup song (suy luan M10K BRAM tren Cyclone V),
//               bo dem nap mau muc tieu (target_pattern_out) va State Cache
//               luu trang thai pha dang chot tren mang RIS.
// Note        : NUM_LANES la luy thua cua 2 (1, 16, 32).
//               Dia chi BRAM: addr = pattern_id * NUM_LANES + lane_idx.
// ============================================================================
module codebook_mem #(
    parameter integer NUM_LANES      = 16,
    parameter integer LANE_BITS      = 16,
    parameter integer CODEBOOK_DEPTH = 64,
    parameter         INIT_FILE      = "../python_golden/output_data/codebook_16x16_1b_K16.hex",
    parameter integer PID_W          = (CODEBOOK_DEPTH > 1) ? $clog2(CODEBOOK_DEPTH) : 1,
    parameter integer LANE_IDX_W     = (NUM_LANES > 1)      ? $clog2(NUM_LANES)      : 1
)(
    input  wire                              clk,
    input  wire                              rst_n,

    // Cong ghi cap nhat dong noi dung BRAM Codebook (tu Host SPI)
    input  wire                              wr_en,
    input  wire [PID_W-1:0]                  wr_pattern_id,
    input  wire [LANE_IDX_W-1:0]             wr_lane_idx,
    input  wire [LANE_BITS-1:0]              wr_data,

    // Cong doc toan bo 1 mau bup song tu BRAM Codebook
    input  wire                              fetch_start,
    input  wire [PID_W-1:0]                  pattern_id,

    // Cong nap truc tiep vao bo dem muc tieu (Che do Direct Load qua SPI)
    input  wire                              direct_wr_en,
    input  wire [LANE_IDX_W-1:0]             direct_lane_idx,
    input  wire [LANE_BITS-1:0]              direct_wr_data,

    // Cong cam ket cap nhat State Cache sau khi chot pha (LATCH)
    input  wire                              state_commit,
    input  wire [NUM_LANES-1:0]              commit_mask,

    // Ngo ra song song cap cho delta_detector va parallel_serial_tx
    output wire [NUM_LANES*LANE_BITS-1:0]    target_pattern_out,
    output reg  [NUM_LANES*LANE_BITS-1:0]    curr_state_out,
    output wire                              fetch_busy,
    output reg                               fetch_done
);

    localparam integer MEM_DEPTH = CODEBOOK_DEPTH * NUM_LANES;
    localparam integer ADDR_W    = (MEM_DEPTH > 1) ? $clog2(MEM_DEPTH) : 1;
    localparam [LANE_IDX_W-1:0] LAST_LANE = NUM_LANES - 1;
    localparam [LANE_IDX_W-1:0] LANE_ONE  = 1;

    // ------------------------------------------------------------------------
    // 1. Khoi nho Codebook BRAM (chuan suy luan M10K tren Altera Cyclone V)
    // ------------------------------------------------------------------------
    (* ramstyle = "M10K" *) reg [LANE_BITS-1:0] cb_ram [0:MEM_DEPTH-1];
    reg [LANE_BITS-1:0] cb_rd_data;

    initial begin
        $readmemh(INIT_FILE, cb_ram);
    end

    // Thanh ghi dieu khien qua trinh doc noi tang (Pipelined Fetch)
    reg [PID_W-1:0]      pid_reg;
    reg [LANE_IDX_W-1:0] rd_cnt;
    reg [LANE_IDX_W-1:0] cap_cnt;
    reg                  issue_active;
    reg                  rd_valid;

    assign fetch_busy = issue_active || rd_valid;

    // Tinh dia chi doc/ghi BRAM khong dung bo nhan (ghep bit truc tiep)
    wire [ADDR_W-1:0] rd_addr;
    wire [ADDR_W-1:0] wr_addr;

    generate
        if (NUM_LANES == 1) begin : gen_addr_k1
            assign rd_addr = pid_reg;
            assign wr_addr = wr_pattern_id;
        end else begin : gen_addr_kn
            assign rd_addr = {pid_reg, rd_cnt};
            assign wr_addr = {wr_pattern_id, wr_lane_idx};
        end
    endgenerate

    // Khoi doc/ghi dong bo BRAM (khong dat async reset de bao toan M10K)
    always @(posedge clk) begin
        if (wr_en) begin
            cb_ram[wr_addr] <= wr_data;
        end
        cb_rd_data <= cb_ram[rd_addr];
    end

    // ------------------------------------------------------------------------
    // 2. Bo dieu khien quet doc K kenh tu BRAM va bo dem muc tieu (target_buf)
    // ------------------------------------------------------------------------
    reg [LANE_BITS-1:0] target_buf [0:NUM_LANES-1];
    integer i;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pid_reg      <= {PID_W{1'b0}};
            rd_cnt       <= {LANE_IDX_W{1'b0}};
            cap_cnt      <= {LANE_IDX_W{1'b0}};
            issue_active <= 1'b0;
            rd_valid     <= 1'b0;
            fetch_done   <= 1'b0;
            for (i = 0; i < NUM_LANES; i = i + 1) begin
                target_buf[i] <= {LANE_BITS{1'b0}};
            end
        end else begin
            fetch_done <= 1'b0;

            // Tang 1: Phat dia chi doc tung kenh vao BRAM
            if (fetch_start && !fetch_busy) begin
                pid_reg      <= pattern_id;
                rd_cnt       <= {LANE_IDX_W{1'b0}};
                issue_active <= 1'b1;
                rd_valid     <= 1'b0;
            end else if (issue_active) begin
                rd_valid <= 1'b1;
                cap_cnt  <= rd_cnt;
                if (rd_cnt == LAST_LANE) begin
                    issue_active <= 1'b0;
                end else begin
                    rd_cnt <= rd_cnt + LANE_ONE;
                end
            end else begin
                rd_valid <= 1'b0;
            end

            // Tang 2: Bat du lieu tu BRAM hoac nhan ghi truc tiep tu Host SPI
            if (direct_wr_en) begin
                target_buf[direct_lane_idx] <= direct_wr_data;
            end else if (rd_valid) begin
                target_buf[cap_cnt] <= cb_rd_data;
                if (cap_cnt == LAST_LANE) begin
                    fetch_done <= 1'b1;
                end
            end
        end
    end

    // Trai phang bo dem muc tieu thanh bus {lane_{K-1}, ..., lane_0}
    genvar k;
    generate
        for (k = 0; k < NUM_LANES; k = k + 1) begin : gen_out_and_cache
            assign target_pattern_out[k*LANE_BITS +: LANE_BITS] = target_buf[k];

            // ----------------------------------------------------------------
            // 3. State Cache co Clock Enable doc lap cho tung kenh
            // ----------------------------------------------------------------
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    curr_state_out[k*LANE_BITS +: LANE_BITS] <= {LANE_BITS{1'b0}};
                end else if (state_commit && commit_mask[k]) begin
                    curr_state_out[k*LANE_BITS +: LANE_BITS] <= target_buf[k];
                end
            end
        end
    endgenerate

endmodule