`timescale 1ns / 1ps

// ============================================================================
// Module      : delta_detector
// Description : So sanh song song K kenh giua trang thai RIS hien tai
//               (curr_state_in) va mau pha muc tieu (next_state_in) de tao
//               mat na lane_dirty[K-1:0], co any_dirty va bo dem dirty_count.
// Latency     : 1 chu ky xung nhip ke tu xung cmp_start.
// ============================================================================
module delta_detector #(
    parameter integer NUM_LANES = 16,
    parameter integer LANE_BITS = 16,
    parameter integer CNT_W     = $clog2(NUM_LANES + 1)
)(
    input  wire                              clk,
    input  wire                              rst_n,
    input  wire                              en_delta_update, // 1: Bat Delta, 0: Ep cap nhat tat ca
    input  wire                              cmp_start,       // Xung 1 chu ky bat dau so sanh
    input  wire [NUM_LANES*LANE_BITS-1:0]    curr_state_in,   // Trang thai hien tai tu State Cache
    input  wire [NUM_LANES*LANE_BITS-1:0]    next_state_in,   // Mau pha moi tu Target Buffer
    output reg  [NUM_LANES-1:0]              lane_dirty,      // 1: Kenh co thay doi pha
    output reg                               any_dirty,       // 1: Co it nhat 1 kenh thay doi
    output reg  [CNT_W-1:0]                  dirty_count,     // Tong so kenh bi danh dau dirty
    output reg                               cmp_done         // Xung 1 chu ky bao ket qua san sang
);

    localparam [CNT_W-1:0] CNT_ONE = 1;

    wire [NUM_LANES-1:0] lane_diff;
    wire [NUM_LANES-1:0] eff_dirty;

    // So sanh song song tung kenh doc lap
    genvar k;
    generate
        for (k = 0; k < NUM_LANES; k = k + 1) begin : gen_cmp_lane
            assign lane_diff[k] = (curr_state_in[k*LANE_BITS +: LANE_BITS] !=
                                   next_state_in[k*LANE_BITS +: LANE_BITS]);
        end
    endgenerate

    assign eff_dirty = en_delta_update ? lane_diff : {NUM_LANES{1'b1}};

    // Dem so bit 1 trong eff_dirty (phuc vu giam sat va kiem chung)
    reg [CNT_W-1:0] cnt_comb;
    integer j;
    always @(*) begin
        cnt_comb = {CNT_W{1'b0}};
        for (j = 0; j < NUM_LANES; j = j + 1) begin
            if (eff_dirty[j])
                cnt_comb = cnt_comb + CNT_ONE;
        end
    end

    // Chot ngo ra theo Clock Enable (chi cap nhat khi co cmp_start)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lane_dirty  <= {NUM_LANES{1'b0}};
            any_dirty   <= 1'b0;
            dirty_count <= {CNT_W{1'b0}};
            cmp_done    <= 1'b0;
        end else begin
            cmp_done <= 1'b0;
            if (cmp_start) begin
                lane_dirty  <= eff_dirty;
                any_dirty   <= |eff_dirty;
                dirty_count <= cnt_comb;
                cmp_done    <= 1'b1;
            end
        end
    end

endmodule