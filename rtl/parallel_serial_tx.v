`timescale 1ns / 1ps

// ============================================================================
// Module      : parallel_serial_tx
// Description : Khoi phat song song - noi tiep phan tang dieu khien mang RIS
//               Ho tro tham so hoa K kenh (NUM_LANES), L bit/kenh (LANE_BITS),
//               Delta Update (ngat sclk + Clock Enable kenh khong doi) va
//               chot dong bo chong nhieu (Double Buffering Latch).
// Target FPGA : Altera/Intel Cyclone V (DE1-SoC / DE10-Standard)
// ============================================================================
module parallel_serial_tx #(
    parameter integer NUM_LANES = 16,   // So kenh truyen song song K (1 hoac 16)
    parameter integer LANE_BITS = 16    // So bit moi kenh L = (N*M*B)/K
)(
    input  wire                              clk,
    input  wire                              rst_n,
    input  wire                              en_delta_update, // 1: Bat Delta Update, 0: Cap nhat toan bo
    input  wire                              tx_start,        // Xung 1 chu ky kich hoat phat du lieu
    input  wire [NUM_LANES-1:0]              lane_dirty,      // Mat na kenh co thay doi pha (1 = doi)
    input  wire [NUM_LANES*LANE_BITS-1:0]    tx_data_in,      // Du lieu ghep {lane_{K-1}, ..., lane_0}
    output wire [NUM_LANES-1:0]              sdata_out,       // K duong du lieu noi tiep (MSB-first)
    output reg  [NUM_LANES-1:0]              sclk_out,        // K duong xung nhip dich rieng tung kenh
    output reg                               latch_out,       // Xung chot dong bo toan cuc (1 chu ky)
    output wire                              tx_busy,         // 1: Dang ban dich/chot du lieu
    output reg                               tx_done          // Xung 1 chu ky bao hoan tat
);

    // Do rong bo dem bit cho tung kenh
    localparam integer CNT_W = (LANE_BITS > 1) ? $clog2(LANE_BITS) : 1;
    localparam [CNT_W-1:0] LAST_BIT = LANE_BITS - 1;
    localparam [CNT_W-1:0] CNT_ONE  = {{(CNT_W-1){1'b0}}, 1'b1};

    // Cac trang thai cua FSM dieu khien dich - chot
    localparam [2:0] S_IDLE       = 3'd0;
    localparam [2:0] S_SHIFT_LOW  = 3'd1;
    localparam [2:0] S_SHIFT_HIGH = 3'd2;
    localparam [2:0] S_LATCH      = 3'd3;
    localparam [2:0] S_DONE       = 3'd4;

    reg [2:0]           state;
    reg [CNT_W-1:0]     bit_cnt;
    reg [NUM_LANES-1:0] dirty_mask;

    // Mat na thuc te ap dung tuy theo che do Delta Update
    wire [NUM_LANES-1:0] eff_dirty;
    assign eff_dirty = en_delta_update ? lane_dirty : {NUM_LANES{1'b1}};

    // Tin hieu Clock Enable chung cho cac khoi thanh ghi dich
    wire load_pulse  = (state == S_IDLE) && tx_start && (|eff_dirty);
    wire shift_pulse = (state == S_SHIFT_HIGH) && (bit_cnt != LAST_BIT);

    assign tx_busy = (state != S_IDLE);

    // ------------------------------------------------------------------------
    // FSM dieu phoi xung dich sclk_out, bo dem bit_cnt va xung chot latch_out
    // ------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= S_IDLE;
            bit_cnt    <= {CNT_W{1'b0}};
            dirty_mask <= {NUM_LANES{1'b0}};
            sclk_out   <= {NUM_LANES{1'b0}};
            latch_out  <= 1'b0;
            tx_done    <= 1'b0;
        end else begin
            // Mac dinh xoa xung 1 chu ky
            tx_done   <= 1'b0;
            latch_out <= 1'b0;

            case (state)
                S_IDLE: begin
                    sclk_out <= {NUM_LANES{1'b0}};
                    bit_cnt  <= {CNT_W{1'b0}};
                    if (tx_start) begin
                        if (|eff_dirty) begin
                            dirty_mask <= eff_dirty;
                            state      <= S_SHIFT_LOW;
                        end else begin
                            // Khong co kenh nao doi trang thai -> bo qua dich & chot
                            dirty_mask <= {NUM_LANES{1'b0}};
                            tx_done    <= 1'b1;
                            state      <= S_DONE;
                        end
                    end
                end

                S_SHIFT_LOW: begin
                    // Du lieu sdata_out da on dinh suot 1 chu ky -> nang canh len sclk_out
                    sclk_out <= dirty_mask;
                    state    <= S_SHIFT_HIGH;
                end

                S_SHIFT_HIGH: begin
                    // Ket thuc chu ky muc cao -> ha sclk_out ve 0
                    sclk_out <= {NUM_LANES{1'b0}};
                    if (bit_cnt == LAST_BIT) begin
                        // Da dich du LANE_BITS bit -> phat xung chot dong bo
                        latch_out <= 1'b1;
                        state     <= S_LATCH;
                    end else begin
                        bit_cnt <= bit_cnt + CNT_ONE;
                        state   <= S_SHIFT_LOW;
                    end
                end

                S_LATCH: begin
                    // Ket thuc xung latch_out (rong 1 chu ky clk) -> bao hoan tat
                    tx_done <= 1'b1;
                    state   <= S_DONE;
                end

                S_DONE: begin
                    state <= S_IDLE;
                end

                default: begin
                    state <= S_IDLE;
                end
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // K bo thanh ghi dich song song co Clock Enable doc lap theo tung kenh
    // ------------------------------------------------------------------------
    genvar k;
    generate
        for (k = 0; k < NUM_LANES; k = k + 1) begin : gen_lane
            reg [LANE_BITS-1:0] shift_reg;

            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    shift_reg <= {LANE_BITS{1'b0}};
                end else if (load_pulse && eff_dirty[k]) begin
                    shift_reg <= tx_data_in[k*LANE_BITS +: LANE_BITS];
                end else if (shift_pulse && dirty_mask[k]) begin
                    shift_reg <= {shift_reg[LANE_BITS-2:0], 1'b0};
                end
            end

            // Ngo ra noi truc tiep tu Flip-Flop MSB -> khong sinh glitch
            assign sdata_out[k] = shift_reg[LANE_BITS-1];
        end
    endgenerate

endmodule