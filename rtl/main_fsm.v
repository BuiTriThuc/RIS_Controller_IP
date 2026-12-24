`timescale 1ns / 1ps

// ============================================================================
// Module      : main_fsm
// Description : May trang thai trung tam dieu phoi toan bo quy trinh tai cau
//               hinh mang RIS: FETCH -> COMPARE -> TX_WAKE -> SHIFT -> COMMIT
//               -> DONE, ho tro bo qua nhanh khi any_dirty = 0 va Direct Load.
// ============================================================================
module main_fsm #(
    parameter integer NUM_LANES      = 16,
    parameter integer CODEBOOK_DEPTH = 64,
    parameter integer PID_W          = (CODEBOOK_DEPTH > 1) ? $clog2(CODEBOOK_DEPTH) : 1
)(
    input  wire                  clk,
    input  wire                  rst_n,
    input  wire                  oe_enable,         // 1: Cho phep ngo ra PIN diode (oe_n = 0)

    // Lenh khoi dong tu Host (cong song song hoac SPI)
    input  wire                  cfg_start,
    input  wire                  cfg_mode,          // 0: Codebook BRAM, 1: Direct Load
    input  wire [PID_W-1:0]      pattern_id,

    // Phan hoi tu cac khoi con
    input  wire                  fetch_done,        // Tu codebook_mem
    input  wire                  cmp_done,          // Tu delta_detector
    input  wire                  any_dirty,         // Tu delta_detector
    input  wire [NUM_LANES-1:0]  lane_dirty,        // Tu delta_detector
    input  wire                  tx_done,           // Tu parallel_serial_tx

    // Lenh dieu khien gui toi cac khoi con
    output reg                   fetch_start,
    output reg  [PID_W-1:0]      fetch_pattern_id,
    output reg                   cmp_start,
    output reg                   tx_clk_req,        // Sang clk_gate_ctrl
    output reg                   tx_start,          // Sang parallel_serial_tx
    output reg                   state_commit,      // Sang codebook_mem (State Cache)
    output reg  [NUM_LANES-1:0]  commit_mask,

    // Tin hieu trang thai & ngo ra bao ve
    output reg                   oe_n,              // Active-Low Output Enable
    output wire                  busy,
    output reg                   done,
    output wire [2:0]            fsm_state
);

    localparam [2:0] S_IDLE    = 3'd0;
    localparam [2:0] S_FETCH   = 3'd1;
    localparam [2:0] S_COMPARE = 3'd2;
    localparam [2:0] S_TX_WAKE = 3'd3;
    localparam [2:0] S_SHIFT   = 3'd4;
    localparam [2:0] S_COMMIT  = 3'd5;
    localparam [2:0] S_DONE    = 3'd6;

    reg [2:0] state;

    assign busy      = (state != S_IDLE);
    assign fsm_state = state;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state            <= S_IDLE;
            fetch_start      <= 1'b0;
            fetch_pattern_id <= {PID_W{1'b0}};
            cmp_start        <= 1'b0;
            tx_clk_req       <= 1'b0;
            tx_start         <= 1'b0;
            state_commit     <= 1'b0;
            commit_mask      <= {NUM_LANES{1'b0}};
            oe_n             <= 1'b1;  // Tat ngo ra an toan khi Reset
            done             <= 1'b0;
        end else begin
            // Cap nhat dong bo tin hieu cho phep ngo ra
            oe_n <= ~oe_enable;

            // Mac dinh xoa cac xung dieu khien rong 1 chu ky
            fetch_start  <= 1'b0;
            cmp_start    <= 1'b0;
            tx_start     <= 1'b0;
            state_commit <= 1'b0;
            done         <= 1'b0;

            case (state)
                S_IDLE: begin
                    tx_clk_req <= 1'b0;
                    if (cfg_start) begin
                        if (cfg_mode == 1'b0) begin
                            fetch_pattern_id <= pattern_id;
                            fetch_start      <= 1'b1;
                            state            <= S_FETCH;
                        end else begin
                            // Direct Load: du lieu da nam san trong target_buf -> so sanh ngay
                            cmp_start <= 1'b1;
                            state     <= S_COMPARE;
                        end
                    end
                end

                S_FETCH: begin
                    if (fetch_done) begin
                        cmp_start <= 1'b1;
                        state     <= S_COMPARE;
                    end
                end

                S_COMPARE: begin
                    if (cmp_done) begin
                        if (any_dirty) begin
                            commit_mask <= lane_dirty;
                            tx_clk_req  <= 1'b1;  // Danh thuc xung nhip TX truoc 1 chu ky
                            state       <= S_TX_WAKE;
                        end else begin
                            // Khong kenh nao doi -> bo qua dich, giu clock TX tat hoan toan
                            done  <= 1'b1;
                            state <= S_DONE;
                        end
                    end
                end

                S_TX_WAKE: begin
                    // Xung clk_tx da on dinh -> phat xung khoi dong bo dich
                    tx_start <= 1'b1;
                    state    <= S_SHIFT;
                end

                S_SHIFT: begin
                    if (tx_done) begin
                        // Phan cung ngoai da chot xong -> cam ket State Cache
                        state_commit <= 1'b1;
                        state        <= S_COMMIT;
                    end
                end

                S_COMMIT: begin
                    // Ha yeu cau clock (clk_gate_ctrl tu giu them HOLD_CYCLES)
                    tx_clk_req <= 1'b0;
                    done       <= 1'b1;
                    state      <= S_DONE;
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

endmodule