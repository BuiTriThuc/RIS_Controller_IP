`timescale 1ns / 1ps

// ============================================================================
// Module      : clk_gate_ctrl
// Description : Khoi quan ly Clock Gating chuan FPGA Cyclone V (su dung chan
//               LAB-wide Clock Enable dong bo tren cung 1 cay xung toan cuc
//               de triet tieu clock skew va vi pham Hold Time).
// ============================================================================
module clk_gate_ctrl #(
    parameter integer HOLD_CYCLES = 2   // So chu ky giu enable sau khi clk_req ha ve 0
)(
    input  wire clk_in,                 // Xung nhip he thong goc (50 MHz)
    input  wire rst_n,                  // Reset tich cuc muc thap
    input  wire en_clk_gating,          // 1: Bat Clock Gating, 0: Luon cho phep (Baseline)
    input  wire clk_req,                // Yeu cau kich hoat tu main_fsm
    output reg  clk_en_out,             // Tin hieu Clock Enable dong bo (chot FF, 0 glitch)
    output wire clk_active              // Tin hieu giam sat trang thai hoat dong
);

    wire hold_active;

    generate
        if (HOLD_CYCLES <= 1) begin : gen_hold_1
            reg hold_reg;
            always @(posedge clk_in or negedge rst_n) begin
                if (!rst_n)
                    hold_reg <= 1'b0;
                else
                    hold_reg <= clk_req;
            end
            assign hold_active = hold_reg;
        end else begin : gen_hold_n
            reg [HOLD_CYCLES-1:0] hold_pipe;
            always @(posedge clk_in or negedge rst_n) begin
                if (!rst_n)
                    hold_pipe <= {HOLD_CYCLES{1'b0}};
                else
                    hold_pipe <= {hold_pipe[HOLD_CYCLES-2:0], clk_req};
            end
            assign hold_active = |hold_pipe;
        end
    endgenerate

    // Chot ngo ra bang Flip-Flop de toi uu do tre fanout toi mang LAB Clock Enable
    always @(posedge clk_in or negedge rst_n) begin
        if (!rst_n) begin
            clk_en_out <= 1'b0;
        end else begin
            clk_en_out <= (!en_clk_gating) || clk_req || hold_active;
        end
    end

    assign clk_active = clk_en_out;

endmodule