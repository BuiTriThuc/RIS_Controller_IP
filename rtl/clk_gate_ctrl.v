`timescale 1ns / 1ps

// ============================================================================
// Module      : clk_gate_ctrl
// Description : Khoi dieu khien Clock Gating chong nhieu (glitch-free) cho
//               khoi truyen dan parallel_serial_tx.
//               - Khi tong hop tren Quartus (Cyclone V): dung truc tiep khoi
//                 phan cung cyclonev_clkena (dong bo canh xuong).
//               - Khi mo phong tren Questa: dung mo hinh hanh vi tuong duong.
// ============================================================================
module clk_gate_ctrl #(
    parameter integer HOLD_CYCLES = 2   // So chu ky giu clock sau khi clk_req ha ve 0
)(
    input  wire clk_in,                 // Xung nhip he thong goc (50 MHz)
    input  wire rst_n,                  // Reset tich cuc muc thap
    input  wire en_clk_gating,          // 1: Bat Clock Gating, 0: Luon cap xung (Baseline)
    input  wire clk_req,                // Yeu cau cap xung tu main_fsm
    output wire clk_out,                // Xung nhip da cong hoa cap cho parallel_serial_tx
    output wire clk_active              // Tin hieu giam sat trang thai cho phep clock
);

    // Thanh ghi duoi (tail hold) dam bao khoi con kip quay ve S_IDLE truoc khi tat xung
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

    // Tin hieu cho phep hieu dung truoc khi dua vao phan tu chot canh xuong
    wire ena_eff = (!en_clk_gating) || clk_req || hold_active;

`ifdef ALTERA_RESERVED_QIS
    // Khoi phan cung Global Clock Control Block chuyen dung cua Intel Cyclone V
    wire ena_out_unused;
    cyclonev_clkena #(
        .clock_type            ("Global Clock"),
        .ena_register_mode     ("falling edge"),
        .ena_register_power_up ("low")
    ) u_cyclonev_clkena (
        .inclk  (clk_in),
        .ena    (ena_eff),
        .enaout (ena_out_unused),
        .outclk (clk_out)
    );
    assign clk_active = ena_eff;
`else
    // Mo hinh hanh vi dong bo canh xuong (chong glitch, khop cyclonev_clkena)
    reg ena_latched;
    initial ena_latched = 1'b0;

    always @(negedge clk_in) begin
        ena_latched <= ena_eff;
    end

    assign clk_out    = clk_in & ena_latched;
    assign clk_active = ena_latched;
`endif

endmodule