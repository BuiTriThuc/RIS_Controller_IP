`timescale 1ns / 1ps

// ============================================================================
// Module      : host_if_spi
// Description : Giao tiep SPI Slave Mode 0 (CPOL=0, CPHA=0, MSB-first) lay mau
//               qua muc trong mien xung nhip he thong clk (khong loi CDC).
// Command Byte (Byte 0): [7:6] = OPCODE, [5:0] = ARG
//   2'b00 : CMD_LOAD_CODEBOOK  -> Nap nhanh pattern_id = ARG tu BRAM (1 byte)
//   2'b01 : CMD_DIRECT_LOAD    -> Nap truc tiep K*L bit du lieu roi kich hoat
//   2'b10 : CMD_WRITE_CODEBOOK -> Cap nhat dong slot pattern_id = ARG vao BRAM
//   2'b11 : CMD_CONFIG_CTRL    -> Cau hinh nong: ARG[0]=delta, ARG[1]=clkgate, ARG[2]=oe
// ============================================================================
module host_if_spi #(
    parameter integer NUM_LANES      = 16,
    parameter integer LANE_BITS      = 16,
    parameter integer CODEBOOK_DEPTH = 64,
    parameter integer PID_W          = (CODEBOOK_DEPTH > 1) ? $clog2(CODEBOOK_DEPTH) : 1,
    parameter integer LANE_IDX_W     = (NUM_LANES > 1)      ? $clog2(NUM_LANES)      : 1
)(
    input  wire                   clk,
    input  wire                   rst_n,

    // Chan giao tiep SPI Slave ngoai chip
    input  wire                   spi_sclk,
    input  wire                   spi_cs_n,
    input  wire                   spi_mosi,

    // Tin hieu kich hoat cau hinh mang RIS gui sang main_fsm
    output reg                    spi_cmd_start,
    output reg                    spi_cmd_mode,       // 0: Codebook, 1: Direct Load
    output reg  [PID_W-1:0]       spi_pattern_id,

    // Cong ghi truc tiep bo dem muc tieu (sang codebook_mem)
    output reg                    direct_wr_en,
    output reg  [LANE_IDX_W-1:0]  direct_lane_idx,
    output reg  [LANE_BITS-1:0]   direct_wr_data,

    // Cong ghi cap nhat dong bang Codebook BRAM (sang codebook_mem)
    output reg                    cb_wr_en,
    output reg  [PID_W-1:0]       cb_wr_pattern_id,
    output reg  [LANE_IDX_W-1:0]  cb_wr_lane_idx,
    output reg  [LANE_BITS-1:0]   cb_wr_data,
    output reg                    cb_wr_done,

    // Cong cau hinh che do hoat dong qua SPI
    output reg                    spi_cfg_valid,
    output reg                    spi_cfg_delta,
    output reg                    spi_cfg_clkgate,
    output reg                    spi_cfg_oe_en,

    output wire                   spi_busy
);

    localparam [1:0] CMD_LOAD_CODEBOOK  = 2'b00;
    localparam [1:0] CMD_DIRECT_LOAD    = 2'b01;
    localparam [1:0] CMD_WRITE_CODEBOOK = 2'b10;
    localparam [1:0] CMD_CONFIG_CTRL    = 2'b11;

    localparam [1:0] ST_CMD          = 2'd0;
    localparam [1:0] ST_PAYLOAD      = 2'd1;
    localparam [1:0] ST_DIRECT_TRIG  = 2'd2;
    localparam [1:0] ST_WAIT_CS_HIGH = 2'd3;

    localparam integer PBIT_W = (LANE_BITS > 1) ? $clog2(LANE_BITS) : 1;
    localparam [PBIT_W-1:0]     LAST_PBIT = LANE_BITS - 1;
    localparam [PBIT_W-1:0]     PBIT_ONE  = 1;
    localparam [LANE_IDX_W-1:0] LAST_LANE = NUM_LANES - 1;
    localparam [LANE_IDX_W-1:0] LANE_ONE  = 1;

    // ------------------------------------------------------------------------
    // 1. Dong bo hoa tin hieu SPI vao mien xung nhip clk (2-FF + phat hien canh)
    // ------------------------------------------------------------------------
    reg [2:0] sclk_sync;
    reg [1:0] csn_sync;
    reg [1:0] mosi_sync;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sclk_sync <= 3'b000;
            csn_sync  <= 2'b11;
            mosi_sync <= 2'b00;
        end else begin
            sclk_sync <= {sclk_sync[1:0], spi_sclk};
            csn_sync  <= {csn_sync[0],    spi_cs_n};
            mosi_sync <= {mosi_sync[0],   spi_mosi};
        end
    end

    wire cs_active = ~csn_sync[1];
    wire sclk_rise = (sclk_sync[2:1] == 2'b01);
    wire mosi_bit  = mosi_sync[1];

    assign spi_busy = cs_active;

    // ------------------------------------------------------------------------
    // 2. FSM giai ma lenh va thu du lieu tung kenh (MSB-first)
    // ------------------------------------------------------------------------
    reg [1:0]            state;
    reg [7:0]            cmd_shift;
    reg [2:0]            cmd_bit_cnt;
    reg                  payload_is_cb;
    reg [LANE_BITS-1:0]  lane_shift;
    reg [PBIT_W-1:0]     pbit_cnt;
    reg [LANE_IDX_W-1:0] lane_cnt;

    wire [7:0]           cmd_next  = {cmd_shift[6:0], mosi_bit};
    wire [LANE_BITS-1:0] lane_next = {lane_shift[LANE_BITS-2:0], mosi_bit};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state            <= ST_CMD;
            cmd_shift        <= 8'd0;
            cmd_bit_cnt      <= 3'd0;
            payload_is_cb    <= 1'b0;
            lane_shift       <= {LANE_BITS{1'b0}};
            pbit_cnt         <= {PBIT_W{1'b0}};
            lane_cnt         <= {LANE_IDX_W{1'b0}};
            spi_cmd_start    <= 1'b0;
            spi_cmd_mode     <= 1'b0;
            spi_pattern_id   <= {PID_W{1'b0}};
            direct_wr_en     <= 1'b0;
            direct_lane_idx  <= {LANE_IDX_W{1'b0}};
            direct_wr_data   <= {LANE_BITS{1'b0}};
            cb_wr_en         <= 1'b0;
            cb_wr_pattern_id <= {PID_W{1'b0}};
            cb_wr_lane_idx   <= {LANE_IDX_W{1'b0}};
            cb_wr_data       <= {LANE_BITS{1'b0}};
            cb_wr_done       <= 1'b0;
            spi_cfg_valid    <= 1'b0;
            spi_cfg_delta    <= 1'b1;
            spi_cfg_clkgate  <= 1'b1;
            spi_cfg_oe_en    <= 1'b1;
        end else begin
            // Mac dinh xoa cac xung dieu khien rong 1 chu ky
            spi_cmd_start <= 1'b0;
            direct_wr_en  <= 1'b0;
            cb_wr_en      <= 1'b0;
            cb_wr_done    <= 1'b0;
            spi_cfg_valid <= 1'b0;

            if (state == ST_DIRECT_TRIG) begin
                // Phat xung kich hoat Direct Load sau khi kenh cuoi da kip ghi vao target_buf
                spi_cmd_start <= 1'b1;
                spi_cmd_mode  <= 1'b1;
                state         <= cs_active ? ST_WAIT_CS_HIGH : ST_CMD;
            end else if (!cs_active) begin
                // Khi CS_N len cao -> ket thuc giao dich, san sang goi lenh moi
                state       <= ST_CMD;
                cmd_bit_cnt <= 3'd0;
                pbit_cnt    <= {PBIT_W{1'b0}};
                lane_cnt    <= {LANE_IDX_W{1'b0}};
            end else begin
                case (state)
                    ST_CMD: begin
                        if (sclk_rise) begin
                            cmd_shift <= cmd_next;
                            if (cmd_bit_cnt == 3'd7) begin
                                cmd_bit_cnt <= 3'd0;
                                case (cmd_next[7:6])
                                    CMD_LOAD_CODEBOOK: begin
                                        spi_pattern_id <= cmd_next[PID_W-1:0];
                                        spi_cmd_mode   <= 1'b0;
                                        spi_cmd_start  <= 1'b1;
                                        state          <= ST_WAIT_CS_HIGH;
                                    end

                                    CMD_DIRECT_LOAD: begin
                                        payload_is_cb <= 1'b0;
                                        pbit_cnt      <= {PBIT_W{1'b0}};
                                        lane_cnt      <= {LANE_IDX_W{1'b0}};
                                        state         <= ST_PAYLOAD;
                                    end

                                    CMD_WRITE_CODEBOOK: begin
                                        cb_wr_pattern_id <= cmd_next[PID_W-1:0];
                                        payload_is_cb    <= 1'b1;
                                        pbit_cnt         <= {PBIT_W{1'b0}};
                                        lane_cnt         <= {LANE_IDX_W{1'b0}};
                                        state            <= ST_PAYLOAD;
                                    end

                                    CMD_CONFIG_CTRL: begin
                                        spi_cfg_delta   <= cmd_next[0];
                                        spi_cfg_clkgate <= cmd_next[1];
                                        spi_cfg_oe_en   <= cmd_next[2];
                                        spi_cfg_valid   <= 1'b1;
                                        state           <= ST_WAIT_CS_HIGH;
                                    end
                                endcase
                            end else begin
                                cmd_bit_cnt <= cmd_bit_cnt + 3'd1;
                            end
                        end
                    end

                    ST_PAYLOAD: begin
                        if (sclk_rise) begin
                            lane_shift <= lane_next;
                            if (pbit_cnt == LAST_PBIT) begin
                                pbit_cnt <= {PBIT_W{1'b0}};
                                if (payload_is_cb) begin
                                    cb_wr_en       <= 1'b1;
                                    cb_wr_lane_idx <= lane_cnt;
                                    cb_wr_data     <= lane_next;
                                end else begin
                                    direct_wr_en    <= 1'b1;
                                    direct_lane_idx <= lane_cnt;
                                    direct_wr_data  <= lane_next;
                                end

                                if (lane_cnt == LAST_LANE) begin
                                    lane_cnt <= {LANE_IDX_W{1'b0}};
                                    if (payload_is_cb) begin
                                        cb_wr_done <= 1'b1;
                                        state      <= ST_WAIT_CS_HIGH;
                                    end else begin
                                        state <= ST_DIRECT_TRIG;
                                    end
                                end else begin
                                    lane_cnt <= lane_cnt + LANE_ONE;
                                end
                            end else begin
                                pbit_cnt <= pbit_cnt + PBIT_ONE;
                            end
                        end
                    end

                    ST_WAIT_CS_HIGH: begin
                        // Cho Host nha CS_N ve muc cao de dong bo khung truyen
                    end

                    default: begin
                        state <= ST_CMD;
                    end
                endcase
            end
        end
    end

endmodule