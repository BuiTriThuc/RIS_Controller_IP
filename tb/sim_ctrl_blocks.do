# Script chay mo phong tu dong 3 khoi clk_gate_ctrl, host_if_spi va main_fsm
if {[file exists work]} {
    vdel -lib work -all
}
vlib work
vmap work work

vlog -work work ../rtl/clk_gate_ctrl.v
vlog -work work ../rtl/host_if_spi.v
vlog -work work ../rtl/main_fsm.v
vlog -work work ./tb_ctrl_blocks.v

vsim -voptargs="+acc" work.tb_ctrl_blocks

add wave -divider "Test 1: Clock Gating Unit"
add wave -radix binary   /tb_ctrl_blocks/clk
add wave -radix binary   /tb_ctrl_blocks/cg_en_gating
add wave -radix binary   /tb_ctrl_blocks/cg_req
add wave -radix binary   /tb_ctrl_blocks/cg_clk_active
add wave -radix binary   /tb_ctrl_blocks/cg_clk_out

add wave -divider "Test 2: Host SPI Slave"
add wave -radix binary   /tb_ctrl_blocks/spi_cs_n
add wave -radix binary   /tb_ctrl_blocks/spi_sclk
add wave -radix binary   /tb_ctrl_blocks/spi_mosi
add wave -radix binary   /tb_ctrl_blocks/spi_cmd_start
add wave -radix binary   /tb_ctrl_blocks/spi_cmd_mode
add wave -radix unsigned /tb_ctrl_blocks/spi_pattern_id
add wave -radix binary   /tb_ctrl_blocks/direct_wr_en
add wave -radix unsigned /tb_ctrl_blocks/direct_lane_idx
add wave -radix hex      /tb_ctrl_blocks/direct_wr_data
add wave -radix binary   /tb_ctrl_blocks/cb_wr_en
add wave -radix binary   /tb_ctrl_blocks/cb_wr_done
add wave -radix binary   /tb_ctrl_blocks/spi_cfg_valid

add wave -divider "Test 3: Main FSM + Gated TX Clock"
add wave -radix binary   /tb_ctrl_blocks/fsm_cfg_start
add wave -radix binary   /tb_ctrl_blocks/fsm_cfg_mode
add wave -radix unsigned /tb_ctrl_blocks/fsm_state
add wave -radix binary   /tb_ctrl_blocks/fsm_fetch_start
add wave -radix binary   /tb_ctrl_blocks/fsm_cmp_start
add wave -radix binary   /tb_ctrl_blocks/fsm_tx_clk_req
add wave -radix binary   /tb_ctrl_blocks/fsm_clk_tx
add wave -radix binary   /tb_ctrl_blocks/fsm_tx_start
add wave -radix binary   /tb_ctrl_blocks/fsm_state_commit
add wave -radix hex      /tb_ctrl_blocks/fsm_commit_mask
add wave -radix binary   /tb_ctrl_blocks/fsm_done

run -all
wave zoom full