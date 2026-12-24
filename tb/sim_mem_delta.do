# Script chay mo phong tu dong codebook_mem va delta_detector tren Questa
if {[file exists work]} {
    vdel -lib work -all
}
vlib work
vmap work work

vlog -work work ../rtl/codebook_mem.v
vlog -work work ../rtl/delta_detector.v
vlog -work work ./tb_mem_delta.v

vsim -voptargs="+acc" work.tb_mem_delta

add wave -divider "System & Fetch Control"
add wave -radix binary   /tb_mem_delta/clk
add wave -radix binary   /tb_mem_delta/rst_n
add wave -radix binary   /tb_mem_delta/fetch_start
add wave -radix unsigned /tb_mem_delta/pattern_id
add wave -radix binary   /tb_mem_delta/fetch_busy
add wave -radix binary   /tb_mem_delta/fetch_done

add wave -divider "M10K BRAM Pipeline"
add wave -radix unsigned /tb_mem_delta/u_mem/rd_addr
add wave -radix hex      /tb_mem_delta/u_mem/cb_rd_data
add wave -radix binary   /tb_mem_delta/u_mem/rd_valid

add wave -divider "Delta Detector Outputs"
add wave -radix binary   /tb_mem_delta/en_delta_update
add wave -radix binary   /tb_mem_delta/cmp_start
add wave -radix binary   /tb_mem_delta/cmp_done
add wave -radix hex      /tb_mem_delta/lane_dirty
add wave -radix unsigned /tb_mem_delta/dirty_count
add wave -radix binary   /tb_mem_delta/any_dirty

add wave -divider "State Cache Commit"
add wave -radix binary   /tb_mem_delta/state_commit
add wave -radix hex      /tb_mem_delta/commit_mask

run -all
wave zoom full