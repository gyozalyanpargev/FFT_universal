# ModelSim: do run.do N, где N = 1024, 2048, 4096 или 8192
onbreak {resume}
if {[file exists work]} {catch {vdel -all}}
vlib work
vlog ../rtl/rom_hann.v
vlog ../rtl/rom_tw.v
vlog ../rtl/fft_stage.v
vlog ../rtl/fft_split.v
vlog ../rtl/fft_core.v
vlog tb_fft.v
set L [expr {int(log($1)/log(2) + 0.5)}]
vsim -gLOGN=$L work.tb_fft
catch {
  add wave clk rst in_valid win_on
  add wave -format Analog-Step -height 90 -min -32768 -max 32767 -radix decimal x0
  add wave out_valid out_sop
  add wave -radix unsigned out_k
  add wave -format Analog-Step -height 140 -min -140 -max 10 level_db
  add wave -radix decimal out_re out_im
  add wave -radix decimal got bad
}
run -all
catch {wave zoom full}
