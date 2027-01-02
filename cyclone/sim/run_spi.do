# ModelSim: do run_spi.do
onbreak {resume}
if {[file exists work]} {catch {vdel -all}}
vlib work
vlog ../rtl/rom_hann.v
vlog ../rtl/rom_tw.v
vlog ../rtl/rom_sin.v
vlog ../rtl/fft_stage.v
vlog ../rtl/fft_split.v
vlog ../rtl/fft_core.v
vlog ../rtl/fft_peak.v
vlog ../rtl/fft_avg.v
vlog ../rtl/spi_out.v
vlog ../rtl/test_gen.v
vlog ../rtl/reset_sync.v
vlog ../rtl/input_mux.v
vlog ../rtl/control.v
vlog ../rtl/fft_spi_top.v
vlog tb_spi.v
vsim work.tb_spi
catch {
  add wave -format Analog-Step -height 140 -min 0 -max 65 freq_mhz
  add wave drdy cs sck mosi miso
  add wave -radix unsigned frame
}
run -all
catch {wave zoom full}
