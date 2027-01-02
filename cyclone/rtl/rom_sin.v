// Сделано model/fft_model.py, руками не править. Четверть синуса во весь размах
`ifdef MODEL_TECH
`define SIM_ROM
`endif
`ifdef __ICARUS__
`define SIM_ROM
`endif
module rom_sin (input clk, input [9:0] a, output reg [14:0] q);
reg [14:0] rom [0:1023];
always @(posedge clk) q <= rom[a];
`ifdef SIM_ROM
    initial $readmemb("../rtl/rom_sin.bin", rom);
`else
    initial $readmemb("rtl/rom_sin.bin", rom);
`endif
endmodule
