// Сделано model/fft_model.py, руками не править. {cos, -sin}(pi*a/2^LOGD), 1.0 = 65536
`ifdef MODEL_TECH
`define SIM_ROM
`endif
`ifdef __ICARUS__
`define SIM_ROM
`endif
module rom_tw #(parameter LOGD = 12)(input clk, input [LOGD-1:0] a, output reg [35:0] q);
reg [35:0] rom [0:(1<<LOGD)-1];
always @(posedge clk) q <= rom[a];
generate
if (LOGD == 1) begin : t1
`ifdef SIM_ROM
    initial $readmemh("../rtl/rom_tw_1.hex", rom);
`else
    initial $readmemh("rtl/rom_tw_1.hex", rom);
`endif
end
else if (LOGD == 2) begin : t2
`ifdef SIM_ROM
    initial $readmemh("../rtl/rom_tw_2.hex", rom);
`else
    initial $readmemh("rtl/rom_tw_2.hex", rom);
`endif
end
else if (LOGD == 3) begin : t3
`ifdef SIM_ROM
    initial $readmemh("../rtl/rom_tw_3.hex", rom);
`else
    initial $readmemh("rtl/rom_tw_3.hex", rom);
`endif
end
else if (LOGD == 4) begin : t4
`ifdef SIM_ROM
    initial $readmemh("../rtl/rom_tw_4.hex", rom);
`else
    initial $readmemh("rtl/rom_tw_4.hex", rom);
`endif
end
else if (LOGD == 5) begin : t5
`ifdef SIM_ROM
    initial $readmemh("../rtl/rom_tw_5.hex", rom);
`else
    initial $readmemh("rtl/rom_tw_5.hex", rom);
`endif
end
else if (LOGD == 6) begin : t6
`ifdef SIM_ROM
    initial $readmemh("../rtl/rom_tw_6.hex", rom);
`else
    initial $readmemh("rtl/rom_tw_6.hex", rom);
`endif
end
else if (LOGD == 7) begin : t7
`ifdef SIM_ROM
    initial $readmemh("../rtl/rom_tw_7.hex", rom);
`else
    initial $readmemh("rtl/rom_tw_7.hex", rom);
`endif
end
else if (LOGD == 8) begin : t8
`ifdef SIM_ROM
    initial $readmemh("../rtl/rom_tw_8.hex", rom);
`else
    initial $readmemh("rtl/rom_tw_8.hex", rom);
`endif
end
else if (LOGD == 9) begin : t9
`ifdef SIM_ROM
    initial $readmemh("../rtl/rom_tw_9.hex", rom);
`else
    initial $readmemh("rtl/rom_tw_9.hex", rom);
`endif
end
else if (LOGD == 10) begin : t10
`ifdef SIM_ROM
    initial $readmemh("../rtl/rom_tw_10.hex", rom);
`else
    initial $readmemh("rtl/rom_tw_10.hex", rom);
`endif
end
else if (LOGD == 11) begin : t11
`ifdef SIM_ROM
    initial $readmemh("../rtl/rom_tw_11.hex", rom);
`else
    initial $readmemh("rtl/rom_tw_11.hex", rom);
`endif
end
else if (LOGD == 12) begin : t12
`ifdef SIM_ROM
    initial $readmemh("../rtl/rom_tw_12.hex", rom);
`else
    initial $readmemh("rtl/rom_tw_12.hex", rom);
`endif
end
endgenerate
endmodule
