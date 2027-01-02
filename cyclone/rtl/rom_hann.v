// Сделано model/fft_model.py, руками не править. Окно Ханна на 8192 точки, 1.0 = 131072.
// В таблице половина окна, вторая половина такая же, но в обратном порядке. q = {w[i0], w[i1]} через 2 такта.
`ifdef MODEL_TECH
`define SIM_ROM
`endif
`ifdef __ICARUS__
`define SIM_ROM
`endif
module rom_hann (input clk, input [12:0] i0, i1, output [35:0] q);
reg [17:0] rom [0:4095];
reg [11:0] j0, j1;
reg [17:0] q0, q1;
reg        m0, m1, c0, c1;                  // m = ровно середина окна, там 1.0
always @(posedge clk) begin
    j0 <= i0[12] ? 12'd0 - i0[11:0] : i0[11:0];
    j1 <= i1[12] ? 12'd0 - i1[11:0] : i1[11:0];
    m0 <= (i0 == 13'd4096);   m1 <= (i1 == 13'd4096);
    q0 <= rom[j0];            q1 <= rom[j1];
    c0 <= m0;                 c1 <= m1;
end
assign q = {c0 ? 18'd131072 : q0, c1 ? 18'd131072 : q1};
`ifdef SIM_ROM
    initial $readmemb("../rtl/rom_hann.bin", rom);
`else
    initial $readmemb("rtl/rom_hann.bin", rom);
`endif
endmodule
