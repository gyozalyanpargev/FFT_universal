// Переключатель входа: src_gen = 1 встроенный генератор, 0 = АЦП. Окно Ханна всегда включено.
// overload = 1: отсчёт упёрся в край шкалы АЦП.
module input_mux (
    input                    clk, rst, src_gen,
    input                    gen_valid,
    input  signed [15:0]     gen_x0, gen_x1,
    input                    adc_valid,
    input  signed [15:0]     adc_x0, adc_x1,
    output                   win_on,
    output reg               out_valid,
    output reg signed [15:0] x0, x1,
    output reg               overload
);
    assign win_on = 1'b1;
    wire e0 = (x0 == 16'sh7FFF) | (x0 == 16'sh8000);
    wire e1 = (x1 == 16'sh7FFF) | (x1 == 16'sh8000);
    always @(posedge clk) begin
        out_valid <= (src_gen ? gen_valid : adc_valid) & ~rst;
        x0 <= src_gen ? gen_x0 : adc_x0;
        x1 <= src_gen ? gen_x1 : adc_x1;
        overload <= out_valid & (e0 | e1) & ~rst;
    end
endmodule
