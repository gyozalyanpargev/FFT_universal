// Сделано из схемы fft_sch.bdf, руками не править. Нужен только для ModelSim: он не читает .bdf
module fft_spi_top (
    input clk,
    input rst_n,
    input adc_valid,
    input [15:0] adc_x0,
    input [15:0] adc_x1,
    input spi_sck,
    input spi_cs_n,
    input spi_mosi,
    output drdy,
    output spi_miso
);
wire w_clk;
wire w_rst_n;
wire w_rst;
wire w_core_rst;
wire [1:0] w_shape;
wire [39:0] w_gen_f0;
wire [39:0] w_gen_step;
wire [17:0] w_gen_len;
wire [14:0] w_gen_amp;
wire w_gen_valid;
wire [15:0] w_gen_x0;
wire [15:0] w_gen_x1;
wire w_src_gen;
wire w_adc_valid;
wire [15:0] w_adc_x0;
wire [15:0] w_adc_x1;
wire w_win_on;
wire w_x_valid;
wire [15:0] w_x0;
wire [15:0] w_x1;
wire w_overload;
wire [3:0] w_logn;
wire w_f_valid;
wire w_f_sop;
wire [11:0] w_f_k;
wire [23:0] w_f_re;
wire [23:0] w_f_im;
wire [11:0] w_bin_lo;
wire [11:0] w_bin_hi;
wire [23:0] w_threshold;
wire w_rec_valid;
wire [63:0] w_rec;
wire w_p_valid;
wire [11:0] w_p_k;
wire [47:0] w_p;
wire [3:0] w_avg_log2;
wire w_s_valid;
wire [11:0] w_s_k;
wire [15:0] w_s_d;
wire [63:0] w_status;
wire w_spi_sck;
wire w_spi_cs_n;
wire w_spi_mosi;
wire w_drdy;
wire w_rx_tgl;
wire [9:0] w_rx_idx;
wire [7:0] w_rx_byte;
wire w_spi_miso;
assign w_clk=clk;
assign w_rst_n=rst_n;
assign w_adc_valid=adc_valid;
assign w_adc_x0=adc_x0;
assign w_adc_x1=adc_x1;
assign w_spi_sck=spi_sck;
assign w_spi_cs_n=spi_cs_n;
assign w_spi_mosi=spi_mosi;
assign drdy=w_drdy;
assign spi_miso=w_spi_miso;
reset_sync rstgen (
    .clk(w_clk),
    .rst_n(w_rst_n),
    .rst(w_rst));
test_gen gen (
    .clk(w_clk),
    .rst(w_core_rst),
    .shape(w_shape),
    .f0(w_gen_f0),
    .step(w_gen_step),
    .len(w_gen_len),
    .amp(w_gen_amp),
    .out_valid(w_gen_valid),
    .x0(w_gen_x0),
    .x1(w_gen_x1));
input_mux mux (
    .clk(w_clk),
    .rst(w_core_rst),
    .gen_valid(w_gen_valid),
    .gen_x0(w_gen_x0),
    .gen_x1(w_gen_x1),
    .src_gen(w_src_gen),
    .adc_valid(w_adc_valid),
    .adc_x0(w_adc_x0),
    .adc_x1(w_adc_x1),
    .win_on(w_win_on),
    .out_valid(w_x_valid),
    .x0(w_x0),
    .x1(w_x1),
    .overload(w_overload));
fft_core fft (
    .clk(w_clk),
    .rst(w_core_rst),
    .logn(w_logn),
    .win_on(w_win_on),
    .in_valid(w_x_valid),
    .x0(w_x0),
    .x1(w_x1),
    .out_valid(w_f_valid),
    .out_sop(w_f_sop),
    .out_k(w_f_k),
    .out_re(w_f_re),
    .out_im(w_f_im));
fft_peak peak (
    .clk(w_clk),
    .rst(w_core_rst),
    .logn(w_logn),
    .in_valid(w_f_valid),
    .in_sop(w_f_sop),
    .in_k(w_f_k),
    .in_re(w_f_re),
    .in_im(w_f_im),
    .bin_lo(w_bin_lo),
    .bin_hi(w_bin_hi),
    .threshold(w_threshold),
    .rec_valid(w_rec_valid),
    .rec(w_rec),
    .p_valid(w_p_valid),
    .p_k(w_p_k),
    .p(w_p));
fft_avg avg (
    .clk(w_clk),
    .rst(w_core_rst),
    .p_valid(w_p_valid),
    .p_k(w_p_k),
    .p(w_p),
    .avg_log2(w_avg_log2),
    .logn(w_logn),
    .o_valid(w_s_valid),
    .o_k(w_s_k),
    .o_d(w_s_d));
spi_out spi (
    .clk(w_clk),
    .rst(w_core_rst),
    .rec_valid(w_rec_valid),
    .rec(w_rec),
    .s_valid(w_s_valid),
    .s_k(w_s_k),
    .s_d(w_s_d),
    .status(w_status),
    .logn(w_logn),
    .spi_sck(w_spi_sck),
    .spi_cs_n(w_spi_cs_n),
    .spi_mosi(w_spi_mosi),
    .drdy(w_drdy),
    .rx_tgl(w_rx_tgl),
    .rx_idx(w_rx_idx),
    .rx_byte(w_rx_byte),
    .spi_miso(w_spi_miso));
control ctl (
    .clk(w_clk),
    .rst(w_rst),
    .rx_tgl(w_rx_tgl),
    .rx_idx(w_rx_idx),
    .rx_byte(w_rx_byte),
    .spi_cs_n(w_spi_cs_n),
    .adc_valid(w_adc_valid),
    .overload(w_overload),
    .rec_valid(w_rec_valid),
    .core_rst(w_core_rst),
    .src_gen(w_src_gen),
    .shape(w_shape),
    .gen_f0(w_gen_f0),
    .gen_step(w_gen_step),
    .gen_len(w_gen_len),
    .gen_amp(w_gen_amp),
    .bin_lo(w_bin_lo),
    .bin_hi(w_bin_hi),
    .threshold(w_threshold),
    .avg_log2(w_avg_log2),
    .logn(w_logn),
    .status(w_status));
endmodule
