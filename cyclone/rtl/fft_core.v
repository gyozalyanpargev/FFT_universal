// FFT для АЦП 200 МГц, 16 бит. Размер N = 2^logn меняется на ходу: 1024, 2048, 4096, 8192.
// Менять logn можно только при rst = 1. Такт 100 МГц, два отсчёта за такт.
//   logn    точек   бин         кадр
//    10     1024    195.31 кГц   5.12 мкс
//    11     2048     97.66 кГц  10.24 мкс
//    12     4096     48.83 кГц  20.48 мкс
//    13     8192     24.41 кГц  40.96 мкс
//   x0 = отсчёт 2n, x1 = отсчёт 2n+1. Кадр = N/2 тактов с in_valid.
//   Выход: N/2 бинов подряд, out_k = номер бина.
//   Масштаб: выход = FFT * 128 / N. Синус с амплитудой A в центре бина даёт
//   32*A с окном Ханна и 64*A без окна, при любом размере.
module fft_core #(parameter W = 24)(
    input                 clk,
    input                 rst,         // синхронный, активная 1
    input  [3:0]          logn,        // 10..13
    input                 win_on,      // 1 = окно Ханна, 0 = без окна
    input                 in_valid,
    input  signed [15:0]  x0, x1,
    output                out_valid,
    output                out_sop,
    output [11:0]         out_k,
    output signed [W-1:0] out_re, out_im
);
    reg [1:0]  sh;                     // во сколько раз (2^sh) размер меньше 8192
    reg [11:0] last;                   // последний такт кадра и последний бин
    always @(posedge clk) begin
        sh   <= 2'd1 - logn[1:0];          // 13 - logn
        last <= 12'hFFF >> sh;
    end

    // ---- окно: таблица на 8192 точки, для меньших размеров берём её через 2, 4, 8 ----
    reg  [11:0] n;                     // место в кадре, 0..N/2-1
    wire [35:0] wq;
    rom_hann win (.clk(clk), .i0({n, 1'b0} << sh), .i1({n, 1'b1} << sh), .q(wq));

    reg signed [15:0]  a0, a1, b0, b1, c0, c1;
    reg signed [18:0]  w0, w1;
    reg signed [34:0]  p0, p1;
    reg signed [W-1:0] z_re, z_im;
    reg                on1, on2;
    reg [4:0]          v;
    wire signed [34:0] r0 = p0 + 512;
    wire signed [34:0] r1 = p1 + 512;
    always @(posedge clk) begin
        if (rst) n <= 0;
        else if (in_valid) n <= (n == last) ? 12'd0 : n + 1'b1;
        a0 <= x0;  a1 <= x1;  on1 <= win_on;
        b0 <= a0;  b1 <= a1;  on2 <= on1;
        c0 <= b0;  c1 <= b1;
        w0 <= on2 ? {1'b0, wq[35:18]} : 19'sd131072;
        w1 <= on2 ? {1'b0, wq[17:0]}  : 19'sd131072;
        p0 <= c0 * w0;
        p1 <= c1 * w1;
        z_re <= r0[33:10];
        z_im <= r1[33:10];
        v <= rst ? 5'd0 : {v[3:0], in_valid};
    end

    // ---- 12 ступеней, D = 2048, 1024, ... 2, 1. Меньшим размерам первые не нужны:
    //      данные заходят сразу в ступень D = N/4 ----
    wire [12:0]         sv;            // sv[d] = выход ступени d, sv[12] не используется
    wire signed [W-1:0] re [0:12];
    wire signed [W-1:0] im [0:12];
    assign sv[12] = 1'b0;
    assign re[12] = 0;
    assign im[12] = 0;
    genvar s;
    generate
        for (s = 0; s < 12; s = s + 1) begin : st
            localparam d = 11 - s;
            wire                iv;
            wire signed [W-1:0] ir, ii;
            if (d >= 8) begin : enter
                reg                first, qv;
                reg signed [W-1:0] qr, qi;
                always @(posedge clk) begin
                    first <= (logn == d + 2);
                    qv <= (first ? v[4] : sv[d+1]) & ~rst;
                    qr <= first ? z_re : re[d+1];
                    qi <= first ? z_im : im[d+1];
                end
                assign iv = qv;  assign ir = qr;  assign ii = qi;
            end else begin : pass
                assign iv = sv[d+1];  assign ir = re[d+1];  assign ii = im[d+1];
            end
            fft_stage #(.LOGD(d), .W(W)) u (
                .clk(clk), .rst(rst),
                .in_valid(iv),     .in_re(ir),     .in_im(ii),
                .out_valid(sv[d]), .out_re(re[d]), .out_im(im[d]));
        end
    endgenerate

    // ---- из N/2 комплексных точек в N/2 бинов настоящего сигнала ----
    fft_split #(.W(W)) split (
        .clk(clk), .rst(rst), .sh(sh), .last(last),
        .in_valid(sv[0]), .in_re(re[0]), .in_im(im[0]),
        .out_valid(out_valid), .out_sop(out_sop), .out_k(out_k),
        .out_re(out_re), .out_im(out_im));
endmodule
