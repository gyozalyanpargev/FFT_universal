// Обратная перестановка бит + разделение: из комплексного FFT на N/2 точек получает
// N/2 бинов настоящего FFT на N точек. X[k] = (E[k] + W^k * O[k]) / 2, k = 0..N/2-1.
module fft_split #(parameter W = 24)(
    input                     clk,
    input                     rst,
    input      [1:0]          sh,            // N = 8192 / 2^sh
    input      [11:0]         last,          // N/2 - 1
    input                     in_valid,
    input  signed [W-1:0]     in_re, in_im,
    output reg                out_valid,
    output reg                out_sop,       // первый бин кадра
    output reg [11:0]         out_k,         // номер бина
    output reg signed [W-1:0] out_re, out_im
);
    // две половины памяти: одну пишем, другую читаем; две копии, чтобы читать k и N/2-k сразу
    (* ramstyle = "M10K, no_rw_check" *) reg [2*W-1:0] mem_a [0:8191];
    (* ramstyle = "M10K, no_rw_check" *) reg [2*W-1:0] mem_b [0:8191];

    reg  [11:0] wc;
    reg         wb;
    wire [11:0] wr12;
    wire [11:0] wr = wr12 >> sh;             // перевёрнутый номер, у малых N он короче
    genvar g;
    generate for (g = 0; g < 12; g = g + 1) begin : rev assign wr12[g] = wc[11-g]; end endgenerate

    reg        run, rb;
    reg  [11:0] rk, tk;                      // номер бина и адрес в таблице W (она на 8192)
    wire [11:0] rm   = (12'd0 - rk) & last;
    wire        full = in_valid & (wc == last);

    always @(posedge clk)
        if (rst) begin
            wc <= 0; wb <= 0; run <= 0; rb <= 0; rk <= 0; tk <= 0;
        end else begin
            if (in_valid) wc <= (wc == last) ? 12'd0 : wc + 1'b1;
            if (run) begin rk <= rk + 1'b1; tk <= tk + (12'd1 << sh); end
            if (full) begin
                wb <= ~wb; rb <= wb; run <= 1'b1; rk <= 0; tk <= 0;
            end else if (run && rk == last)
                run <= 1'b0;
        end

    reg signed [W-1:0] m_re, m_im, n_re, n_im;       // чтение памяти
    reg signed [W-1:0] a_re, a_im, b_re, b_im;       // и ещё регистр после неё
    always @(posedge clk) begin
        if (in_valid) begin
            mem_a[{wb, wr}] <= {in_re, in_im};
            mem_b[{wb, wr}] <= {in_re, in_im};
        end
        {m_re, m_im} <= mem_a[{rb, rk}];
        {n_re, n_im} <= mem_b[{rb, rm}];
        a_re <= m_re;  a_im <= m_im;
        b_re <= n_re;  b_im <= n_im;
    end

    wire [35:0] tq;
    rom_tw #(.LOGD(12)) rom (.clk(clk), .a(tk), .q(tq));

    reg [35:0]          tq2;
    reg signed [W:0]    e_re, e_im, o_re, o_im;      // чётная и нечётная части
    reg signed [W:0]    e3_re, e3_im;
    reg signed [W+1:0]  e4_re, e4_im;
    reg signed [17:0]   t_re, t_im;
    reg signed [W+18:0] p0, p1, p2, p3;
    reg signed [W+19:0] q_re, q_im;
    wire signed [W+20:0] x_re = $signed({e4_re, 16'd0}) + q_re;
    wire signed [W+20:0] x_im = $signed({e4_im, 16'd0}) + q_im;

    localparam signed [W+1:0] HALF = {{W{1'b0}}, 2'b10};     // 2 * 65536 = половина для округления
    reg [4:0]   v;
    reg [11:0]  k1, k2, k3, k4, k5;
    always @(posedge clk) begin
        tq2  <= tq;
        e_re <= a_re + b_re;   e_im <= a_im - b_im;
        o_re <= a_im + b_im;   o_im <= b_re - a_re;
        t_re <= tq2[35:18];    t_im <= tq2[17:0];
        e3_re <= e_re;         e3_im <= e_im;
        p0 <= o_re * t_re;     p1 <= o_im * t_im;
        p2 <= o_re * t_im;     p3 <= o_im * t_re;
        e4_re <= e3_re + HALF; e4_im <= e3_im + HALF;
        q_re <= p0 - p1;       q_im <= p2 + p3;
        out_re <= x_re[W+17:18];
        out_im <= x_im[W+17:18];
        k1 <= rk;  k2 <= k1;  k3 <= k2;  k4 <= k3;  k5 <= k4;  out_k <= k5;
        v <= rst ? 5'd0 : {v[3:0], run};
        out_valid <= v[4] & ~rst;
        out_sop   <= v[4] & ~rst & (k5 == 0);
    end
endmodule
