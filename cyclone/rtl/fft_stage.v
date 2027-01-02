// Одна ступень FFT (radix-2, DIF, одна линия задержки). D = 2048,1024,...,1.
// За такт с in_valid принимает одну комплексную точку. Каждая ступень делит на 2.
// Паузы в in_valid разрешены.
module fft_stage #(
    parameter LOGD = 8,             // D = 2**LOGD
    parameter W    = 24
)(
    input                     clk,
    input                     rst,
    input                     in_valid,
    input  signed [W-1:0]     in_re, in_im,
    output                    out_valid,
    output signed [W-1:0]     out_re, out_im
);
    localparam D = 1 << LOGD;

    reg  [LOGD:0] cnt;              // старший бит: 0 = заполнение, 1 = бабочка
    reg           primed;           // линия задержки уже полна
    wire          bf  = cnt[LOGD];

    always @(posedge clk)
        if (rst) begin
            cnt    <= 0;
            primed <= 1'b0;
        end else if (in_valid) begin
            cnt <= cnt + 1'b1;
            if (cnt == D - 1) primed <= 1'b1;
        end

    // ---- линия задержки на D точек ----
    wire signed [W-1:0] d_re, d_im;
    wire signed [W-1:0] w_re, w_im;

    generate
        if (LOGD >= 4) begin : g_ram                // блочная память
            (* ramstyle = "no_rw_check" *) reg [2*W-1:0] mem [0:D-1];
            reg [2*W-1:0] rd, rd2;                  // два такта на чтение: читаем заранее
            wire [LOGD-1:0] wa = cnt[LOGD-1:0];
            wire [LOGD-1:0] ra = wa + 2'd2;
            always @(posedge clk)
                if (in_valid) begin
                    mem[wa] <= {w_re, w_im};
                    rd      <= mem[ra];
                    rd2     <= rd;
                end
            assign {d_re, d_im} = rd2;
        end else begin : g_reg                      // короткая линия на регистрах
            reg [2*W-1:0] sh [0:D-1];
            integer i;
            always @(posedge clk)
                if (in_valid) begin
                    sh[0] <= {w_re, w_im};
                    for (i = 1; i < D; i = i + 1) sh[i] <= sh[i-1];
                end
            assign {d_re, d_im} = sh[D-1];
        end
    endgenerate

    // ---- бабочка: сумма и разность, деление на 2 с округлением ----
    localparam signed [W:0] ONE = {{W{1'b0}}, 1'b1};
    wire signed [W:0] s_re = d_re + in_re + ONE;
    wire signed [W:0] s_im = d_im + in_im + ONE;
    wire signed [W:0] m_re = d_re - in_re + ONE;
    wire signed [W:0] m_im = d_im - in_im + ONE;

    assign w_re = bf ? m_re[W:1] : in_re;
    assign w_im = bf ? m_im[W:1] : in_im;

    reg signed [W-1:0] a1_re, a1_im;
    reg                bf1, v1;
    always @(posedge clk) begin
        a1_re <= bf ? s_re[W:1] : d_re;
        a1_im <= bf ? s_im[W:1] : d_im;
        bf1   <= bf;
        v1    <= in_valid & (bf | primed) & ~rst;
    end

    generate
        if (LOGD == 0) begin : g_last               // последняя ступень: умножать не на что
            assign out_valid = v1;
            assign out_re    = a1_re;
            assign out_im    = a1_im;
        end else begin : g_mul
            wire [35:0] tq;
            rom_tw #(.LOGD(LOGD)) rom (.clk(clk), .a(cnt[LOGD-1:0]), .q(tq));

            reg signed [W-1:0]  a2_re, a2_im;
            reg signed [17:0]   t_re, t_im;
            reg signed [W+17:0] p0, p1, p2, p3;
            reg signed [W-1:0]  o_re, o_im;
            reg                 v2, v3, v4;
            wire signed [W+18:0] q_re = p0 - p1 + 32768;
            wire signed [W+18:0] q_im = p2 + p3 + 32768;
            always @(posedge clk) begin
                a2_re <= a1_re;
                a2_im <= a1_im;
                t_re  <= bf1 ? 18'sd65536 : tq[35:18];  // суммы идут через умножитель на 1.0
                t_im  <= bf1 ? 18'sd0     : tq[17:0];
                p0 <= a2_re * t_re;  p1 <= a2_im * t_im;
                p2 <= a2_re * t_im;  p3 <= a2_im * t_re;
                o_re <= q_re[W+15:16];
                o_im <= q_im[W+15:16];
                v2 <= v1 & ~rst;  v3 <= v2 & ~rst;  v4 <= v3 & ~rst;
            end
            assign out_valid = v4;
            assign out_re    = o_re;
            assign out_im    = o_im;
        end
    endgenerate
endmodule
