// Мощность каждого бина и поиск пика в каждом кадре (только с окном Ханна).
// Частота уточняется по соседним бинам: шаг слова freq = Fs / 2^25 = 5.96 Гц при 200 МГц.
//   d = 2*(R- - R+) / (2*P0 - R- - R+),  R+- = Re(X[k+-1] * conj X[k]),  P0 = |X[k]|^2
// Уровень: {lz[5:0], m[17:0]},  P0 = m * 2^(46-lz)
// Пик ищется только в бинах bin_lo..bin_hi. Если он ниже порога, freq = 0: сигнала нет.
module fft_peak (
    input                    clk, rst,
    input      [3:0]         logn,           // размер FFT 2^logn, 10..13
    input      [11:0]        bin_lo, bin_hi,
    input      [23:0]        threshold,
    input                    in_valid, in_sop,
    input      [11:0]        in_k,
    input  signed [23:0]     in_re, in_im,
    output reg               p_valid,        // поток мощности, для усреднения
    output reg [11:0]        p_k,
    output reg [47:0]        p,
    output reg               rec_valid,      // готовая запись, раз в кадр
    output reg [63:0]        rec             // {номер кадра 16, freq 24, уровень 24}
);
    reg [1:0]  sh;                           // N = 8192 / 2^sh
    reg [11:0] last;                         // последний бин
    always @(posedge clk) begin
        sh   <= 2'd1 - logn[1:0];         // 13 - logn
        last <= 12'hFFF >> sh;
    end

    // ---- мощность ----
    reg signed [23:0] r1, i1, r2, i2, r3, i3;
    reg signed [47:0] sr, si;
    reg [11:0] k1, k2;
    reg v1, v2;
    always @(posedge clk) begin
        r1 <= in_re;  i1 <= in_im;  k1 <= in_k;  v1 <= in_valid & ~rst;
        sr <= r1*r1;  si <= i1*i1;  r2 <= r1;  i2 <= i1;  k2 <= k1;  v2 <= v1 & ~rst;
        p  <= sr + si;  r3 <= r2;  i3 <= i2;  p_k <= k2;  p_valid <= v2 & ~rst;
    end

    // ---- максимум и его соседи ----
    reg [47:0] best;
    reg [11:0] pk;
    reg        in_range;                       // бин между границами, считаем на такт раньше
    reg signed [23:0] lr, li, mr, mi, cr, ci, nr, ni;
    reg want, done;
    wire hit = in_range && (p > best);
    always @(posedge clk) begin
        in_range <= (k2 >= bin_lo) && (k2 <= bin_hi) && (k2 != last);
        done <= p_valid && (p_k == last) && !rst;
        if (p_valid) begin
            lr <= r3;  li <= i3;
            if (want) begin nr <= r3; ni <= i3; want <= 1'b0; end
            if (p_k == 0) begin
                best <= 0;  pk <= 0;  want <= 1'b0;
                mr <= 0; mi <= 0; cr <= 0; ci <= 0; nr <= 0; ni <= 0;
            end else if (hit) begin
                best <= p;  pk <= p_k;  want <= 1'b1;
                mr <= lr;  mi <= li;  cr <= r3;  ci <= i3;
            end
        end
    end

    // ---- уточнение частоты: один умножитель и деление столбиком ----
    reg [6:0] st;
    reg [15:0] frame;
    reg [11:0] kq;
    reg signed [23:0] amr, ami, acr, aci, anr, ani, ma, mb;
    reg signed [47:0] mp;
    reg signed [49:0] rm, rp, p0;
    reg signed [51:0] num, den;
    reg        neg;
    reg [51:0] rem, dv;
    reg [15:0] q;
    reg [63:0] lev;
    reg [5:0]  lz;
    wire [52:0] r2x = {rem, 1'b0};
    wire        ge  = r2x >= {1'b0, dv};
    // слово частоты = бин * 2^(25-logn); дробь q (16 бит) округляется до 25-logn бит
    reg  [23:0] fbase, f;
    reg  [16:0] qr;

    wire        above = ({~lz, lev[63:46]} >= {~threshold[23:18], threshold[17:0]}) && lev[63];

    always @(posedge clk) begin
        rec_valid <= 1'b0;
        mp <= ma * mb;
        if (rst) begin
            st <= 0; frame <= 0;
        end else if (done) begin
            st <= 1;  kq <= pk;
            amr <= mr; ami <= mi; acr <= cr; aci <= ci; anr <= nr; ani <= ni;
        end else if (st != 0) begin
            st <= st + 1'b1;
            case (st)                                    // mp готов через 2 такта после ma, mb
                1: begin ma <= acr; mb <= acr; end
                2: begin ma <= aci; mb <= aci; end
                3: begin ma <= amr; mb <= acr; p0 <= mp; end
                4: begin ma <= ami; mb <= aci; p0 <= p0 + mp; end
                5: begin ma <= anr; mb <= acr; rm <= mp; end
                6: begin ma <= ani; mb <= aci; rm <= rm + mp; end
                7: rp <= mp;
                8: rp <= rp + mp;
                9: begin
                    num <= (rm - rp) <<< 1;
                    den <= (p0 <<< 1) - rm - rp;
                end
                10: begin
                    neg <= num[51];
                    rem <= num[51] ? -num : num;
                    dv  <= den;
                    q   <= 0;
                    lev <= {14'd0, p0};
                    lz  <= 0;
                end
                11: if (rem >= dv) rem <= (dv == 0) ? 52'd0 : dv - 1'b1;   // не больше 1 бина
                default: begin
                    if (st >= 12 && st < 28) begin       // 16 шагов деления
                        rem <= ge ? r2x[51:0] - dv : r2x[51:0];
                        q   <= {q[14:0], ge & (dv != 0)};
                    end
                    if (st >= 12 && st < 75 && !lev[63]) begin
                        lev <= lev << 1;  lz <= lz + 1'b1;
                    end
                    if (st == 72) begin
                        fbase <= {kq, 12'd0} << sh;
                        qr    <= ({1'b0, q} + (17'd8 >> sh)) >> (3'd4 - sh);
                    end
                    if (st == 73) f <= neg ? fbase - qr : fbase + qr;
                    if (st == 75) begin
                        rec <= {frame, above ? f : 24'd0, lz, lev[63:46]};
                        rec_valid <= 1'b1;
                        frame <= frame + 1'b1;
                        st <= 0;
                    end
                end
            endcase
        end
    end
endmodule
