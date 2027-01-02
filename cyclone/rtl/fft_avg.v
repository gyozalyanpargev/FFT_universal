// Средний спектр: складывает мощность 2^avg_log2 кадров.
// Выход для каждого бина {lz[5:0], m[9:0]}, сумма = m * 2^(54-lz).
module fft_avg (
    input             clk, rst,
    input      [3:0]  logn,              // размер FFT 2^logn, 10..13
    input      [3:0]  avg_log2,          // 0..12
    input             p_valid,
    input      [11:0] p_k,
    input      [47:0] p,
    output            o_valid,
    output     [11:0] o_k,
    output     [15:0] o_d
);
    (* ramstyle = "M10K, no_rw_check" *) reg [59:0] mem [0:4095];
    reg  [11:0] last_k;                  // последний бин
    always @(posedge clk) last_k <= 12'hFFF >> (4'd13 - logn);
    reg  [11:0] fc;
    wire        last = (fc == (13'd1 << avg_log2) - 1'b1);
    reg [59:0] rd, old, sum;
    reg [47:0] p1, p2;
    reg [11:0] k1, k2, k3;
    reg        v1, v2, v3, l1, l2, l3, f1;
    always @(posedge clk) begin
        rd <= mem[p_k];
        p1 <= p;  k1 <= p_k;  v1 <= p_valid & ~rst;
        f1 <= (fc == 0);  l1 <= last;
        old <= f1 ? 60'd0 : rd;
        p2 <= p1;  k2 <= k1;  v2 <= v1 & ~rst;  l2 <= l1;
        sum <= old + p2;
        k3 <= k2;  v3 <= v2 & ~rst;  l3 <= l2;
        if (v3) mem[k3] <= sum;
        if (rst) fc <= 0;
        else if (p_valid && p_k == last_k) fc <= last ? 12'd0 : fc + 1'b1;
    end
    // нормализация за 6 тактов: сдвиги на 32, 16, 8, 4, 2, 1
    reg [63:0] x [0:6];
    reg [5:0]  z [0:6];
    reg [11:0] kk [0:6];
    reg [6:0]  vv;
    integer i;
    always @(posedge clk) begin
        x[0] <= {4'd0, sum};  z[0] <= 0;  kk[0] <= k3;
        vv <= rst ? 7'd0 : {vv[5:0], v3 & l3};
        for (i = 0; i < 6; i = i + 1) begin
            kk[i+1] <= kk[i];
            if ((x[i] >> (64 - (32 >> i))) == 0) begin
                x[i+1] <= x[i] << (32 >> i);
                z[i+1] <= z[i] | (6'd32 >> i);
            end else begin
                x[i+1] <= x[i];
                z[i+1] <= z[i];
            end
        end
    end
    assign o_valid = vv[6];
    assign o_k     = kk[6];
    assign o_d     = {z[6], x[6][63:54]};
endmodule
