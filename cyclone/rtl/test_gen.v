// Встроенный генератор вместо АЦП: SIN, SAW или TRI, параметры даёт control.
// Числа для Fs = 200 МГц (clk 100 МГц). Если clk другой, частоты и время меняются вместе с ним.
module test_gen (
    input             clk, rst,
    input      [1:0]  shape,               // 0 SIN, 1 SAW, 2 TRI
    input      [39:0] f0,                  // F1 / Fs * 2^40
    input      [39:0] step,                // прибавка за такт
    input      [17:0] len,                 // проход, тактов
    input      [14:0] amp,
    output reg        out_valid,
    output reg signed [15:0] x0, x1
);
    reg [39:0] inc;
    reg [31:0] ph;
    reg [17:0] t;
    reg        down;
    reg [3:0]  v;
    always @(posedge clk)
        if (rst) begin
            inc <= f0; ph <= 0; t <= 0; down <= 0; v <= 0; out_valid <= 0;
        end else begin
            {out_valid, v} <= {v, 1'b1};
            ph <= ph + {inc[38:8], 1'b0};
            t  <= (t == len - 1'b1) ? 18'd0 : t + 1'b1;
            if (shape == 2'd2) begin
                inc <= down ? inc - step : inc + step;
                if (t == len - 1'b1) down <= ~down;
            end else if (shape == 2'd1)
                inc <= (t == len - 1'b1) ? f0 : inc + step;
        end
    wire [31:0] ph1 = ph + inc[39:8];
    reg  [11:0] pa, pb;
    reg         na, nb, na2, nb2;
    wire [14:0] qa, qb;
    reg  [29:0] ma, mb;
    always @(posedge clk) begin
        pa <= ph[31:20];  pb <= ph1[31:20];
        na <= pa[11];     nb <= pb[11];
        ma <= qa * amp;   mb <= qb * amp;   na2 <= na;  nb2 <= nb;
        x0 <= na2 ? -$signed({1'b0, ma[29:15]}) : $signed({1'b0, ma[29:15]});
        x1 <= nb2 ? -$signed({1'b0, mb[29:15]}) : $signed({1'b0, mb[29:15]});
    end
    rom_sin ra (.clk(clk), .a(pa[10] ? ~pa[9:0] : pa[9:0]), .q(qa));
    rom_sin rb (.clk(clk), .a(pb[10] ? ~pb[9:0] : pb[9:0]), .q(qb));
endmodule
