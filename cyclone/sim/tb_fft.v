// Проверка FFT: подаёт кадры из input_N.hex, сверяет каждый бин с expected_N.hex.
// Два прохода: поток без пауз, потом со случайными паузами в in_valid.
`timescale 1ns/1ps
module tb_fft #(parameter LOGN = 12);
    localparam N = 1 << LOGN, H = N/2;
    localparam FR = 9;                          // кадров в файлах

    reg clk = 0;
    always #5 clk = ~clk;                       // 100 МГц

    reg rst = 1, win_on = 0, in_valid = 0;
    reg signed [15:0] x0 = 0, x1 = 0;
    wire out_valid, out_sop;
    wire [11:0] out_k;
    wire signed [23:0] out_re, out_im;

    fft_core dut (.clk(clk), .rst(rst), .logn(LOGN[3:0]), .win_on(win_on), .in_valid(in_valid),
                 .x0(x0), .x1(x1), .out_valid(out_valid), .out_sop(out_sop),
                 .out_k(out_k), .out_re(out_re), .out_im(out_im));

    reg [35:0] vin  [0:FR*H-1];
    reg [47:0] vexp [0:FR*H-1];

    integer pass, i, got, bad, total_bad, seed, t_in, t_out, cyc;
    integer pk;
    real    mag, best;
    reg     gaps;

    // для окна Wave: уровень спектра в дБ от полного размаха
    real    level_db;

    initial cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;

    always @(negedge clk) if (out_valid && !rst && got < FR*H) begin
        if (got == 0) t_out = cyc;
        if ({out_re, out_im} !== vexp[got] || out_k !== (got % H) || out_sop !== (got % H == 0)) begin
            bad = bad + 1;
            if (bad <= 5)
                $display("  RAZNICA: kadr %0d bin %0d: %h %h, nado %h", got/H, got%H, out_re, out_im, vexp[got]);
        end
        mag = 1.0*out_re*out_re + 1.0*out_im*out_im;
        level_db = 10.0*$ln(mag + 1.0)/$ln(10.0) - 120.4;
        if (out_sop) begin best = -1.0; pk = 0; end
        if (mag > best) begin best = mag; pk = out_k; end
        if (out_k == H-1 && !gaps)
            $display("  kadr %0d: pik v bine %0d = %0.3f MHz", got/H, pk, pk*200.0/N);
        got = got + 1;
    end

    initial begin
        level_db = -120.0;
        case (LOGN)
            10: begin $readmemh("input_1024.hex", vin);  $readmemh("expected_1024.hex", vexp); end
            11: begin $readmemh("input_2048.hex", vin);  $readmemh("expected_2048.hex", vexp); end
            12: begin $readmemh("input_4096.hex", vin);  $readmemh("expected_4096.hex", vexp); end
            default: begin $readmemh("input_8192.hex", vin);  $readmemh("expected_8192.hex", vexp); end
        endcase
        $display("N = %0d", N);
        total_bad = 0; seed = 7;
        for (pass = 0; pass < 2; pass = pass + 1) begin
            gaps = pass; got = 0; bad = 0; t_in = -1;
            rst = 1; in_valid = 0;
            repeat (5) @(negedge clk);
            rst = 0;
            if (gaps) $display("Prohod 2: potok so sluchainimi pauzami");
            else      $display("Prohod 1: potok bez pauz");
            // ещё два кадра нулей в конце, чтобы вытолкнуть последний
            i = 0;
            while (i < (FR + 2)*H) begin
                @(negedge clk);
                if (gaps && ($random(seed) & 3) == 0)
                    in_valid = 0;
                else begin
                    in_valid = 1;
                    if (i < FR*H) begin
                        win_on = vin[i][32];
                        x0     = vin[i][31:16];
                        x1     = vin[i][15:0];
                    end else begin
                        x0 = 0; x1 = 0;
                    end
                    if (t_in < 0) t_in = cyc;
                    i = i + 1;
                end
            end
            @(negedge clk) in_valid = 0;
            repeat (H + 200) @(negedge clk);
            if (!gaps) $display("  zaderjka: %0d taktov = %0.2f us", t_out - t_in, (t_out - t_in)*0.01);
            $display("  provereno binov: %0d iz %0d, oshibok: %0d", got, FR*H, bad);
            total_bad = total_bad + bad + (FR*H - got);
        end
        if (total_bad == 0) $display("=== PASS: vse biny sovpali bit v bit ===");
        else                $display("=== FAIL: oshibok %0d ===", total_bad);
        $stop;
    end
endmodule
