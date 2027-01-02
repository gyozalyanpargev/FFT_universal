// Проверка всей цепочки: размер FFT и все настройки меняются на ходу. Тест играет роль STM32 (SPI 25 МГц):
// отправляет настройки из settings.hex и сверяет результат. Их сделал код STM (fft_encode_cfg),
// только усреднение уменьшено до 8 кадров, чтобы тест шёл быстро.
`timescale 1ns/1ps
module tb_spi;
    localparam PART = 128;                   // бинов в одном куске спектра
    integer LOGN, N;                         // какой размер сейчас должен быть
    real    FR;                              // кадр, мкс
    reg clk = 0;  always #5 clk = ~clk;
    reg rst_n = 0, sck = 0, cs = 1, mosi = 0;
    wire miso, drdy;
    wire #12 miso_d = miso;                  // задержка ножек и проводов

    // АЦП: сильный тон 30 МГц и слабый 60.05 МГц, -40 дБ
    real strong = 32000.0;
    reg         adc_valid = 0;
    reg signed [15:0] adc_x0 = 0, adc_x1 = 0;
    integer ns = 0;
    function signed [15:0] adc(input integer n);
        real v;
        begin
            v = strong*$sin(6.283185307*0.15*n) + 327.67*$sin(6.283185307*0.30025*n);
            if (v > 32767.0) v = 32767.0;
            if (v < -32768.0) v = -32768.0;
            adc = $rtoi(v);
        end
    endfunction
    always @(negedge clk) if (adc_valid) begin
        adc_x0 = adc(2*ns);  adc_x1 = adc(2*ns + 1);
        ns = (ns == 199999) ? 0 : ns + 1;     // целое число периодов обоих тонов
    end

    fft_spi_top dut (.clk(clk), .rst_n(rst_n), .adc_valid(adc_valid), .adc_x0(adc_x0), .adc_x1(adc_x1),
        .spi_sck(sck), .spi_cs_n(cs), .spi_mosi(mosi), .spi_miso(miso), .drdy(drdy));

    reg [199:0] set [0:4];
    reg [7:0]  rx [0:1023], tx [0:63];
    reg [7:0]  b, c;
    integer i, j, n, bad, frame, prev, checked, zeros, pk, drops, drdys;
    real f, fe, t, err, worst, m, best, T, P;
    real freq_mhz;                           // для окна Wave
    initial freq_mhz = 20.0;
    always @(posedge drdy) drdys = drdys + 1;

    task xfer(input integer len, input integer wr);   // wr = сколько байт отдаём из tx
        begin
            cs = 0; #100;
            for (i = 0; i < len; i = i + 1) begin
                c = (i < wr) ? tx[i] : 8'h00;
                for (j = 7; j >= 0; j = j - 1) begin
                    mosi = c[j];
                    #20 sck = 1; b[j] = miso_d;
                    #20 sck = 0;
                end
                rx[i] = b;
            end
            #100 cs = 1; #100;
        end
    endtask

    task check(input ok, input [8*24-1:0] what);
        if (!ok) begin bad = bad + 1; $display("  OSHIBKA: %0s", what); end
    endtask

    task state(input run, input gen, input [7:0] applied, input [7:0] errors);
        begin
            tx[0] = 8'h03; xfer(10, 1);
            check(rx[2] == 8'h03, "versiya");
            check(rx[3][1:0] == {gen, run}, "sostoyanie");
            check(rx[3][7:4] == LOGN, "razmer FFT");
            check(rx[4] == applied && rx[5] == errors, "schet nastroek");
        end
    endtask

    task size(input integer logn);
        begin LOGN = logn; N = 1 << logn; FR = N / 200.0; end
    endtask

    task settings(input integer no, input spoil);
        begin
            tx[0] = 8'h02; tx[1] = 0;
            for (i = 0; i < 25; i = i + 1) tx[2+i] = set[no] >> (8*(24 - i));
            if (spoil) tx[10] = tx[10] ^ 8'h10;
            xfer(27, 27);
        end
    endtask

    // прочитать pages пачек; shape 0 SIN, 1 SAW, 2 TRI
    task peaks(input integer pages, input integer shape, input real f1, input real bw, input real tp, input integer first);
        integer pg;
        begin
            checked = 0; zeros = 0; worst = 0; drops = 0; prev = first - 1;             // first < 0: начинаем с любого кадра
            for (pg = 0; pg < pages; pg = pg + 1) begin
                @(posedge drdy);
                tx[0] = 8'h01; xfer(514, 1);
                for (n = 0; n < 64; n = n + 1) begin
                    frame = {rx[2+n*8], rx[3+n*8]};
                    f = {rx[4+n*8], rx[5+n*8], rx[6+n*8]} * 200.0e6 / 33554432.0;
                    freq_mhz = f / 1.0e6;
                    if (frame != prev + 1 && prev >= -1) drops = drops + 1;
                    prev = frame;
                    if (f == 0) zeros = zeros + 1;
                    T = (shape == 0) ? 1.0e9 : tp;
                    P = (shape == 2) ? 2*T : T;
                    t = (frame + 0.5) * FR;                // середина кадра, мкс
                    t = t - P * $floor(t / P);
                    if (shape == 0)  fe = f1;
                    else if (t < T)  fe = f1 + bw * t / T;
                    else             fe = f1 + bw * (P - t) / T;
                    if (shape == 0 || (t > FR/2 + 0.1 && t < P - FR/2 - 0.1 && (t < T - FR/2 - 0.1 || t > T + FR/2 + 0.1))) begin
                        err = (f > fe) ? f - fe : fe - f;    // кадры на изломе зуба не сверяем
                        if (err > worst) worst = err;
                        checked = checked + 1;
                    end
                end
            end
            $display("  kadrov %0d, propushcheno %0d, bez signala %0d, chastota %0.4f MHz, hudshaya oshibka %0.0f Hz",
                     pages*64, drops, zeros, f/1.0e6, worst);
            check(drops == 0, "propusk kadrov");
        end
    endtask

    task spectrum(input real mhz);
        integer pg;
        begin
            best = -1; pk = 0;
            for (pg = 0; pg < N/2/PART; pg = pg + 1) begin
                tx[0] = 8'h20 + pg; xfer(2 + 2*PART, 1);
                for (n = 0; n < PART; n = n + 1) begin
                    m = {rx[2+n*2][1:0], rx[3+n*2]} * (2.0**54 / 2.0**rx[2+n*2][7:2]);
                    if (m > best) begin best = m; pk = pg*PART + n; end
                end
            end
            $display("  sredni spektr: pik v bine %0d = %0.3f MHz", pk, pk*200.0/N);
            check(pk*200.0/N > mhz - 0.25 && pk*200.0/N < mhz + 0.25, "spektr");
        end
    endtask

    initial begin                            // если данных нет, не ждать вечно
        #40000000 $display("=== FAIL: net drdy, test ne doshel do konca ===");
        $stop;
    end

    initial begin
        bad = 0; drdys = 0;
        size(12);
        $readmemh("settings.hex", set);
        #200 rst_n = 1;
        tx[0] = 8'h00; xfer(6, 1);
        check(rx[0] == 8'hA5 && {rx[2],rx[3],rx[4],rx[5]} == "FFT1", "ID");

        $display("1. Bez nastroek, FFT 4096: pila 20.0 - 20.2 MHz");
        peaks(1, 1, 20.0e6, 200.0e3, 400.0, 0);
        check(worst < 300.0, "chastota");
        state(1, 1, 0, 0);

        $display("2. PUSK, FFT 1024: pila 22 MHz, 200 kHz, 400 us");
        settings(0, 0);  size(10);
        peaks(3, 1, 22.0e6, 200.0e3, 400.0, 0);
        check(worst < 300.0, "chastota");
        spectrum(22.1);
        state(1, 1, 1, 0);

        $display("3. Isporchenni paket: rabotaet po-staromu");
        settings(1, 1);
        state(1, 1, 1, 1);
        peaks(1, 1, 22.0e6, 200.0e3, 400.0, -5);
        check(worst < 300.0, "chastota");

        $display("4. PUSK, FFT 2048: treugolnik 30 MHz, 1000 kHz, 300 us, -20 dB");
        settings(1, 0);  size(11);
        peaks(2, 2, 30.0e6, 1000.0e3, 300.0, 0);
        check(worst < 500.0, "chastota");

        $display("5. PUSK, FFT 8192: sinus -40 dB, porog -30 dB");
        settings(2, 0);  size(13);
        peaks(1, 0, 0.0, 0.0, 1.0, 0);
        check(zeros == 64, "porog");
        state(1, 1, 3, 1);
        spectrum(45.1);                      // в спектре он остаётся

        $display("6. PUSK, FFT 4096: ACP, 30 MHz 0 dB i 60.05 MHz -40 dB, ishchem v 50-70 MHz");
        adc_valid = 1;
        settings(3, 0);  size(12);
        peaks(1, 0, 60.05e6, 0.0, 1.0, 0);
        check(worst < 2000.0, "chastota");
        state(1, 0, 4, 1);
        check(rx[3][2], "ACP est");
        check({rx[6], rx[7]} == 0, "lozhnaya peregruzka");
        strong = 34000.0;  #20000;
        state(1, 0, 4, 1);
        check({rx[6], rx[7]} > 0, "peregruzka");
        $display("  peregruzka vhoda: %0d taktov", {rx[6], rx[7]});

        $display("7. STOP");
        settings(4, 0);  size(10);
        state(0, 1, 5, 1);
        drdys = 0;
        #(64*FR*1000 + 100000);
        check(drdys == 0, "stop");

        if (bad == 0) $display("=== PASS: SPI, poisk pika i upravlenie rabotayut ===");
        else          $display("=== FAIL: oshibok %0d ===", bad);
        $stop;
    end
endmodule
