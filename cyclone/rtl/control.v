// Блок управления. Принимает от STM пакет настроек по SPI и раздаёт их блокам.
// Пакет: байт 0 = 0x02, байт 1 любой, 24 байта настроек, контрольная сумма (0xA5 + сумма 24 байт).
// Верный пакет = ПУСК с новыми настройками: вся цепочка сбрасывается и начинает с кадра 0,
// поэтому ни один кадр не считается наполовину по-старому. Неверный пакет ничего не меняет.
//
//  байты  поле
//   0     [0] run  [1] 1 = генератор, 0 = АЦП  [3:2] форма: 0 SIN, 1 SAW, 2 TRI
//   1     [3:0] усреднение: 2^A кадров, A = 0..12   [7:4] размер FFT: 2^logn точек, logn = 10..13
//   2-3   первый бин поиска пика     4-5  последний бин
//   6-8   порог {lz[5:0], m[17:0]}, как уровень в записи пика
//   9-13  генератор: частота F1 / Fs * 2^40
//   14-18 генератор: прибавка частоты за такт
//   19-21 генератор: длина прохода, тактов
//   22-23 генератор: амплитуда 0..32767
module control (
    input             clk, rst,
    input             rx_tgl,               // меняется с каждым принятым по SPI байтом
    input      [9:0]  rx_idx,
    input      [7:0]  rx_byte,
    input             spi_cs_n,
    input             adc_valid,
    input             overload,
    input             rec_valid,
    output reg        core_rst,             // сброс всей цепочки: СТОП и начало ПУСКА
    output            src_gen,
    output     [1:0]  shape,
    output     [3:0]  avg_log2,
    output reg [3:0]  logn,                 // размер FFT, меняется только при core_rst = 1
    output     [11:0] bin_lo, bin_hi,
    output     [23:0] threshold,
    output     [39:0] gen_f0, gen_step,
    output     [17:0] gen_len,
    output     [14:0] gen_amp,
    output reg [63:0] status
);
    // после включения питания: 4096 точек, генератор, пила 20.0 -> 20.2 МГц за 400 мкс
    localparam [191:0] START = {8'h07, 8'hCA, 16'd4, 16'd2046, 24'hFC0000,
                                40'd109951162778, 40'd27488, 24'd40000, 16'd29490};
    reg [191:0] cfg, sh;
    reg [7:0]   cmd, sum, applied, errors;
    reg [5:0]   hold;
    reg [2:0]   t, cs;
    wire        ev = t[2] ^ t[1];

    wire run = cfg[184];
    assign src_gen   = cfg[185];
    assign shape     = cfg[187:186];
    assign avg_log2  = (cfg[179:176] > 4'd12) ? 4'd12 : cfg[179:176];
    assign bin_lo    = cfg[171:160];
    assign bin_hi    = cfg[155:144];
    assign threshold = cfg[143:120];
    assign gen_f0    = cfg[119:80];
    assign gen_step  = cfg[79:40];
    assign gen_len   = cfg[33:16];
    assign gen_amp   = cfg[14:0];

    always @(posedge clk) begin
        t <= {t[1:0], rx_tgl};
        if (rst) begin
            cfg <= START;  cmd <= 0;  sum <= 0;  applied <= 0;  errors <= 0;  hold <= 6'd63;
        end else begin
            if (hold != 0) hold <= hold - 1'b1;
            if (ev) begin
                if (rx_idx == 0) begin
                    cmd <= rx_byte;  sum <= 8'hA5;
                end else if (cmd == 8'h02 && rx_idx >= 2 && rx_idx < 26) begin
                    sh <= {sh[183:0], rx_byte};  sum <= sum + rx_byte;
                end else if (cmd == 8'h02 && rx_idx == 26) begin
                    if (rx_byte == sum) begin
                        cfg <= sh;  applied <= applied + 1'b1;  hold <= 6'd63;
                    end else
                        errors <= errors + 1'b1;
                end
            end
        end
        logn     <= (cfg[183:180] < 4'd10) ? 4'd10 : (cfg[183:180] > 4'd13) ? 4'd13 : cfg[183:180];
        core_rst <= rst | (hold != 0) | ~run;
    end

    // ---- состояние: снимок в начале каждого обмена, чтобы STM читал его целым ----
    reg [9:0]  quiet;
    reg [15:0] ovf, frames;
    always @(posedge clk) begin
        cs <= {cs[1:0], spi_cs_n};
        if (rst)                 quiet <= 10'h3FF;
        else if (adc_valid)      quiet <= 0;
        else if (quiet != 10'h3FF) quiet <= quiet + 1'b1;
        if (core_rst) begin
            ovf <= 0;  frames <= 0;
        end else begin
            if (overload && ovf != 16'hFFFF) ovf <= ovf + 1'b1;
            if (rec_valid) frames <= frames + 1'b1;
        end
        if (cs[2] & ~cs[1])
            status <= {8'h03, logn, 1'b0, (quiet != 10'h3FF), src_gen, run, applied, errors, ovf, frames};
    end
endmodule
