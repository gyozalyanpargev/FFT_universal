// Буферы и SPI slave, режим 0, до 25 МГц. Старший бит первым.
//   байт 0: команда от STM (в ответ 0xA5)
//   байт 1: состояние {7'b0101010, страница спектра}: бит сменился = готов новый спектр
//   дальше данные:
//     0x00         "FFT1" по кругу, проверка проводов
//     0x01         64 записи пика по 8 байт = 512 байт
//     0x02         настройки от STM, см. control.v
//     0x03         состояние, 8 байт
//     0x20..0x3F   кусок среднего спектра, 128 бинов по 2 байта = 256 байт.
//                  Кусков N/256: 4 при 1024, 32 при 8192
// drdy: импульс 2 мкс, когда готовы новые 64 записи.
module spi_out (
    input             clk, rst,
    input      [3:0]  logn,                // размер FFT 2^logn, 10..13
    input             rec_valid,
    input      [63:0] rec,
    input             s_valid,
    input      [11:0] s_k,
    input      [15:0] s_d,
    input      [63:0] status,
    output            drdy,
    output reg        rx_tgl,              // принятые байты для control
    output reg [9:0]  rx_idx,
    output reg [7:0]  rx_byte,
    input             spi_sck, spi_cs_n, spi_mosi,
    output            spi_miso
);
    // ---- запись, такт clk: одну страницу пишем, другую отдаём ----
    (* ramstyle = "M10K, no_rw_check" *) reg [63:0] pmem [0:127];
    (* ramstyle = "M10K, no_rw_check" *) reg [15:0] smem [0:8191];
    reg [11:0] last_k;
    always @(posedge clk) last_k <= 12'hFFF >> (4'd13 - logn);
    reg [6:0] wa;
    reg       pk_page, sp_page, sw;
    reg [7:0] pulse;
    assign drdy = (pulse != 0);
    always @(posedge clk) begin
        if (rec_valid) pmem[wa] <= rec;
        if (s_valid)   smem[{sw, s_k}] <= s_d;
        if (rst) begin
            wa <= 0; pk_page <= 1'b1; sp_page <= 1'b1; sw <= 1'b0; pulse <= 0;
        end else begin
            if (pulse != 0) pulse <= pulse - 1'b1;
            if (rec_valid) begin
                wa <= wa + 1'b1;
                if (&wa[5:0]) begin pk_page <= wa[6]; pulse <= 8'd200; end
            end
            if (s_valid && s_k == last_k) begin sp_page <= sw; sw <= ~sw; end
        end
    end

    // ---- чтение, такт spi_sck ----
    reg [2:0]  bitc;
    reg [9:0]  bytec;
    reg [6:0]  si;
    reg [7:0]  cmd;
    reg [1:0]  pks, sps;
    always @(posedge spi_sck or posedge spi_cs_n)
        if (spi_cs_n) begin
            bitc <= 0; bytec <= 0;
        end else begin
            bitc <= bitc + 1'b1;
            if (bitc == 3'd7) bytec <= bytec + 1'b1;
        end

    wire [9:0] idx = bytec - 1'b1;              // данные для следующего байта
    reg [63:0] pq;
    reg [15:0] sq;
    reg [2:0]  sel;
    initial rx_tgl = 1'b0;
    always @(posedge spi_sck) begin
        si <= {si[5:0], spi_mosi};
        if (bitc == 3'd7) begin
            rx_byte <= {si, spi_mosi};  rx_idx <= bytec;  rx_tgl <= ~rx_tgl;
        end
        if (bytec == 0) begin
            if (bitc == 3'd7) cmd <= {si, spi_mosi};
            if (bitc < 3'd6) begin              // переход страниц в домен SPI
                pks <= {pks[0], pk_page};
                sps <= {sps[0], sp_page};
            end
        end
        pq  <= pmem[{pks[1], idx[8:3]}];
        sq  <= smem[{sps[1], cmd[4:0], idx[7:1]}];
        sel <= idx[2:0];
    end

    reg [7:0] d;
    always @* begin
        if (cmd == 8'h01)          d = pq[{~sel, 3'd0} +: 8];
        else if (cmd == 8'h03)     d = status[{~sel, 3'd0} +: 8];
        else if (cmd[7:5] == 3'd1) d = sel[0] ? sq[7:0] : sq[15:8];
        else case (sel[1:0])
            2'd0: d = "F";
            2'd1: d = "F";
            2'd2: d = "T";
            default: d = "1";
        endcase
    end

    reg [7:0] tx;
    always @(negedge spi_sck or posedge spi_cs_n)
        if (spi_cs_n)            tx <= 8'hA5;
        else if (bitc != 0)      tx <= {tx[6:0], 1'b0};
        else if (bytec == 10'd1) tx <= {7'b0101010, sps[1]};
        else                     tx <= d;
    assign spi_miso = spi_cs_n ? 1'bz : tx[7];
endmodule
