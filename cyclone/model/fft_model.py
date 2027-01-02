#!/usr/bin/env python3
"""FFT 1024, 2048, 4096, 8192: эталон (numpy), точная целочисленная копия железа, генератор ПЗУ и тестов.
Запуск из любой папки:  python fft_model.py      Нужен только numpy.
"""
import os
import numpy as np

FS = 200e6                         # частота АЦП, Гц
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
SIZES = (1024, 2048, 4096, 8192)
MAX_N = 8192

def q16(v):                        # поворотный множитель, 18 бит, 1.0 = 65536
    return np.round(np.asarray(v) * 65536).astype(np.int64)

def twiddle(d):                    # exp(-2*pi*i*k / 2d), k = 0..d-1
    a = np.pi * np.arange(d) / d
    return q16(np.cos(a)), q16(-np.sin(a))

def window(n):                     # окно Ханна, 1.0 = 131072
    i = np.arange(MAX_N // 2 + 1)    # считаем половину для 8192, остальное из симметрии и через шаг
    half = np.round((0.5 - 0.5 * np.cos(2 * np.pi * i / MAX_N)) * 131072).astype(np.int64)
    return np.concatenate([half, half[-2:0:-1]])[::MAX_N // n]

def bit_reverse(m):
    bits = m.bit_length() - 1
    return np.array([int(f"{i:0{bits}b}"[::-1], 2) for i in range(m)])

def cmul(ar, ai, wr, wi):
    r = 1 << 15
    return (ar * wr - ai * wi + r) >> 16, (ar * wi + ai * wr + r) >> 16

def fft_hw(x, win):
    """Один кадр: N отсчётов int16 -> N/2 бинов (re, im), как в Verilog, бит в бит."""
    N = len(x)
    M = N // 2
    w = window(N) if win else np.full(N, 131072, dtype=np.int64)
    v = (np.asarray(x, dtype=np.int64) * w + 512) >> 10
    re, im = v[0::2].copy(), v[1::2].copy()
    D = M // 2
    while D >= 1:
        re, im = re.reshape(-1, 2 * D), im.reshape(-1, 2 * D)
        ar, br, ai, bi = re[:, :D], re[:, D:], im[:, :D], im[:, D:]
        sr, si = (ar + br + 1) >> 1, (ai + bi + 1) >> 1
        dr, di = (ar - br + 1) >> 1, (ai - bi + 1) >> 1
        dr, di = cmul(dr, di, *twiddle(D))
        re = np.concatenate([sr, dr], 1).ravel()
        im = np.concatenate([si, di], 1).ravel()
        assert max(abs(re).max(), abs(im).max()) < 2**23, "переполнение"
        D //= 2
    order = bit_reverse(M)
    zr, zi = re[order], im[order]                       # обратно в обычный порядок
    m = (-np.arange(M)) % M
    er, ei = zr + zr[m], zi - zi[m]               # чётная часть * 2
    qr, qi = zi + zi[m], -(zr - zr[m])            # нечётная часть * 2
    wr, wi = twiddle(M)
    r = 1 << 17
    xr = (er * 65536 + qr * wr - qi * wi + r) >> 18
    xi = (ei * 65536 + qr * wi + qi * wr + r) >> 18
    assert max(abs(xr).max(), abs(xi).max()) < 2**23, "переполнение"
    return xr, xi

def fft_ref(x, win):
    """Эталон: обычный FFT в double, в том же масштабе (X * 128 / N)."""
    N = len(x)
    w = 0.5 - 0.5 * np.cos(2 * np.pi * np.arange(N) / N) if win else 1.0
    return np.fft.rfft(np.asarray(x, float) * w)[:N // 2] * 128 / N

def frames(N):
    n = np.arange(N); t = n / FS
    rng = np.random.default_rng(1)
    s = lambda f, a: a * 32767 * np.sin(2 * np.pi * f * t + 0.3)
    r = lambda v: np.clip(np.round(v), -32768, 32767).astype(int)
    imp = np.zeros(N, int); imp[5] = 32767
    ch = lambda f0: 0.8 * 32767 * np.sin(2 * np.pi * (f0 * t + 0.5 * (200e3 / 400e-6) * t * t))
    return [
        ("синус 20.3 МГц, 90 %",               1, r(s(20.3e6, .9))),
        ("30 МГц и рядом 45 МГц на -80 дБ",    1, r(s(30e6, .8) + s(45e6, .8e-4) + rng.uniform(-.5, .5, N))),
        ("начало ЛЧМ-зуба, 10 МГц",            1, r(ch(10e6))),
        ("синус ровно в бине 100, без окна",   0, r(s(100 * FS / N, 1.0))),
        ("один импульс, без окна",             0, imp),
        ("шум во весь размах, без окна",       0, rng.integers(-32768, 32768, N)),
        ("постоянный минимум -32768, без окна",0, np.full(N, -32768)),
        ("меандр 100 МГц во весь размах",      0, np.where(n % 2, -32768, 32767)),
        ("синус 77.7 МГц, 50 %",               1, r(s(77.7e6, .5))),
    ]

def write_rom():
    """Таблицы в .hex и .bin и модули, которые их читают. Quartus ищет файлы от папки проекта,
    симуляторы от папки sim, поэтому путь записан дважды."""
    head = "// Сделано model/fft_model.py, руками не править."
    sim = "`ifdef MODEL_TECH\n`define SIM_ROM\n`endif\n`ifdef __ICARUS__\n`define SIM_ROM\n`endif\n"

    def table(name, vals, dw):
        """Цифр в строке ровно по ширине слова, иначе Quartus предупреждает о каждой строке."""
        ext, read, form = ("hex", "$readmemh", f"0{dw // 4}x") if dw % 4 == 0 else ("bin", "$readmemb", f"0{dw}b")
        with open(os.path.join(ROOT, "rtl", f"{name}.{ext}"), "w") as f:
            f.writelines(f"{int(v):{form}}\n" for v in vals)
        return (f"`ifdef SIM_ROM\n    initial {read}(\"../rtl/{name}.{ext}\", rom);\n"
                f"`else\n    initial {read}(\"rtl/{name}.{ext}\", rom);\n`endif\n")

    def module(name, text):
        open(os.path.join(ROOT, "rtl", name + ".v"), "w", encoding="utf-8").write(head + text)

    pk = lambda c, s: [((int(a) & 0x3ffff) << 18) | (int(b) & 0x3ffff) for a, b in zip(c, s)]
    top = MAX_N.bit_length() - 2
    body = "".join(f"{'else ' if g > 1 else ''}if (LOGD == {g}) begin : t{g}\n"
                   + table(f"rom_tw_{g}", pk(*twiddle(1 << g)), 36) + "end\n" for g in range(1, top + 1))
    module("rom_tw", " {cos, -sin}(pi*a/2^LOGD), 1.0 = 65536\n" + sim
           + "module rom_tw #(parameter LOGD = 12)(input clk, input [LOGD-1:0] a, output reg [35:0] q);\n"
           + "reg [35:0] rom [0:(1<<LOGD)-1];\nalways @(posedge clk) q <= rom[a];\ngenerate\n" + body
           + "endgenerate\nendmodule\n")
    module("rom_hann", """ Окно Ханна на 8192 точки, 1.0 = 131072.
// В таблице половина окна, вторая половина такая же, но в обратном порядке. q = {w[i0], w[i1]} через 2 такта.
""" + sim + """module rom_hann (input clk, input [12:0] i0, i1, output [35:0] q);
reg [17:0] rom [0:4095];
reg [11:0] j0, j1;
reg [17:0] q0, q1;
reg        m0, m1, c0, c1;                  // m = ровно середина окна, там 1.0
always @(posedge clk) begin
    j0 <= i0[12] ? 12'd0 - i0[11:0] : i0[11:0];
    j1 <= i1[12] ? 12'd0 - i1[11:0] : i1[11:0];
    m0 <= (i0 == 13'd4096);   m1 <= (i1 == 13'd4096);
    q0 <= rom[j0];            q1 <= rom[j1];
    c0 <= m0;                 c1 <= m1;
end
assign q = {c0 ? 18'd131072 : q0, c1 ? 18'd131072 : q1};
""" + table("rom_hann", window(MAX_N)[:MAX_N // 2], 18) + "endmodule\n")
    quarter = np.round(32767 * np.sin((np.arange(1024) + .5) * 2 * np.pi / 4096))
    module("rom_sin", " Четверть синуса во весь размах\n" + sim
           + "module rom_sin (input clk, input [9:0] a, output reg [14:0] q);\nreg [14:0] rom [0:1023];\n"
           + "always @(posedge clk) q <= rom[a];\n" + table("rom_sin", quarter, 15) + "endmodule\n")

def main():
    write_rom()
    for N in SIZES:
        fi = open(os.path.join(ROOT, "sim", f"input_{N}.hex"), "w")
        fe = open(os.path.join(ROOT, "sim", f"expected_{N}.hex"), "w")
        fs = frames(N)
        print(f"\nN = {N}\n{'сигнал':38s} {'пик, МГц':>9s} {'ошибка счёта, дБ':>17s}")
        for name, win, x in fs:
            for e, o in zip(x[0::2], x[1::2]):
                fi.write(f"{win:x}{int(e)&0xffff:04x}{int(o)&0xffff:04x}\n")
            xr, xi = fft_hw(x, win)
            for a, b in zip(xr, xi):
                fe.write(f"{int(a)&0xffffff:06x}{int(b)&0xffffff:06x}\n")
            ref = fft_ref(x, win); hw = xr + 1j * xi
            # худшая ошибка одного бина относительно синуса полного размаха в этом режиме
            full = 32768 * 128 / (4 if win else 2)
            err = 20 * np.log10(max(np.abs(hw - ref).max(), 1e-3) / full)
            k = int(np.argmax(np.abs(hw)))
            print(f"{name:38s} {k*FS/N/1e6:9.3f} {err:17.1f}")
    print("\nЗаписаны rtl/rom_*, sim/input_*.hex, sim/expected_*.hex")

if __name__ == "__main__":
    main()
