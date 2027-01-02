"""Анализатор FFT 1024 / 2048 / 4096 / 8192: спектр и частота пика по времени.

Без платы данные считает точная модель Cyclone V: АЦП 200 МГц 16 бит, окно Ханна,
FFT и поиск пика, как в Verilog. С платой: выбрать порт, ВХОД, и данные идут с STM32,
размер FFT меняется ручкой и ПУСК.
Нужны numpy и pyserial:  python -m pip install "numpy==2.3.5" pyserial
"""
import binascii
import functools
import math
import queue
import struct
import threading
import time
import tkinter as tk
from tkinter import messagebox

try:
    import numpy as np
except (ImportError, RuntimeError):         # RuntimeError: новый numpy не идёт на старом процессоре
    tk.Tk().withdraw()
    messagebox.showerror("Нужен numpy 2.3.5", 'Установите его командой:\n\npython -m pip install "numpy==2.3.5"')
    raise SystemExit

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None                          # модель работает и без него

# ==============================================================================
# 1. МОДЕЛЬ CYCLONE V (те же целые числа, что в rtl/*.v)
# ==============================================================================
FS = 200e6
ADC_NOISE = 3.7                    # собственный шум АЦП, единиц младшего разряда
MAX_POINTS = 1638400                # больше отсчётов за один раз не считаем


def _q16(v):
    return np.round(v * 65536).astype(np.int64)


def frame_us(n):
    return n / FS * 1e6             # 20.48 мкс при 4096, 5.12 при 1024


def bin_hz(n):
    return FS / n


@functools.lru_cache(maxsize=None)
def twiddle(d):
    """exp(-2*pi*i*k / 2d), k = 0..d-1"""
    a = np.pi * np.arange(d) / d
    return _q16(np.cos(a)), _q16(-np.sin(a))


@functools.lru_cache(maxsize=None)
def tables(n):
    """Окно Ханна и порядок бинов."""
    m, bits = n // 2, n.bit_length() - 2
    window = np.round((0.5 - 0.5 * np.cos(2 * np.pi * np.arange(n) / n)) * 131072).astype(np.int64)
    return window, np.array([int(f"{i:0{bits}b}"[::-1], 2) for i in range(m)])


def fft_frames(x):
    """Кадры (F, N) целых отсчётов -> re, im формы (F, N/2)."""
    count, n = x.shape
    M = n // 2
    window, order = tables(n)
    v = (x.astype(np.int64) * window + 512) >> 10
    re, im = v[:, 0::2], v[:, 1::2]
    d = M // 2
    while d:
        re, im = re.reshape(count, -1, 2, d), im.reshape(count, -1, 2, d)
        ar, br, ai, bi = re[:, :, 0], re[:, :, 1], im[:, :, 0], im[:, :, 1]
        dr, di = (ar - br + 1) >> 1, (ai - bi + 1) >> 1
        wr, wi = twiddle(d)
        out_re, out_im = np.empty_like(re), np.empty_like(im)
        out_re[:, :, 0], out_im[:, :, 0] = (ar + br + 1) >> 1, (ai + bi + 1) >> 1
        out_re[:, :, 1] = (dr * wr - di * wi + 32768) >> 16
        out_im[:, :, 1] = (dr * wi + di * wr + 32768) >> 16
        re, im = out_re, out_im
        d //= 2
    zr, zi = re.reshape(count, M)[:, order], im.reshape(count, M)[:, order]
    m = (-np.arange(M)) % M
    er, ei, qr, qi = zr + zr[:, m], zi - zi[:, m], zi + zi[:, m], zr[:, m] - zr
    wr, wi = twiddle(M)
    return ((er * 65536 + qr * wr - qi * wi + 131072) >> 18,
            (ei * 65536 + qr * wi + qi * wr + 131072) >> 18)


def find_peaks(re, im, bin_min=4):
    """Пик каждого кадра: частота, Гц (шаг 5.96 Гц) и уровень, дБ. 0 дБ = синус во весь размах АЦП."""
    p = re * re + im * im
    M = re.shape[1]
    unit = 2 ** 24 // M                                      # слово частоты = бин * unit
    k = bin_min + np.argmax(p[:, bin_min:M - 1], axis=1)
    i = np.arange(len(k))
    r0, i0 = re[i, k], im[i, k]
    p0 = p[i, k].astype(float)
    rm = (re[i, k - 1] * r0 + im[i, k - 1] * i0).astype(float)
    rp = (re[i, k + 1] * r0 + im[i, k + 1] * i0).astype(float)
    den = 2 * p0 - rm - rp
    delta = np.clip(np.divide(2 * (rm - rp), den, out=np.zeros_like(den), where=den > 0), -1, 1)
    word = k * unit + np.round(delta * unit)
    x = word / unit - np.round(word / unit)              # сдвиг от центра бина
    loss = np.sinc(x) / (1 - x * x)                          # провал окна между бинами
    level = 10 * np.log10(np.maximum(p0, 1)) - 120.412 - 20 * np.log10(loss)
    return word * FS / 2 ** 25, level


class Generator:
    """Сигнал на входе АЦП: SIN, SAW или TRI, как у ЛЧМ-генератора."""

    def __init__(self):
        self.rng = np.random.default_rng()

    def samples(self, cfg, frames):
        N = cfg['n']
        t = np.arange(frames * N) / FS + self.rng.uniform(0, 0.01)
        f1, bw, T = cfg['f1'] * 1e6, cfg['bw'] * 1e3, cfg['t'] * 1e-6
        if cfg['mode'] == 'SIN':
            phase = f1 * t
        else:
            tri = cfg['mode'] == 'TRI'
            period = 2 * T if tri else T
            rate = bw / T
            n = np.floor(t / period)
            u = t - n * period
            if tri:
                up = u < T
                w = np.where(up, u, u - T)
                part = np.where(up, f1 * w + rate * w * w / 2,
                                (f1 + bw / 2) * T + (f1 + bw) * w - rate * w * w / 2)
            else:
                part = f1 * u + rate * u * u / 2
            phase = n * ((f1 + bw / 2) * period % 1.0) + part
        x = 32767 * 10 ** (cfg['level'] / 20) * np.sin(2 * np.pi * (phase % 1.0))
        x += self.rng.normal(0, ADC_NOISE, len(x))
        if cfg['noise'] > -100:                              # добавленный шум эфира
            x += self.rng.normal(0, 32767 / math.sqrt(2) * 10 ** (cfg['noise'] / 20), len(x))
        return np.clip(np.round(x), -32768, 32767).astype(np.int64).reshape(frames, N)


def period_us(cfg):
    return cfg['t'] * {'SIN': 1, 'SAW': 1, 'TRI': 2}[cfg['mode']]


def sync(freq):
    """С какого кадра рисовать, чтобы картинка стояла: начало пилы или подъём через середину."""
    lo, hi = freq.min(), freq.max()
    if hi - lo < 2000: return 0
    half = len(freq) // 2
    drop = np.where(freq[2:half] - freq[:half - 2] < -0.5 * (hi - lo))[0]
    if len(drop): return int(drop[0]) + 2
    mid = (lo + hi) / 2
    rise = np.where((freq[:half] < mid) & (freq[1:half + 1] >= mid))[0]
    return int(rise[0]) + 1 if len(rise) else 0


def measure_period(freq, us):
    """Период по проходам вверх через середину, мкс. None, если его нет."""
    lo, hi = freq.min(), freq.max()
    if hi - lo < 20000: return None
    mid = (lo + hi) / 2
    i = np.where((freq[:-1] < mid) & (freq[1:] >= mid))[0]
    if len(i) < 2: return None
    at = i + (mid - freq[i]) / (freq[i + 1] - freq[i])
    if np.diff(at).min() < 0.8 * np.median(np.diff(at)): return None   # шум, а не период
    return float(np.mean(np.diff(at)) * us)


def one_screen(generator, cfg):
    """Одна порция данных для экрана."""
    period = period_us(cfg)
    us = frame_us(cfg['n'])
    frames = int(min(MAX_POINTS // cfg['n'], math.ceil(4 * period / us) + 4))
    re, im = fft_frames(generator.samples(cfg, frames))
    freq, level = find_peaks(re, im)
    power = (re * re + im * im).mean(axis=0)
    show = max(20, int(min(3 * period / us, frames - period / us - 4)))
    return dict(spectrum=10 * np.log10(np.maximum(power, 1e-3)) - 120.412, frames=frames, n=cfg['n'],
                **picture(freq, level, show, us))


def picture(freq, level, show, us):
    """Что рисовать и цифры. Кадры, где сигнала нет (частота 0), пропускаются."""
    good = freq > 0
    if good.sum() < 2:
        return dict(freq=freq[:show], signal=False)
    f = freq[good]
    whole = good.all()
    start = sync(freq) if whole else 0
    period = measure_period(freq, us) if whole else None
    if period: show = min(show, max(20, int(3 * period / us)))     # не больше трёх зубьев на экране
    return dict(freq=freq[start:start + show], signal=True, level=float(np.median(level[good])),
                f_min=float(f.min()), f_max=float(f.max()), f_mid=float(np.mean(f)),
                period=period)


# ==============================================================================
# 2. СВЯЗЬ С STM32 (формат описан в stm32/FFT/Core/Src/fft_usb.c)
# ==============================================================================
HEAD = 18


def crc(data):
    return binascii.crc_hqx(data, 0xFFFF)


def pack_settings(cfg, run):
    shape = {'SIN': 0, 'SAW': 1, 'TRI': 2}[cfg['mode']]
    logn = cfg['n'].bit_length() - 1
    average = 22 - logn                        # средний спектр раз в 21 мс при любом размере
    body = b'FFTC' + bytes([run, not cfg['adc'], average | logn << 4, shape]) + struct.pack(
        '<6fH', cfg['f1'] * 1e6, cfg['bw'] * 1e3, cfg['level'], 1e6, 99e6, -100.0, cfg['t'])
    return body + struct.pack('>H', crc(body))


def packet_logn(buf):
    """Размер FFT = 2^logn. Первая версия прошивки его не передаёт, там всегда 1024."""
    return 10 if buf[4] == 1 else buf[15] >> 4


def take_packet(buf):
    """Вырезает из buf (bytearray) один целый пакет. None, если его ещё нет."""
    while True:
        i = buf.find(b'FFTU')
        if i < 0:
            del buf[:-3]
            return None
        del buf[:i]
        if len(buf) < HEAD: return None
        records = struct.unpack_from('<H', buf, 16)[0]
        logn = packet_logn(buf)
        size = HEAD + 8 * records + (2 ** logn if buf[5] & 16 else 0) + 2
        if buf[4] not in (1, 2) or not 10 <= logn <= 13 or records > 4096:
            del buf[:4]
            continue
        if len(buf) < size: return None
        data = bytes(buf[:size])
        if crc(data) == 0:
            del buf[:size]
            return data
        del buf[:4]                            # пакет испорчен: ищем следующий


def decode(data):
    """Пакет STM32 -> то же, что даёт модель."""
    flags, seq, lost, over, accepted, rejected, avg, shape, count = struct.unpack_from('<BHHHBBBBH', data, 5)
    n = 2 ** packet_logn(data)
    unit = 2 ** 25 // n                                        # слово частоты = бин * unit
    out = dict(n=n, run=bool(flags & 1), gen=bool(flags & 2), adc=bool(flags & 4), stm=bool(flags & 8), lost=lost,
               overload=over, accepted=accepted, rejected=rejected, frames=2 ** avg, spectrum=None, freq=None, signal=False)
    at = HEAD
    if count:
        b = np.frombuffer(data, np.uint8, 8 * count, at).reshape(-1, 8).astype(np.int64)
        at += 8 * count
        word = b[:, 2] << 16 | b[:, 3] << 8 | b[:, 4]
        lev = b[:, 5] << 16 | b[:, 6] << 8 | b[:, 7]
        x = ((word + unit // 2) % unit) / unit - 0.5             # сдвиг от центра бина
        level = (10 * np.log10(np.maximum(lev & 0x3FFFF, 1)) + 10 * np.log10(2) * (46.0 - (lev >> 18)) - 120.412
                 - 20 * np.log10(np.sinc(x) / (1 - x * x)))
        out.update(picture(word * FS / 2 ** 25, level, count // 2, frame_us(n)))
    if flags & 16:
        v = np.frombuffer(data, '>u2', n // 2, at).astype(np.int64)
        out['spectrum'] = (10 * np.log10(np.maximum(v & 1023, 0.5)) + 10 * np.log10(2) * (54.0 - (v >> 10) - avg) - 120.412)
    return out


# ==============================================================================
# 3. ОКНО ПРИБОРА
# ==============================================================================
GREY, DARK, GRID = '#777', '#020a06', '#12402c'
GREEN, YELLOW, CYAN, ORANGE = '#00ff66', '#FFD700', '#00FFFF', '#FFA500'
COLORS = {'SIN': '#00FF00', 'SAW': YELLOW, 'TRI': CYAN}
DIM = {'SIN': '#003311', 'SAW': '#443300', 'TRI': '#002244'}


class Slider:
    """Ползунок с полем числа. Щелчок по полю сдвигает на 5 %, колесо на 1."""

    def __init__(self, parent, label, low, high, start, color):
        self.low, self.high = low, high
        self.timer = None
        frame = tk.Frame(parent, bg=GREY)
        frame.pack(side=tk.LEFT, padx=5)
        tk.Label(frame, text=label, bg=GREY, fg=color, font=('Consolas', 10, 'bold')).pack()
        self.scale = tk.Scale(frame, from_=low, to=high, orient=tk.HORIZONTAL, length=122, width=10, showvalue=0,
                              bg='#333', highlightthickness=1, highlightbackground='#555', troughcolor='#111',
                              activebackground=color, command=self._show)
        self.scale.set(start)
        self.scale.pack()
        self.text = tk.StringVar(value=str(start))
        entry = tk.Entry(frame, textvariable=self.text, bg='#000', fg=color, font=('Arial', 10, 'bold'), width=6,
                         relief=tk.SUNKEN, justify='center', insertbackground=color, bd=2)
        entry.pack(pady=3)
        for key in ('<Return>', '<KP_Enter>', '<FocusOut>'): entry.bind(key, self._typed)
        self.scale.bind('<Button-1>', self._press)
        self.scale.bind('<B1-Motion>', lambda e: 'break' if self.timer else None)
        self.scale.bind('<ButtonRelease-1>', self._release)
        for w in (self.scale, entry):
            w.bind('<MouseWheel>', lambda e: self._move(1 if e.delta > 0 else -1))

    def _show(self, value):
        self.text.set(str(int(float(value))))

    def _typed(self, event=None):
        try: value = int(float(self.text.get().replace(',', '.')))
        except (ValueError, OverflowError): value = self.get()
        self.scale.set(max(self.low, min(self.high, value)))
        self._show(self.scale.get())

    def _move(self, step):
        self.scale.set(self.scale.get() + step)
        return 'break'

    def _press(self, event):
        if self.scale.identify(event.x, event.y) == 'slider': return None
        self._release()
        self._step(event.x, event.y, 350)
        return 'break'

    def _step(self, x, y, delay):
        self.timer = None
        side = self.scale.identify(x, y)
        if side not in ('trough1', 'trough2'): return
        size = max(1, round((self.high - self.low) * 0.05))
        self.scale.set(self.scale.get() + (size if side == 'trough2' else -size))
        self.timer = self.scale.after(delay, self._step, x, y, 80)

    def _release(self, event=None):
        if self.timer: self.scale.after_cancel(self.timer)
        self.timer = None

    def get(self):
        return int(self.scale.get())


class Selector:
    """Ручка-переключатель, как диапазоны на старой рации.
    Щелчок по числу, колесо, щелчок по левой или правой половине ручки, или повернуть мышью."""
    W, H, CX, CY, R = 136, 84, 68, 57, 24

    def __init__(self, parent, label, values, start, color, command):
        self.values, self.color, self.command = values, color, command
        self.index = values.index(start)
        self.angles = [-78 + 156 * i / (len(values) - 1) for i in range(len(values))]
        self.shown = self.angles[self.index]      # куда сейчас смотрит стрелка
        self.timer, self.turned = None, None
        frame = tk.Frame(parent, bg=GREY)
        frame.pack(side=tk.LEFT, padx=5)
        tk.Label(frame, text=label, bg=GREY, fg=color, font=('Consolas', 10, 'bold')).pack()
        self.canvas = c = tk.Canvas(frame, width=self.W, height=self.H, bg='#1a1a1a', highlightthickness=2,
                                    highlightbackground='#aaa', cursor='hand2')
        c.pack()
        c.bind('<Button-1>', self._press)
        c.bind('<B1-Motion>', self._drag)
        c.bind('<ButtonRelease-1>', self._release)
        c.bind('<MouseWheel>', lambda e: self.set(self.index + (1 if e.delta > 0 else -1)))
        self._draw()

    def _point(self, angle, radius):
        a = math.radians(angle)
        return self.CX + radius * math.sin(a), self.CY - radius * math.cos(a)

    def _draw(self):
        c, x, y, r = self.canvas, self.CX, self.CY, self.R
        c.delete('all')
        for i, (value, angle) in enumerate(zip(self.values, self.angles)):
            on = i == self.index
            c.create_line(*self._point(angle, r + 2), *self._point(angle, r + 7), fill=self.color if on else '#888', width=2)
            c.create_text(*self._point(angle, r + 18), text=str(value), fill=self.color if on else '#999',
                          font=('Consolas', 9, 'bold'))
        c.create_oval(x - r, y - r, x + r, y + r, fill='#0c0c0c', outline='#777', width=2)
        for k in range(24):                       # насечка по краю, крутится вместе с ручкой
            a = self.shown + k * 15
            c.create_line(*self._point(a, r - 5), *self._point(a, r - 1), fill='#555')
        c.create_oval(x - r + 6, y - r + 6, x + r - 6, y + r - 6, fill='#3a3a3a', outline='#5a5a5a')
        c.create_line(*self._point(self.shown, 4), *self._point(self.shown, r - 2), fill='white', width=4, capstyle=tk.ROUND)

    def _turn(self):
        """Стрелка быстро доезжает до положения."""
        left = self.angles[self.index] - self.shown
        self.shown += left if abs(left) < 3 else left * 0.5
        self._draw()
        self.timer = self.canvas.after(15, self._turn) if self.shown != self.angles[self.index] else None

    def set(self, index):
        index = max(0, min(len(self.values) - 1, index))
        if index == self.index: return
        self.index = index
        if self.timer: self.canvas.after_cancel(self.timer)
        self._turn()
        self.command(self.values[index])

    def _nearest(self, event):
        a = math.degrees(math.atan2(event.x - self.CX, self.CY - event.y))
        self.set(min(range(len(self.angles)), key=lambda i: abs(self.angles[i] - a)))

    def _press(self, event):
        inside = math.hypot(event.x - self.CX, event.y - self.CY) <= self.R
        self.turned = False if inside else None   # None: щёлкнули по шкале, уже выбрано
        if not inside: self._nearest(event)

    def _drag(self, event):
        far = math.hypot(event.x - self.CX, event.y - self.CY)
        if far > (self.R if self.turned is False else 10):    # вывели мышь за край ручки: крутим
            self.turned = True
            self._nearest(event)

    def _release(self, event):
        if self.turned is False: self.set(self.index + (1 if event.x >= self.CX else -1))
        self.turned = None

    def get(self):
        return self.values[self.index]


def nice_step(span, lines):
    """Круглый шаг сетки: 1, 2 или 5 на степень десяти."""
    raw = span / lines
    ten = 10 ** math.floor(math.log10(raw))
    return next(k * ten for k in (1, 2, 5, 10) if k * ten >= raw * 0.999)


class Analyzer:
    def __init__(self, root):
        self.root = root
        root.title("АНАЛИЗАТОР FFT  -  АЦП 200 MHz, 16 бит")
        # не больше экрана: 110 точек оставляем на заголовок окна и панель задач
        w = min(1120, root.winfo_screenwidth() - 20)
        h = min(700, root.winfo_screenheight() - 110)
        root.geometry(f"{w}x{h}+{(root.winfo_screenwidth() - w) // 2}+5")
        root.minsize(980, 480)
        root.configure(bg=GREY)
        self.mode = 'SAW'
        self.running, self.hold = True, False
        self.keep_max = False
        self.peak_hold = None
        self.data = None
        self.view = [0.0, 100.0]                 # какие МГц видны на спектре
        self.cursor = None
        self.queue = queue.Queue(maxsize=1)
        self.cfg, self.cfg_no = None, 0
        self.closed = False
        self.port = None                         # открытый порт STM32 или None: работает модель
        self.adc = False
        self.n = 4096                            # размер FFT
        self.sent_at = 0.0
        self.sent = None                         # какие настройки уже ушли в STM32
        self.rx = queue.Queue(maxsize=4)
        self.last_rx = 0.0
        self.link_error = None
        self.build()
        self.read_controls()
        threading.Thread(target=self.work, daemon=True).start()
        self.tick()
        root.protocol('WM_DELETE_WINDOW', self.close)

    # ---- органы управления ----
    def build(self):
        root = self.root
        top = tk.Frame(root, bg='#000')
        top.pack(fill=tk.X)
        self.digits = {}
        for key, title, color, width in (('freq', 'ЧАСТОТА, MHz', GREEN, 11), ('level', 'УРОВЕНЬ, dB', YELLOW, 8),
                                         ('band', 'ПОЛОСА, kHz', '#FF7a30', 9), ('period', 'ПЕРИОД, us', '#fff', 8)):
            box = tk.Frame(top, bg='#000')
            box.pack(side=tk.LEFT, padx=10, pady=4)
            tk.Label(box, text=title, bg='#000', fg='#aaa', font=('Consolas', 9, 'bold')).pack(anchor='w')
            self.digits[key] = tk.Label(box, text='--', bg='#000', fg=color, font=('Consolas', 22, 'bold'),
                                        width=width, anchor='w')
            self.digits[key].pack()
        ports = tk.Frame(top, bg='#000')
        ports.pack(side=tk.LEFT, padx=(20, 0))
        self.port_name = tk.StringVar(value='No Ports')
        self.menu = tk.OptionMenu(ports, self.port_name, 'No Ports')
        self.menu.config(bg='#222', fg='#0F0', bd=0, width=9, activebackground='#333', activeforeground='#0F0')
        self.menu.pack(side=tk.LEFT, padx=3)
        self.menu.bind('<Button-1>', lambda e: self.refresh_ports())
        self.btn_in = tk.Button(ports, text='В Х О Д', command=self.connect, bg=GREY, fg='red', bd=2, width=14,
                                font=('Arial', 8, 'bold'))
        self.btn_in.pack(side=tk.LEFT, padx=3)
        self.btn_out = tk.Button(ports, text='ВЫХОД', command=self.disconnect, bg='#666', fg='white', bd=2,
                                 font=('Arial', 8, 'bold'), state=tk.DISABLED)
        self.btn_out.pack(side=tk.LEFT, padx=3)
        self.refresh_ports()
        line = tk.Frame(root, bg='#000')         # вторая строка: откуда данные и лампа
        line.pack(fill=tk.X)
        self.lamp = tk.Label(line, text='● ПУСК', bg='#000', fg=GREEN, font=('Arial', 11, 'bold'), width=18, anchor='e')
        self.lamp.pack(side=tk.RIGHT, padx=10)
        self.origin = tk.Label(line, bg='#000', font=('Consolas', 10, 'bold'), anchor='w')
        self.origin.pack(side=tk.LEFT, padx=10)
        self.set_origin('МОДЕЛЬ CYCLONE V', ORANGE)

        bottom = tk.Frame(root, bg=GREY)
        bottom.pack(side=tk.BOTTOM, pady=5)
        row = tk.Frame(bottom, bg=GREY)
        row.pack()
        modes = tk.Frame(row, bg=GREY)
        modes.pack(side=tk.LEFT, padx=8)
        self.holes = {}
        for col, name in enumerate(COLORS):
            label = tk.Label(modes, text=name, bg=GREY, fg='white', font=('Consolas', 10, 'bold'))
            hole = tk.Label(modes, text='●', bg=GREY, font=('Arial', 15), cursor='hand2')
            label.grid(row=0, column=col, padx=8)
            hole.grid(row=1, column=col)
            for w in (label, hole): w.bind('<Button-1>', lambda e, m=name: self.set_mode(m))
            self.holes[name] = hole
        self.sliders = dict(
            f1=Slider(row, 'F1 СТАРТ(MHz)', 1, 95, 22, 'springgreen'),
            bw=Slider(row, 'ПОЛ.ПРОП.(kHz)', 100, 3000, 200, '#FF650f'),
            t=Slider(row, 'Tпрох.(us)', 300, 1000, 400, '#fff'),
            level=Slider(row, 'УРОВЕНЬ(dB)', -80, 0, -3, YELLOW),
            noise=Slider(row, 'ШУМ(dB)', -100, -10, -100, '#ddd'))
        self.size = Selector(row, 'РАЗМЕР FFT', (1024, 2048, 4096, 8192), self.n, CYAN, self.set_size)
        keys = tk.Frame(bottom, bg=GREY)
        keys.pack(pady=(4, 0))
        font = ('Consolas', 9, 'bold')
        self.btn = {}
        for key, text, action, color, width in (
                ('run', 'П У С К', self.start, '#b30000', 11),
                ('stop', 'С Т О П', self.stop, '#0000CD', 11),
                ('source', 'ГЕНЕРАТОР', self.toggle_source, '#333', 11),
                ('hold', 'HOLD', self.toggle_hold, '#333', 8),
                ('max', 'МАКСИМУМ', self.toggle_max, '#333', 11),
                ('all', 'ВЕСЬ СПЕКТР', self.zoom_all, '#00707F', 13),
                ('near', 'У ПИКА', self.zoom_peak, '#00707F', 9)):
            self.btn[key] = tk.Button(keys, text=text, command=action, bg=color, fg='yellow', font=font, width=width, bd=2)
            self.btn[key].pack(side=tk.LEFT, padx=4)

        self.canvas = tk.Canvas(root, bg=DARK, highlightthickness=2, highlightbackground='#aaa')
        self.canvas.pack(fill=tk.BOTH, expand=True, padx=6, pady=(5, 0))
        self.canvas.bind('<Configure>', lambda e: self.draw())
        self.canvas.bind('<Motion>', self.move_cursor)
        self.canvas.bind('<Leave>', self.move_cursor)
        self.canvas.bind('<MouseWheel>', self.wheel)
        self.btn['source'].config(state=tk.DISABLED)
        self.set_mode(self.mode)

    def set_origin(self, text, color):
        self.origin.config(text=text, fg=color)

    def set_mode(self, name):
        self.mode = name
        for m, hole in self.holes.items(): hole.config(fg=COLORS[m] if m == name else DIM[m])

    def read_controls(self):
        cfg = dict(mode=self.mode, adc=self.adc, n=self.n, **{k: s.get() for k, s in self.sliders.items()})
        cfg['bw'] = min(cfg['bw'], int((99 - cfg['f1']) * 1000))     # не выше 99 МГц
        if cfg != self.cfg:
            self.cfg_no += 1                     # старые порции больше не показываем
            self.cfg = cfg
            if not self.port: self.peak_hold = None
            self.show_lamp()

    # ---- порт STM32 ----
    def refresh_ports(self):
        names = [p.device for p in serial.tools.list_ports.comports()] if serial else []
        menu = self.menu['menu']
        menu.delete(0, tk.END)
        for name in names or ['No Ports']:
            menu.add_command(label=name, command=lambda n=name: self.port_name.set(n))
        if self.port_name.get() not in names: self.port_name.set(names[0] if names else 'No Ports')

    def connect(self):
        if self.port: return
        if serial is None:
            messagebox.showerror('Нет pyserial', 'Установите его командой:\n\npython -m pip install pyserial')
            return
        if self.port_name.get() == 'No Ports':
            self.refresh_ports()
            if self.port_name.get() == 'No Ports': return
        try:
            port = serial.Serial(self.port_name.get(), 115200, timeout=0.1, write_timeout=0.5)
        except (serial.SerialException, OSError, ValueError):
            self.btn_in.config(text='ЗАНЯТО', bg='#DC143C', fg='black')
            return
        self.port, self.link_error = port, None
        self.last_rx = time.time()
        self.sent = None
        self.clear_picture()
        self.running, self.hold = True, False
        self.btn['hold'].config(bg='#333')
        self.btn_in.config(text='ПОДКЛЮЧЁН', bg='#006400', fg='white')
        self.btn_out.config(state=tk.NORMAL)
        self.btn['source'].config(state=tk.NORMAL)
        self.set_origin('ЖДУ ДАННЫЕ', ORANGE)
        threading.Thread(target=self.listen, args=(port,), daemon=True).start()
        self.send_settings(1)

    def disconnect(self, reason=None):
        port, self.port = self.port, None
        if port:
            try: port.close()
            except (serial.SerialException, OSError): pass
        while not self.rx.empty(): self.rx.get_nowait()
        self.btn_in.config(text='СВЯЗЬ ПРОПАЛА' if reason else 'В Х О Д', bg=GREY, fg='red')
        self.btn_out.config(state=tk.DISABLED)
        self.btn['source'].config(state=tk.DISABLED)
        self.clear_picture()
        self.running = not reason                # после обрыва модель сама не запускается
        self.set_origin('МОДЕЛЬ CYCLONE V', ORANGE)
        self.show_lamp()

    def listen(self, port):
        """Поток приёма: собирает пакеты, окно забирает их из очереди."""
        buf = bytearray()
        while self.port is port and not self.closed:
            try:
                buf += port.read(max(1, port.in_waiting))
            except (serial.SerialException, OSError, TypeError, AttributeError) as e:
                if self.port is port: self.link_error = str(e)
                return
            while True:
                data = take_packet(buf)
                if data is None: break
                try: result = decode(data)
                except Exception:                    # пакет не разобрать: пропускаем его, а не весь приём
                    continue
                if self.rx.full():
                    try: self.rx.get_nowait()
                    except queue.Empty: pass
                self.rx.put(result)

    def send_settings(self, run):
        self.read_controls()
        cfg = dict(self.cfg)
        try:
            self.port.write(pack_settings(cfg, run))
        except (serial.SerialException, OSError) as e:
            self.link_error = str(e)
            return
        if run: self.sent, self.sent_at = cfg, time.time()

    def clear_picture(self):
        self.data = None
        self.peak_hold = None
        for d in self.digits.values(): d.config(text='--')
        self.draw()

    # ---- кнопки ----
    def start(self):
        self.running = True
        if self.port: self.send_settings(1)
        self.show_lamp()

    def stop(self):
        self.running = False
        if self.port: self.send_settings(0)
        self.show_lamp()

    def toggle_source(self):
        self.adc = not self.adc                  # действует по ПУСК
        self.btn['source'].config(text='АЦП' if self.adc else 'ГЕНЕРАТОР', bg='#b36b00' if self.adc else '#333')

    def set_size(self, n):
        """У STM32 и Cyclone действует по ПУСК."""
        self.n = n

    def toggle_hold(self):
        self.hold = not self.hold
        self.btn['hold'].config(bg='#b36b00' if self.hold else '#333')
        self.show_lamp()

    def show_lamp(self):
        text, color = ('● СТОП', '#FF5555') if not self.running else ('● HOLD', ORANGE) if self.hold else ('● ПУСК', GREEN)
        if self.port and self.running and self.changed(): text, color = '● НАЖМИТЕ ПУСК', YELLOW
        self.lamp.config(text=text, fg=color)

    def changed(self):
        """Ползунки уже не те, что ушли в STM32. ШУМ есть только у модели."""
        return self.sent is None or any(self.cfg[k] != self.sent[k] for k in self.cfg if k != 'noise')

    def toggle_max(self):
        self.keep_max = not self.keep_max
        self.peak_hold = None
        self.btn['max'].config(bg='#b36b00' if self.keep_max else '#333')
        self.draw()

    def zoom_all(self):
        self.view = [0.0, 100.0]
        self.draw()

    def zoom_peak(self):
        if self.data is None or not self.data['signal']: return
        f = self.data['f_mid'] / 1e6
        self.set_view(f - 2.5, f + 2.5)

    def set_view(self, a, b):
        width = max(1.0, min(100.0, b - a))
        a = max(0.0, min(100.0 - width, a))
        self.view = [a, a + width]
        self.draw()

    # ---- счёт в отдельном потоке, окно не тормозит ----
    def work(self):
        generator = Generator()
        while not self.closed:
            if self.port or not self.running or self.hold or self.cfg is None:
                time.sleep(0.05)
                continue
            begin, no = time.time(), self.cfg_no
            result = one_screen(generator, self.cfg)
            result['no'] = no
            while not self.closed:
                try:
                    self.queue.put(result, timeout=0.2)
                    break
                except queue.Full: pass
            time.sleep(max(0.0, 0.1 - (time.time() - begin)))

    def tick(self):
        self.read_controls()
        try: result = self.queue.get_nowait()
        except queue.Empty: result = None
        if self.port: result = self.from_stm()
        elif result and result['no'] != self.cfg_no: result = None
        if result and self.running and not self.hold:
            self.data = result
            if self.keep_max:
                s = result['spectrum']
                if s is not None: self.peak_hold = s if self.peak_hold is None else np.maximum(self.peak_hold, s)
            self.show_digits()
            self.draw()
        self.timer = self.root.after(40, self.tick)

    def from_stm(self):
        """Последний пакет STM32 и надпись, откуда данные."""
        if self.link_error:
            self.link_error = None
            self.disconnect(reason=True)
            return None
        result = None
        while not self.rx.empty():
            try: result = self.rx.get_nowait()
            except queue.Empty: break
        if result is None:
            if time.time() - self.last_rx > 2: self.set_origin('НЕТ ДАННЫХ ОТ STM', '#FF5555')
            return None
        self.last_rx = time.time()
        if self.peak_hold is not None and len(self.peak_hold) != result['n'] // 2: self.peak_hold = None
        if self.sent and result['run'] and result['n'] != self.sent['n'] and self.last_rx - self.sent_at > 1:
            self.set_origin(f"СТАРАЯ ПРОШИВКА STM32: УМЕЕТ ТОЛЬКО {result['n']}", '#FF5555')
        elif result['stm']: self.set_origin('STM32: ПРОБНЫЙ СИГНАЛ, НЕТ CYCLONE', ORANGE)
        elif result['overload']: self.set_origin('CYCLONE: ПЕРЕГРУЗКА ВХОДА', '#FF5555')
        elif result['run'] and not result['gen'] and not result['adc']: self.set_origin('CYCLONE: НЕТ ДАННЫХ АЦП', '#FF5555')
        else: self.set_origin('CYCLONE: ' + ('ГЕНЕРАТОР' if result['gen'] else 'АЦП'), GREEN)
        return result if result['freq'] is not None else None

    def close(self):
        self.closed = True
        if self.port:
            try: self.port.close()
            except (serial.SerialException, OSError): pass
        self.root.after_cancel(self.timer)
        self.root.destroy()

    def show_digits(self):
        d = self.data
        if not d['signal']:
            for k, digit in self.digits.items(): digit.config(text='НЕТ СИГН.' if k == 'freq' else '--')
            return
        band = d['f_max'] - d['f_min']
        self.digits['freq'].config(text=f"{d['f_mid'] / 1e6:.6f}")
        self.digits['level'].config(text=f"{d['level']:.2f}")
        self.digits['band'].config(text=f"{band / 1e3:.1f}" if band < 1e7 else '> 10000')
        self.digits['period'].config(text=f"{d['period']:.1f}" if d['period'] else '--')

    # ---- рисунок ----
    def areas(self):
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        x0, x1 = 78, w - 18
        half = (h - 100) / 2
        return x0, x1, 26, 26 + half, 26 + half + 48, h - 26

    def move_cursor(self, event):
        x0, x1, y0, y1, *_ = self.areas()
        inside = str(event.type) != 'Leave' and x0 <= event.x <= x1 and y0 <= event.y <= y1
        self.cursor = event.x if inside else None
        self.draw()

    def wheel(self, event):
        x0, x1, y0, y1, *_ = self.areas()
        if not (x0 <= event.x <= x1 and y0 <= event.y <= y1): return
        a, b = self.view
        at = (event.x - x0) / (x1 - x0)
        f = a + at * (b - a)
        width = max(1.0, min(100.0, (b - a) * (0.8 if event.delta > 0 else 1.25)))
        self.set_view(f - at * width, f - at * width + width)

    def draw(self):
        c = self.canvas
        c.delete('all')
        x0, x1, y0, y1, y2, y3 = self.areas()
        if x1 - x0 < 100 or y1 - y0 < 40: return
        self.draw_spectrum(x0, x1, y0, y1)
        self.draw_track(x0, x1, y2, y3)

    def grid(self, x0, x1, y0, y1, xs, ys):
        c = self.canvas
        for x, text in xs:
            c.create_line(x, y0, x, y1, fill=GRID)
            c.create_text(x, y1 + 10, text=text, fill='#9ab', font=('Consolas', 9))
        for y, text in ys:
            c.create_line(x0, y, x1, y, fill=GRID)
            c.create_text(x0 - 6, y, text=text, fill='#9ab', font=('Consolas', 9), anchor='e')
        c.create_rectangle(x0, y0, x1, y1, outline='#2b7a57')

    def draw_spectrum(self, x0, x1, y0, y1):
        c, (a, b) = self.canvas, self.view
        top, low = 5.0, -125.0
        X = lambda f: x0 + (f - a) / (b - a) * (x1 - x0)
        Y = lambda v: y0 + (top - np.clip(v, low, top)) / (top - low) * (y1 - y0)
        step = nice_step(b - a, 10)
        first = math.ceil(a / step - 1e-9)
        xs = [(X(i * step), f"{i * step:g}") for i in range(first, int(b / step + 1e-9) + 1)]
        self.grid(x0, x1, y0, y1, xs, [(Y(v), str(v)) for v in range(0, -121, -20)])
        c.create_text(x0, 13, text='СПЕКТР, dB', fill='white', font=('Consolas', 10, 'bold'), anchor='w')
        c.create_text(x1, y1 + 24, text='MHz', fill='#9ab', font=('Consolas', 9), anchor='e')
        if self.data is None: return
        M, step_hz = self.data['n'] // 2, bin_hz(self.data['n'])
        lo, hi = max(0, int(a * 1e6 / step_hz) - 1), min(M, int(b * 1e6 / step_hz) + 3)
        xk = np.clip(X(np.arange(lo, hi) * step_hz / 1e6), x0, x1)

        def trace(values, color, width):
            y = Y(values[lo:hi])
            c.create_line(*np.column_stack((xk, y)).ravel().tolist(), fill=color, width=width)

        if self.peak_hold is not None: trace(self.peak_hold, ORANGE, 1)
        if self.data['spectrum'] is not None: trace(self.data['spectrum'], GREEN, 2)
        f = self.data['f_mid'] / 1e6 if self.data['signal'] else -1
        if a <= f <= b:
            y = float(Y(self.data['level']))
            c.create_polygon(X(f) - 6, y - 12, X(f) + 6, y - 12, X(f), y - 3, fill='#FF5555')
        text = f"кадров {self.data['frames']}   бин {step_hz / 1e3:.1f} kHz"
        if self.cursor is not None and self.data['spectrum'] is not None:
            k = int(np.clip(round((a + (self.cursor - x0) / (x1 - x0) * (b - a)) * 1e6 / step_hz), 0, M - 1))
            c.create_line(self.cursor, y0, self.cursor, y1, fill='#aaa', dash=(3, 3))
            text = f"{k * step_hz / 1e6:.3f} MHz   {self.data['spectrum'][k]:.1f} dB"
        c.create_text(x1, 13, text=text, fill='#9ab' if self.cursor is None else 'white',
                      font=('Consolas', 10, 'bold'), anchor='e')

    def draw_track(self, x0, x1, y0, y1):
        c = self.canvas
        c.create_text(x0, y0 - 13, text='ЧАСТОТА ПИКА, MHz', fill='white', font=('Consolas', 10, 'bold'), anchor='w')
        if self.data is None:
            c.create_rectangle(x0, y0, x1, y1, outline='#2b7a57')
            return
        if not self.data['signal']:
            c.create_rectangle(x0, y0, x1, y1, outline='#2b7a57')
            c.create_text((x0 + x1) / 2, (y0 + y1) / 2, text='НЕТ СИГНАЛА', fill=ORANGE, font=('Consolas', 16, 'bold'))
            return
        every = self.data['freq'] / 1e6
        seen = every > 0
        f = every[seen] if seen.sum() > 1 else np.repeat(self.data['f_mid'] / 1e6, 2)
        lo, hi = float(f.min()), float(f.max())
        span = max(hi - lo, 0.002) * 1.3         # не мельче 2.6 кГц на весь экран
        base = (lo + hi - span) / 2
        us = frame_us(self.data['n'])
        total = len(every) * us
        X = lambda t: x0 + t / total * (x1 - x0)
        Y = lambda v: y1 - (v - base) / span * (y1 - y0)
        sx, sy = nice_step(total, 10), nice_step(span, 5)
        digits = max(0, -math.floor(math.log10(sy) + 1e-9))
        ys = [(Y(i * sy), f"{i * sy:.{digits}f}") for i in range(math.ceil(base / sy), int((base + span) / sy) + 1)]
        self.grid(x0, x1, y0, y1, [(X(i * sx), f"{i * sx:g}") for i in range(int(total / sx + 1e-9) + 1)], ys)
        c.create_text(x1, y0 - 13, text=f"us    {len(every)} кадров по {us:.2f} us", fill='#9ab', font=('Consolas', 10, 'bold'), anchor='e')
        t = (np.flatnonzero(seen) + 0.5) * us
        if len(t) != len(f): return
        c.create_line(*np.column_stack((X(t), Y(f))).ravel().tolist(), fill=COLORS[self.mode], width=2)


if __name__ == '__main__':
    window = tk.Tk()
    Analyzer(window)
    window.mainloop()
