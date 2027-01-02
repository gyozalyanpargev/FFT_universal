"""Проверка разбора пакетов STM32 в приборе, без платы и без окна.
Запуск из папки pribor:  python -m unittest test_pribor
"""
import importlib.machinery
import importlib.util
import os
import queue
import struct
import sys
import types
import unittest

if 'tkinter' not in sys.modules:                 # окно не нужно; если tkinter нет, хватит заглушки
    try:
        import tkinter  # noqa: F401
    except ImportError:
        tk = types.ModuleType('tkinter')
        tk.messagebox = types.ModuleType('tkinter.messagebox')
        sys.modules['tkinter'] = tk
        sys.modules['tkinter.messagebox'] = tk.messagebox

HERE = os.path.dirname(os.path.abspath(__file__))
_loader = importlib.machinery.SourceFileLoader('fft_pribor', os.path.join(HERE, 'fft_pribor.pyw'))
_spec = importlib.util.spec_from_loader('fft_pribor', _loader)
pribor = importlib.util.module_from_spec(_spec)
_loader.exec_module(pribor)
if pribor.serial is None:                        # без pyserial: своё исключение для проверки
    pribor.serial = types.SimpleNamespace(SerialException=OSError)

FS = 200e6


def packet(freq_hz, logn=12, records=64, first=0):
    """Пакет, как его собирает fft_usb.c: заголовок, записи пика, CRC16 старшим байтом вперёд."""
    word = int(round(freq_hz * 2 ** 25 / FS))
    lev = (20 << 18) | 200000
    body = b''.join(struct.pack('>H', (first + i) & 0xFFFF) + word.to_bytes(3, 'big') + lev.to_bytes(3, 'big')
                    for i in range(records))
    head = b'FFTU' + bytes([2, 1 | 2]) + struct.pack('<HHHBBBBH', 7, 0, 0, 1, 0, 10, 1 | logn << 4, records)
    data = head + body
    return data + struct.pack('>H', pribor.crc(data))


class Packets(unittest.TestCase):
    def test_packet_decoded(self):
        buf = bytearray(b'\x00\x13junk' + packet(22.5e6))
        data = pribor.take_packet(buf)
        self.assertIsNotNone(data)
        self.assertEqual(len(buf), 0)
        out = pribor.decode(data)
        self.assertEqual(out['n'], 4096)
        self.assertTrue(out['run'] and out['gen'])
        self.assertAlmostEqual(out['f_mid'], 22.5e6, delta=10)

    def test_broken_packet_skipped(self):
        bad = bytearray(packet(30e6))
        bad[40] ^= 0x55
        buf = bad + packet(40e6)
        out = pribor.decode(pribor.take_packet(buf))
        self.assertAlmostEqual(out['f_mid'], 40e6, delta=10)

    def test_listen_survives_bad_packet(self):
        """Пакет, который не удалось разобрать, пропускается, а приём идёт дальше."""
        chunks = [packet(10e6), packet(50e6)]

        class Port:
            in_waiting = 0

            def read(self, n):
                if chunks: return chunks.pop(0)
                owner.closed = True
                return b''

        port = Port()
        owner = types.SimpleNamespace(port=port, closed=False, rx=queue.Queue(maxsize=4), link_error=None)
        real, calls = pribor.decode, []

        def flaky(data):
            calls.append(1)
            if len(calls) == 1: raise ValueError('испорченный пакет')
            return real(data)

        pribor.decode = flaky
        try:
            pribor.Analyzer.listen(owner, port)
        finally:
            pribor.decode = real
        self.assertEqual(owner.rx.qsize(), 1)
        self.assertAlmostEqual(owner.rx.get()['f_mid'], 50e6, delta=10)
        self.assertIsNone(owner.link_error)


if __name__ == '__main__':
    unittest.main()
