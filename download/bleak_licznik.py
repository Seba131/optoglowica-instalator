"""Opto BT: test odczytu licznika przez Bluetooth LE (klient bleak).
Wymaga: Python 3.10+, `pip install bleak`, Windows 10/11 z Bluetooth LE i WCZESNIEJSZEGO sparowania Windows z glowica
(w oknie mostka przycisk "Sparuj glowice", przycisk glowicy 3-10 s; potem ZAKONCZ mostek z menu ikony - glowica
laczy sie tylko z jednym programem naraz).
Firmware wymaga szyfrowanego laczenia: bez sparowania zapisy koncza sie bledem INSUFFICIENT_AUTHEN. Glowica po obudzeniu zasypia (domyslnie po 60 s
bez polaczenia) - paruj i uruchamiaj skrypt od razu po obudzeniu. Komendy !FMT, !INFO, !COUNT idą na charakterystyke CTL, odpowiedzi na EVT.

  python bleak_licznik.py sml [sekundy]       - nasluch telegramow SML (9600 8N1), liczy poprawne telegramy (CRC) i odstepy
  python bleak_licznik.py modbus [adres] [n] [N2|E1|..] - zapytania Modbus RTU (19200, domyslnie 8E1; funkcja 3, rejestry 0..n-1)
  python bleak_licznik.py dlms [n]            - n razy SNRM (HDLC, 19200 8N1): sprawdza ramke UA (FCS) i opoznienie; nie czyta danych
  python bleak_licznik.py surowy [baud] [sek] - tylko nasluch, liczy bajty (dowolny format 8N1)

Skrypt tylko czyta i pyta, nic nie konfiguruje poza formatem UART glowicy.
"""
import asyncio, struct, sys, time
from bleak import BleakClient, BleakScanner

U = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
RX, TX, CTL, EVT = (U[:7] + x + U[8:] for x in ("2", "3", "4", "5"))
SML_START = b"\x1b\x1b\x1b\x1b\x01\x01\x01\x01"

ESC = b"\x1b\x1b\x1b\x1b"


def crc_x25(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc ^ 0xFFFF


def sml_parse(buf):
    """Pierwszy telegram: (telegram|None, crc_ok, reszta)."""
    i = buf.find(SML_START)
    if i < 0:
        return None, False, buf[-7:]
    j = i + 8
    while j + 8 <= len(buf):
        if buf[j:j + 4] == ESC:
            if buf[j + 4:j + 8] == ESC:
                j += 8
                continue
            if buf[j + 4] == 0x1A:
                tel = buf[i:j + 8]
                c = crc_x25(tel[:-2])
                ok = (tel[-2] << 8 | tel[-1]) == c or (tel[-1] << 8 | tel[-2]) == c
                return tel, ok, buf[j + 8:]
            if buf[j + 4:j + 8] == b"\x01\x01\x01\x01":
                return None, False, buf[j:]
        j += 4
    return None, False, buf[i:]


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


class Link:
    def __init__(self, c):
        self.c = c
        self.data = bytearray()
        self.stamps = []        # (czas, ile bajtow) kolejnych powiadomien danych
        self.ev = bytearray()

    async def start(self):
        await self.c.start_notify(TX, self._on_data)
        await self.c.start_notify(EVT, lambda _, d: self.ev.extend(d))
        await asyncio.sleep(1.5)   # czas na szyfrowanie / MTU po polaczeniu (firmware daje dostep po zaszyfrowaniu)

    def _on_data(self, _, d):
        self.data.extend(d)
        self.stamps.append((time.perf_counter(), len(d)))

    async def cmd(self, text, timeout=3.0):
        self.ev.clear()
        try:
            await self.c.write_gatt_char(CTL, text.encode(), response=True)
        except Exception as e:
            sys.exit(f"BLAD zapisu komendy {text.strip()}: {e!r} (czy Windows jest sparowany z glowica? zob. naglowek)")
        t = time.perf_counter()
        while b"\n" not in self.ev and time.perf_counter() - t < timeout:
            await asyncio.sleep(0.01)
        return self.ev.decode(errors="replace").strip() or "(brak odpowiedzi)"

    async def fmt(self, text):
        r = await self.cmd(text, timeout=5.0)
        if not r.startswith("OK FMT"):
            sys.exit(f"BLAD: {text.strip()} -> {r}")
        return r

    async def write(self, b):
        for i in range(0, len(b), 200):
            await self.c.write_gatt_char(RX, bytes(b[i:i + 200]), response=False)


async def connect():
    dev = await BleakScanner.find_device_by_filter(lambda d, a: (d.name or "").startswith("OptoBT-"), timeout=10)
    if not dev:
        sys.exit("Nie znaleziono OptoBT-*")
    print("urzadzenie:", dev.name, dev.address)
    return dev


async def run_sml(sec):
    async with BleakClient(await connect(), timeout=20) as c:
        L = Link(c); await L.start()
        print(await L.cmd("!RESET\n"), "|", await L.fmt("!FMT 9600 8 N 1\n"))
        L.data.clear(); L.stamps.clear()
        t0 = time.perf_counter()
        await asyncio.sleep(sec)
        buf = bytes(L.data)
        tele = []; ok = 0; rest = buf
        while True:   # parser telegramow SML (sekwencje escape wyrownane do 4 B)
            tel, crc_ok, new_rest = sml_parse(rest)
            if tel is None:
                # nowy poczatek bez konca poprzedniego (uszkodzony telegram) - liczyc dalej od reszty; koniec, gdy nie ma postepu
                if len(new_rest) >= len(rest) or SML_START not in new_rest: break
                rest = new_rest
                continue
            rest = new_rest
            tele.append(tel); ok += crc_ok
        starts = [0] * buf.count(SML_START)
        print(f"czas {sec} s: bajtow {len(buf)}, poczatkow telegramu {len(starts)}, pelnych {len(tele)}, z poprawnym CRC {ok}")
        if tele: print("dlugosci:", sorted({len(t) for t in tele}))
        print(await L.cmd("!COUNT\n")); print(await L.cmd("!INFO\n"))


async def run_modbus(addr, n, par='E', stop=1):
    async with BleakClient(await connect(), timeout=20) as c:
        L = Link(c); await L.start()
        print(await L.cmd("!RESET\n"), "|", await L.fmt(f"!FMT 19200 8 {par} {stop}\n"))
        await asyncio.sleep(0.5)
        good = []; bad = 0; exc = 0; lat = []
        for reg in range(n):
            body = struct.pack(">BBHH", addr, 3, reg, 1)
            req = body + struct.pack("<H", crc16(body))
            L.data.clear(); L.stamps.clear()
            t = time.perf_counter()
            await L.write(req)
            while time.perf_counter() - t < 1.0:
                await asyncio.sleep(0.002)
                b = bytes(L.data)
                if len(b) >= 5 and b[1] == 0x83 and len(b) >= 5: break
                if len(b) >= 5 and b[1] == 3 and len(b) >= 3 + b[2] + 2: break
            b = bytes(L.data)
            crc_ok = len(b) >= 5 and crc16(b[:-2]) == (b[-2] | (b[-1] << 8))
            if crc_ok and b[0] == addr and b[1] == 3 and len(b) == 5 + b[2]:
                good.append((reg, b.hex())); lat.append(((L.stamps[-1][0]) - t) * 1000)
            elif crc_ok and b[0] == addr and b[1] == 0x83:
                exc += 1                     # poprawny wyjatek Modbus (np. brak rejestru) - nie liczony jako odpowiedz
            elif b: bad += 1
            await asyncio.sleep(0.05)
        print(f"rejestry 0..{n - 1}: poprawne odpowiedzi {len(good)}, wyjatki Modbus {exc}, zle {bad}, brak {n - len(good) - bad - exc}")
        if bad: print("UWAGA: sa bledne odpowiedzi (zly CRC / adres / dlugosc)")
        if lat:
            lat.sort()
            print("opoznienie zapytanie->koniec odpowiedzi [ms]: min %.0f med %.0f max %.0f" % (lat[0], lat[len(lat) // 2], lat[-1]))
        for g in good[:8]: print("  reg", g[0], g[1])
        print(await L.cmd("!COUNT\n")); print(await L.cmd("!INFO\n"))


async def run_raw(baud, sec):
    async with BleakClient(await connect(), timeout=20) as c:
        L = Link(c); await L.start()
        print(await L.fmt(f"!FMT {baud} 8 N 1\n"))
        L.data.clear()
        await asyncio.sleep(sec)
        print(f"{baud} bd, {sec} s: {len(L.data)} B; pierwsze 32 B: {bytes(L.data[:32]).hex()}")
        print(await L.cmd("!COUNT\n"))


def hdlc_frame(ctrl, info=b"", dst=0x03, src=0x21):
    ln = 2 + 1 + 1 + 1 + (2 + len(info) + 2 if info else 2)
    hdr = bytes([0xA0 | (ln >> 8), ln & 0xFF, dst, src, ctrl])
    if info:
        h = crc_x25(hdr)
        body = hdr + bytes([h & 0xFF, h >> 8]) + info
    else:
        body = hdr
    f = crc_x25(body)
    return b"\x7e" + body + bytes([f & 0xFF, f >> 8]) + b"\x7e"


def snrm(max_info=128):
    p = bytes([5, 1, max_info, 6, 1, max_info, 7, 4, 0, 0, 0, 1, 8, 4, 0, 0, 0, 1])
    return hdlc_frame(0x93, bytes([0x81, 0x80, len(p)]) + p)


def ua_ok(b):
    """Ramka UA licznika (7E..7E, control 0x73) z poprawnym FCS naglowka i ramki."""
    if len(b) < 9 or b[0] != 0x7E or b[-1] != 0x7E:
        return False
    x = b[1:-1]
    ln = ((x[0] & 7) << 8) | x[1]
    if ln != len(x) or x[4] != 0x73:
        return False
    h = crc_x25(x[:5])
    t = crc_x25(x[:-2])
    return x[5:7] == bytes([h & 0xFF, h >> 8]) and x[-2:] == bytes([t & 0xFF, t >> 8])


async def run_dlms(n):
    async with BleakClient(await connect(), timeout=20) as c:
        L = Link(c); await L.start()
        print(await L.cmd("!RESET\n"), "|", await L.fmt("!FMT 19200 8 N 1\n"))
        await asyncio.sleep(0.5)
        ok = 0; lat = []
        for i in range(n):
            L.data.clear(); L.stamps.clear()
            t = time.perf_counter()
            await L.write(snrm())
            while time.perf_counter() - t < 1.0:
                await asyncio.sleep(0.002)
                b = bytes(L.data)
                if len(b) > 2 and b[-1] == 0x7E and ua_ok(b): break
            b = bytes(L.data)
            if ua_ok(b):
                ok += 1; lat.append((L.stamps[-1][0] - t) * 1000)
            else:
                print(f"  #{i}: bledna/brak odpowiedzi: {b.hex() or '-'}")
            await L.write(hdlc_frame(0x53))   # DISC - konczy skojarzenie
            await asyncio.sleep(0.4)
        print(f"SNRM: poprawne UA {ok}/{n}")
        if lat:
            lat.sort()
            print("opoznienie SNRM->UA [ms]: min %.0f med %.0f max %.0f" % (lat[0], lat[len(lat) // 2], lat[-1]))
        print(await L.cmd("!COUNT\n")); print(await L.cmd("!INFO\n"))


if __name__ == "__main__":
    m = sys.argv[1] if len(sys.argv) > 1 else "sml"
    if m == "sml": asyncio.run(run_sml(float(sys.argv[2]) if len(sys.argv) > 2 else 30))
    elif m == "modbus":
        fm = sys.argv[4].upper() if len(sys.argv) > 4 else "E1"   # format znaku: E1 (domyslnie), N2, N1 ...
        if len(fm) != 2 or fm[0] not in "NEO" or fm[1] not in "12": sys.exit("format: N2 | E1 | N1 | O1 | E2 ...")
        asyncio.run(run_modbus(int(sys.argv[2]) if len(sys.argv) > 2 else 1, int(sys.argv[3]) if len(sys.argv) > 3 else 40, fm[0], int(fm[1])))
    elif m == "dlms": asyncio.run(run_dlms(int(sys.argv[2]) if len(sys.argv) > 2 else 10))
    elif m == "surowy": asyncio.run(run_raw(int(sys.argv[2]) if len(sys.argv) > 2 else 9600, float(sys.argv[3]) if len(sys.argv) > 3 else 10))
    else: sys.exit(__doc__)
