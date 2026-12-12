"""INAV's OSD as it comes in the MSP_SIMULATOR replies (fc_msp.c, mspWriteSimulatorOSD): each reply carries a piece of
the screen, so the whole screen builds up over a few frames.

After the attitude: 255 (the format), then 0 if INAV has no OSD to send, else rows, cols, the row and column the piece
starts at, and the characters, run-length coded:
  - a byte c: character c, once;
  - 255 c: switch the character bank (high: characters 256-511), then c once;
  - 0 cmd c: bit 7 switches blinking, bit 6 the bank, bits 0-5 repeat c that many times; 0 0 ends the piece.
The bank and the blinking start low and off in every piece."""

BLINK = 0x200


class Screen:
    def __init__(self):
        self.rows = self.cols = 0
        self.chars = []          # rows * cols values: character (0-511) | BLINK
        self.updated = 0

    def feed(self, data):
        """data: the reply's bytes after the attitude. True if a piece was read."""
        if len(data) < 2 or data[0] != 255 or data[1] == 0:
            return False
        if len(data) < 5:
            return False
        rows, cols, y, x = data[1], data[2], data[3], data[4]
        if rows == 0 or cols == 0:
            return False
        if (rows, cols) != (self.rows, self.cols):
            self.rows, self.cols = rows, cols
            self.chars = [32] * (rows * cols)
        pos = y * cols + x
        high = blink = False
        i = 5
        total = rows * cols

        def put(c, n):
            nonlocal pos
            for _ in range(n):
                self.chars[pos % total] = (c + (256 if high else 0)) | (BLINK if blink else 0)
                pos += 1

        while i < len(data):
            b = data[i]
            if b == 255:
                if i + 1 >= len(data):
                    break
                high = not high
                put(data[i + 1], 1)
                i += 2
            elif b == 0:
                if i + 2 > len(data):
                    break
                cmd = data[i + 1]
                if cmd == 0:
                    break
                if i + 2 >= len(data):
                    break
                if cmd & 128:
                    blink = not blink
                if cmd & 64:
                    high = not high
                put(data[i + 2], cmd & 63)
                i += 3
            else:
                put(b, 1)
                i += 1
        self.updated += 1
        return True

    def text(self):
        """The screen as rows of text, characters over 127 shown as '#': for logs and tests."""
        out = []
        for r in range(self.rows):
            row = self.chars[r * self.cols:(r + 1) * self.cols]
            out.append("".join(chr(c & 0x1FF) if 32 <= (c & 0x1FF) < 127 else ("#" if c & 0x1FF else " ") for c in row))
        return out

    def pack(self):
        """rows, cols and the characters as bytes (two per character), for the overlay."""
        import struct
        return struct.pack("<BB%dH" % len(self.chars), self.rows, self.cols, *self.chars)

    @staticmethod
    def unpack(data):
        import struct
        rows, cols = data[0], data[1]
        return rows, cols, list(struct.unpack_from("<%dH" % (rows * cols), data, 2))


FONT_URL = "https://raw.githubusercontent.com/iNavFlight/inav-configurator/master/resources/osd/analogue/%s.mcm"
GLYPH_W, GLYPH_H = 12, 18


def read_mcm(path):
    """An analogue OSD font (MAX7456 .mcm): 512 glyphs of 12x18 pixels, each a bytes of rows of 0 black, 1 white,
    2 transparent."""
    with open(path, encoding="ascii") as f:
        lines = f.read().split()
    if not lines or lines[0] != "MAX7456":
        raise ValueError("%s is not a MAX7456 font" % path)
    data = [int(b, 2) for b in lines[1:]]
    glyphs = []
    for c in range(len(data) // 64):
        px = bytearray()
        for b in data[c * 64:c * 64 + GLYPH_W * GLYPH_H // 4]:
            for shift in (6, 4, 2, 0):
                v = (b >> shift) & 3
                px.append(0 if v == 0 else 1 if v == 2 else 2)
        glyphs.append(bytes(px))
    return glyphs


def find_font(given=None, log=print, name="bold"):
    """An analogue OSD font (.mcm), INAV's "bold" by default as in the X-Plane plugin: the one given, an INAV
    Configurator's, or a copy downloaded once from INAV Configurator's repository into a cache."""
    import os
    import urllib.request
    if given:
        if not os.path.isfile(given):
            raise SystemExit("no OSD font %s" % given)
        return given
    candidates = []
    for root in (os.environ.get("ProgramFiles", ""), os.environ.get("ProgramFiles(x86)", ""),
                 os.path.join(os.environ.get("LOCALAPPDATA", ""), "Programs")):
        candidates.append(os.path.join(root, "INAV Configurator", "resources", "osd", "analogue", name + ".mcm"))
    cache = os.path.join(os.path.expanduser("~"), ".cache", "inavsim", name + ".mcm")
    candidates.append(cache)
    for c in candidates:
        if os.path.isfile(c):
            return c
    log("OSD: downloading INAV's %s font into %s (once)" % (name, cache))
    os.makedirs(os.path.dirname(cache), exist_ok=True)
    with urllib.request.urlopen(FONT_URL % name, timeout=30) as r:
        data = r.read()
    # written whole under another name first, so an interrupted download is never taken for the font
    with open(cache + ".part", "wb") as f:
        f.write(data)
    os.replace(cache + ".part", cache)
    return cache
