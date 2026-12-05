"""Check ELF strings/imports of the production bridge and shim."""
from pathlib import Path
import struct
import sys


def dynamic_strings(data):
    # ELF32 little-endian ARM; inspect .dynstr, not DWARF header declarations.
    assert data[:6] == b"\x7fELF\x01\x01"
    shoff = struct.unpack_from("<I", data, 32)[0]
    stride, count, names = struct.unpack_from("<HHH", data, 46)
    sections = [struct.unpack_from("<10I", data, shoff + i * stride) for i in range(count)]
    def contents(section):
        return data[section[4]:section[4] + section[5]]
    table = contents(sections[names])
    return contents(next(s for s in sections if table[s[0]:].split(b"\0", 1)[0] == b".dynstr"))


root = Path(sys.argv[1])
for name, forbidden in {
    'hud_bridge': (b'--spy', b'vmostDebugFilterOpen', b'[SPY_', b'--log', b'\0fopen\0', b'hud_bridge_events.log'),
    'carplay-shim.so': (b'carplay_shim.log', b'\0ftruncate\0', b'\0open\0'),
    'apnl6-hud-shim.so': (b'\0fopen\0', b'\0open\0', b'\0ftruncate\0'),
}.items():
    data = (root / name).read_bytes()
    for marker in forbidden:
        target = dynamic_strings(data) if marker.startswith(b"\0") else data
        assert marker not in target, (name, marker)
    assert b'/tmp/hud_log_ingest.sock' in data, name
print('Stream-only diagnostic binary checks passed')
