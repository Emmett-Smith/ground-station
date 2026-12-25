"""Frames packed by the official pymavlink library, used to check our codec byte for byte.
Run: uv run --no-project --python 3.12 --with pymavlink python scripts/gen-codec-fixture.py"""
import json, random, pathlib, struct
from pymavlink.dialects.v20 import ardupilotmega as m
random.seed(4)
R = {"uint8_t":(0,255),"int8_t":(-128,127),"uint16_t":(0,65535),"int16_t":(-32768,32767),"uint32_t":(0,2**32-1),"int32_t":(-2**31,2**31-1),"uint64_t":(0,2**50),"int64_t":(-2**50,2**50)}
def val(t):
    if t == "float": return struct.unpack("<f", struct.pack("<f", random.uniform(-1e4, 1e4)))[0]
    if t == "double": return random.uniform(-1e4, 1e4)
    return random.randint(*R[t.replace("_mavlink_version", "")])
out = []
for mid, cls in sorted(m.mavlink_map.items()):
    args = {}
    for name, typ in zip(cls.fieldnames, cls.fieldtypes):
        n = cls.array_lengths[cls.ordered_fieldnames.index(name)]
        if typ == "char": args[name] = "Test text"[:n] if n else "A"
        else: args[name] = [val(typ) for _ in range(n)] if n else val(typ)
    msg = cls(**{k: (v.encode() if isinstance(v, str) else v) for k, v in args.items()})
    mav = m.MAVLink(None, srcSystem=7, srcComponent=9); mav.seq = mid % 256
    out.append({"name": cls.msgname, "fields": args, "v2": msg.pack(mav).hex()})
pathlib.Path(__file__).parent.parent.joinpath("test/pymavlink-frames.json").write_text(json.dumps(out))
print(len(out))
