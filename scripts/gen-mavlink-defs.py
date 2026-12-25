"""Dump the official ardupilotmega dialect (which includes common) to JSON for the JS codec.
Run: uv run --no-project --python 3.12 --with pymavlink python scripts/gen-mavlink-defs.py"""
import json, pathlib
from pymavlink.dialects.v20 import ardupilotmega as m
out = {}
for mid, cls in sorted(m.mavlink_map.items()):
    # fieldnames is XML order, ordered_fieldnames is wire order; extensions trail both.
    fields = []
    for name, typ, n, in zip(cls.fieldnames, cls.fieldtypes, [0]*len(cls.fieldnames)):
        w = cls.ordered_fieldnames.index(name)
        fields.append([name, typ, cls.array_lengths[w]])
    ext = None
    base = cls.unpacker.size
    out[mid] = {"name": cls.msgname, "crc": cls.crc_extra, "fields": fields, "wire": cls.ordered_fieldnames, "size": base}
enums = {}
for e in ["MAV_CMD","MAV_TYPE","MAV_STATE","MAV_RESULT","MAV_SEVERITY","MAV_FRAME","MAV_MISSION_RESULT","GPS_FIX_TYPE","PLANE_MODE","COPTER_MODE"]:
    if e in m.enums: enums[e] = {k: v.name for k, v in m.enums[e].items() if not v.name.endswith("ENUM_END")}
p = pathlib.Path(__file__).parent.parent/"server/mavlink/dialect.json"
p.write_text(json.dumps({"messages": out, "enums": enums}, separators=(",",":")))
print(len(out), "messages", p.stat().st_size, "bytes")
