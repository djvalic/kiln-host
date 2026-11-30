#!/usr/bin/env python3
# Make a synthetic serial stream that exercises the corners the batch-mode
# streams don't reach: every command and response of a dictionary, signed
# and out-of-range ints, C-style (int32) encodings of %u, buffers with
# quotes/escapes/high bytes, unknown enumeration values (?N), output()
# formats, the reserved identify messages, unknown message ids, a string
# running into the trailer, and garbage between blocks.
#
# usage: synth.py KLIPPY_DIR DICT OUT_DICT OUT_STREAM [SEED]
# Encodes with Klipper's own msgproto.py (never modified, only imported).
import json, random, sys

klippy, dict_in, dict_out, stream_out = sys.argv[1:5]
seed = int(sys.argv[5]) if len(sys.argv) > 5 else 1
sys.path.insert(0, klippy)
import msgproto

d = json.load(open(dict_in))
ids = list(d['commands'].values()) + list(d['responses'].values())
nid = max(ids) + 1
d['output'] = {
    "Hello %u from %s": nid,
    "vals %i %hu %c buf=%*s pm=%.*s end": nid + 1,
}
unknown_id = nid + 2
d['enumerations']['synth_zone'] = {"z": [3, 4], "zone10": [100, 2], "only": 7}
# a response that uses the new enumeration (suffix match) and a %s param
d['responses']["synth_report oid=%c my_synth_zone=%hu name=%s"] = nid + 3
open(dict_out, 'w').write(json.dumps(d))

mp = msgproto.MessageParser()
mp.process_identify(open(dict_out, 'rb').read(), decompress=False)
rnd = random.Random(seed)

def rint(signed):
    r = rnd.random()
    if r < 0.3:
        return rnd.randint(0, 95)
    if r < 0.5:
        return rnd.randint(-40, 40) if signed else rnd.randint(96, 20000)
    if r < 0.7:
        return rnd.randint(-(1 << 31), (1 << 31) - 1) if signed else rnd.randint(0, (1 << 32) - 1)
    if r < 0.8:
        return rnd.randint(-5000, -1)          # negative even for %u
    return rnd.choice([0, 1, -1, 0x5f, 0x60, -0x20, -0x21, 0x2fff, 0x3000,
                       -0x1000, -0x1001, 0x17ffff, 0x180000, 0xbffffff,
                       0xc000000, (1 << 31), (1 << 32) - 1])

def rbytes():
    pool = b"ab'\"\\\t\n\r\x00\x7f\x80\xff ~"
    return bytes(rnd.choice(pool) if rnd.random() < 0.6 else rnd.randint(0, 255)
                 for _ in range(rnd.randint(0, 12)))

def c_style(out, v):
    # msgblock.c encode_int: uint32 reinterpreted as int32
    v &= 0xffffffff
    sv = v - (1 << 32) if v >= (1 << 31) else v
    if -(1 << 26) <= sv < (3 << 26):
        msgproto.PT_uint32().encode(out, sv)
    else:
        msgproto.PT_uint32().encode(out, v)

def encode_msg(mf):
    out = list(mf.msgid_bytes)
    types = getattr(mf, 'param_types', [])
    for t in types:
        if isinstance(t, msgproto.Enumeration):
            if rnd.random() < 0.7 and t.enums:
                t.encode(out, rnd.choice(list(t.enums)))
            else:
                t.pt.encode(out, rnd.randint(0, 400))  # may be unknown: ?N
        elif t.is_dynamic_string:
            t.encode(out, rbytes())
        elif not t.signed and rnd.random() < 0.3:
            c_style(out, rint(False))
        else:
            t.encode(out, rint(t.signed))
    return out

formats = [mf for mid, mf in sorted(mp.messages_by_id.items())]
data = bytearray()
seq = 0
def block(payload):
    # encode_msgblock appends the crc as a 2 item list
    global seq
    for x in mp.encode_msgblock(seq, list(payload)):
        data.extend(x if isinstance(x, list) else [x])
    seq += rnd.randint(1, 3)

# every format a few times, packed several per block
work = formats * 4
rnd.shuffle(work)
payload = []
for mf in work:
    m = encode_msg(mf)
    if len(payload) + len(m) > msgproto.MESSAGE_PAYLOAD_MAX:
        block(payload)
        payload = []
        if rnd.random() < 0.05:
            data.extend(rnd.choice([b"\x7e", b"\x00\x10", b"\x08\x11\x7e", b"\x40\x1f\x00\x00\x00"]))
    payload += m
if payload:
    block(payload)
# unknown message id after a known one, and alone
for _ in range(3):
    m = encode_msg(formats[2])
    u = []
    msgproto.PT_int32().encode(u, unknown_id + rnd.randint(0, 50))
    block(m + u + [1, 2, 3])
    block(u)
# a buffer whose length runs into the crc/sync trailer
sr = mp.messages_by_name['synth_report']
block(list(sr.msgid_bytes) + [5, 7, 20, 0x41])
data.extend(b"\x7e\x7e garbage \x05\x10")
open(stream_out, 'wb').write(bytes(data))
