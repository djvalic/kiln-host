#!/usr/bin/env python3
# Test vectors for kiln-host's json (src/pyval.rs) from CPython's json
# module, as klippy's webhooks.py uses it (msgspec is not in the image):
# json.loads of request bytes and str, json.dumps with the default, the
# sorted and webhooks' compact separators. The Rust tests (pyval.rs,
# `json_cpython_vectors`) replay every line.
#
# usage: python3 rust/kiln-host/tests/gen_json.py > rust/kiln-host/tests/json_vectors.txt
#
# Lines (tab separated, text fields hex-encoded):
#   L  INPUT_BYTES  ok  OUT        json.loads(bytes); OUT = the value as
#                                  json.dumps(v, separators=(',', ':'))
#   S  INPUT_UTF8   ...            json.loads(str)
#      ...          err TYPE MSG   the exception (traceback name, str(e))
#      ...          unsupported    the value has a lone surrogate (a
#                                  kiln-host limit)
#   D  FMT  SRC  ok OUT            json.dumps(eval(SRC)), FMT default,
#                                  sorted or compact; SRC a Python literal
#                                  where the string '__nan__' is a NaN
#      ...          err TYPE MSG NOTES   (NOTES: e.__notes__ joined by \x1f)
import json, random, sys

def h(b):
    if isinstance(b, str):
        b = b.encode('utf-8')
    return b.hex() or '-'

def exc_type(e):
    t = type(e)
    if t.__module__ == 'builtins':
        return t.__qualname__
    return t.__module__ + '.' + t.__qualname__

def has_lone(v):
    if isinstance(v, str):
        return any(0xd800 <= ord(c) < 0xe000 for c in v)
    if isinstance(v, list):
        return any(has_lone(x) for x in v)
    if isinstance(v, dict):
        return any(has_lone(k) or has_lone(x) for k, x in v.items())
    return False

def compact(v):
    return json.dumps(v, separators=(',', ':'))

out = []
seen = set()
def loads_case(kind, doc):
    key = (kind, doc)
    if key in seen:
        return
    seen.add(key)
    try:
        v = json.loads(doc)
    except RecursionError:
        return
    except Exception as e:
        res = 'err\t%s\t%s' % (exc_type(e), h(str(e)))
    else:
        res = 'unsupported' if has_lone(v) else 'ok\t' + h(compact(v))
    out.append('%s\t%s\t%s' % (kind, h(doc), res))

def dumps_case(fmt, src):
    def fix(v):
        if v == '__nan__':
            return float('nan')
        if isinstance(v, list):
            return [fix(x) for x in v]
        if isinstance(v, tuple):
            return tuple(fix(x) for x in v)
        if isinstance(v, dict):
            return {fix(k): fix(x) for k, x in v.items()}
        if isinstance(v, set):
            return {fix(x) for x in v}
        return v
    import ast
    v = fix(ast.literal_eval(src))
    kw = {'default': {}, 'sorted': {'sort_keys': True},
          'compact': {'separators': (',', ':')}}[fmt]
    try:
        s = json.dumps(v, **kw)
    except Exception as e:
        notes = '\x1f'.join(getattr(e, '__notes__', []))
        res = 'err\t%s\t%s\t%s' % (exc_type(e), h(str(e)), h(notes))
    else:
        res = 'ok\t' + h(s)
    out.append('D\t%s\t%s\t%s' % (fmt, h(src), res))

VALID = [
    '{}', '[]', '{"a":1}', ' {"id": 1, "method": "info", "params": {}} ',
    '{"id":7,"method":"objects/query","params":{"objects":{"toolhead":null,"gcode_move":["position","speed"]}}}',
    '[1,2.5,-0,-0.0,0.1,1e16,1E-7,1e400,-1e400,5e-324,1.7976931348623157e308,2.5e-5,123456789012345678]',
    '[NaN,Infinity,-Infinity]', 'true', 'false', 'null', '"x"', '0', '-1', '3.0',
    '170141183460469231731687303715884105727', '170141183460469231731687303715884105728',
    '-170141183460469231731687303715884105728', '-170141183460469231731687303715884105729',
    '123456789012345678901234567890123456789012345678901234567890',
    '[1e5, 1E+5, 1e-5, 0e0, 0.0e-0, 10.25e+2]',
    '{"a":1,"b":2,"a":3}', '{"a":{"x":1},"a":[2]}', '{"":0}',
    '"\\u00e9\\u20ac\\ud83d\\ude00\\/\\b\\f\\n\\r\\t\\"\\\\"', '"\\u0000"', '"\\uD83D\\uDE00"',
    '"é€\U0001f600\x7f"', '"\\ud800"', '"\\udc00"', '"\\ud800\\u0041"', '"\\ud800x"',
    '"\\ud83d\\ude00\\ud83d"', '"a\\ud800\\udbff\\udfff"',
    '\t\n\r [1 ,\n 2 ] \n', '[[[[[[[[[[[[[[[[[[[[1]]]]]]]]]]]]]]]]]]]]',
    '{"m": "' + 'x' * 5000 + '"}', '[' + ','.join(str(i) for i in range(300)) + ']',
]
# long numbers: bytes only
HUGE = ['1' * 4300, '-' + '1' * 4300, '1' * 4301, '-' + '1' * 4301, '1' * 5000 + '.5', '0.' + '0' * 400 + '1']
BAD = [
    '', ' ', '[1,]', '{"a":1,}', '{"a" 1}', '{1:2}', '[1 2]', '"abc', '"a\\x"', '"\\u12"',
    '"\\u12g4"', '"\\u12345"', '"\\u1234', '"\\u123"', '"\x01"', '"\x1f"', '"\x7f"', 'nul', 'nulll', '-', '01', '1.',
    '1.e5', '1e', '1e+', '1E-', '-a', '--1', '+1', '.5', '[', '{', '{"a":', '{"a"', '{"a":1', '[1', '[1,',
    '-NaN', 'nan', 'inf', 'Infinityx', '-Infinity1', 'NaN1', ' ﻿1', '﻿{}', '{} x', '{}{}',
    '[1,,2]', '[,1]', '{,}', '{"a":1,,"b":2}', '{"a":1 "b":2}', '{"a":1, }', '[1, ]', '["a\\', '["a\\"]',
    'é', '[é]', '{"é":1, é}', '"é\x01"', '\n\n  [1,\n  2,\n  x]', 'a\nb', '{"a":\n\n"é\\q"}',
    '{"a":[1,2,{"b":tru}]}', '[1]]', '"\\ud800\\u12"', '"\\ud800\\uZZZZ"', '"\\ud800\\u00"',
    '"\\ud800\\', '"\\ud800\\u', '"\\', '[1e400x]', '[-0x1]', '[0x10]', '[00]', '[-01]', '[1.5.5]',
]
for d in VALID + BAD:
    loads_case('S', d)
    loads_case('L', d.encode('utf-8'))
for d in HUGE:
    loads_case('L', d.encode('utf-8'))

# request-shaped bytes, encodings and decode errors
BYTES = [
    b'\xef\xbb\xbf{}', b'\xef\xbb\xbf\xef\xbb\xbf{}', b'\xef\xbb\xbf', b'\xef\xbb', b'\xff', b'\xfe',
    b'{"a":"\xc3"}', b'{"a":"\xc3\xa9"}', b'\x80', b'\xc0\xaf', b'\xc1', b'\xc2', b'\xc2A',
    b'\xe0\x80\x80', b'\xe0\xa0', b'\xe0\xa0\x80', b'\xe2\x82', b'\xe2\x82A', b'\xe2\x82\xac',
    b'"\xed\x9f\xbf"', b'"\xed\xa0\x80"', b'"\xed\xa0"', b'"\xed\xa0', b'\xed\xa0', b'\xed\xbf\xbf',
    b'"\xed\xa0\x80\xed\xb0\x80"', b'\xed\xa0\x80', b'"\xed\xa0A"',
    b'\xf0\x90\x80\x80', b'"\xf0\x9f\x98\x80"', b'\xf0\x80\x80\x80', b'\xf0\x90', b'\xf0\x90\x80', b'\xf4\x90\x80\x80',
    b'\xf5\x80\x80\x80', b'\xf8', b'\xfe\xff', b'\xff\xfe', b'{"x":1}\xff', b'[1,\n2,\xc3(]',
    b'{"a":1}\x00', b'\x00{', b'{\x00', b'\x00', b'\x00\x00', b'{\x00}\x00', b'\x00{\x00}',
    b'\x00\x00\x00{', b'{\x00\x00\x00', b'{\x00\x00\x00}\x00\x00\x00', b'\x00\x00\x00{\x00\x00\x00}',
    b'{\x00}', b'{\x00}\x00\x00', b'\x00{\x00}\x00', b'{\x00"\x00', b'\x00{\x00',
    b'\xff\xfe{\x00}\x00', b'\xfe\xff\x00{\x00}', b'\xff\xfe{\x00}', b'\xff\xfe\x00\x00{\x00\x00\x00}\x00\x00\x00',
    b'\x00\x00\xfe\xff\x00\x00\x00{\x00\x00\x00}', b'\xff\xfe\x00\x00{\x00\x00\x00}\x00\x00',
    b'\xff\xfe\x00\xd8', b'\xff\xfe"\x00\x00\xd8"\x00', b'\xff\xfe"\x00\x00\xdc"\x00', b'\xff\xfe"\x00\x00\xd8\x00\xdc"\x00',
    b'\xff\xfe"\x00\x00\xd8', b'\xff\xfe"\x00\x00\xd8"', b'\xff\xfe"\x00\x3d\xd8\x00\xde"\x00',
    b'"\x00\x00\xd8"\x00', b'\x00"\xd8\x00\x00"', b'"\x00\x00\x00\x00\xd8\x00\x00"\x00\x00\x00',
    b'"\x00\x00\x00\x00\x00\x11\x00"\x00\x00\x00', b'"\x00\x00\x00\xff\xff\xff\xff"\x00\x00\x00',
    b'\xff\xfe\x00\x00"\x00\x00\x00\x00\x00\x11\x00"\x00\x00\x00', b'\xff\xfe\x00\x00"\x00\x00\x00\x00\xd8\x00\x00"\x00\x00\x00',
    b'{"a":1}\x03', b'\x03', b'\t{"id":1}\n',
]
for b in BYTES:
    loads_case('L', b)
for enc in ['utf-16-le', 'utf-16-be', 'utf-32-le', 'utf-32-be', 'utf-16', 'utf-32']:
    for d in ['{"id":1,"method":"info","params":{"a":"é\U0001f600"}}', '[1,2', '{"a":tru}', '[]x', '"\\ud800"']:
        b = d.encode(enc)
        loads_case('L', b)
        loads_case('L', b[:-1])
        loads_case('L', b + b'\x00')

# mutations of request-like documents (deterministic)
rnd = random.Random(20261128)
SEEDS = ['{"id": 12, "method": "objects/subscribe", "params": {"objects": {"toolhead": ["position", "homed_axes"], "webhooks": null}, "response_template": {"x": [1.5, -2e3, true, null]}}}',
         '{"method":"gcode/script","params":{"script":"G1 X10 \\u00e9\\n"},"id":"a\\"b"}',
         '[{"a":[]},{"b":{}},"\\ud83d\\ude00",-0.5e-3,NaN,-Infinity]']
CH = list('{}[]":,\\ -+.eE0123456789tfnaNIu\n\té') + ['\x01', '\x7f', ' ']
for n in range(1200):
    d = rnd.choice(SEEDS)
    for _ in range(rnd.randint(1, 3)):
        p = rnd.randrange(len(d) + 1)
        op = rnd.randrange(3)
        if op == 0:
            d = d[:p] + rnd.choice(CH) + d[p:]
        elif op == 1:
            d = d[:p] + d[p + 1:]
        else:
            d = d[:p] + rnd.choice(CH) + d[p + 1:]
    if n % 2:
        loads_case('S', d)
    else:
        loads_case('L', d.encode('utf-8'))
for _ in range(500):
    b = bytearray(rnd.choice(SEEDS).encode('utf-8'))
    for _ in range(rnd.randint(1, 3)):
        p = rnd.randrange(len(b))
        b[p] = rnd.choice([0, 0x80, 0xbf, 0xc2, 0xc3, 0xe0, 0xe2, 0xed, 0xf0, 0xf4, 0xff, rnd.randrange(256)])
    loads_case('L', bytes(b))

D = [
    "None", "True", "False", "0", "-1", "1.0", "-0.0", "0.1", "1e16", "1e-05", "1.5e+300", "5e-324",
    "1e999", "-1e999", "'__nan__'", "123456789012345678901234567890", "-170141183460469231731687303715884105727",
    "''", "'a\"b\\\\c'", "'\\x00\\x01\\x1f\\x7f\\x80\\xff'", "'\\b\\f\\n\\r\\t'", "'\\u2028\\u00e9\\u20ac'",
    "'\\U0001f600\\U0010ffff'", "'/'", "[]", "{}", "()", "(1,)", "[1, [2, (3, {})]]",
    "{'b': 1, 'a': 2, 'c': {'z': [], 'y': None}}", "{1: 'a', 2.5: 'b', True: 'c', None: 'd', '1': 'e'}",
    "{'__nan__': 1, 1e999: 2, -1e999: 3, -0.0: 4, 1e16: 5}", "{False: 0, 0.5: 1}",
    "{(1, 2): 3}", "{'a': {(1,): 2}}", "[{'x': [1, b'y']}]", "{'s': {1, 2}}", "b'x'", "{1, 2}",
    "[1, 2, {'k': (b'z',)}]", "({'a': [{'b': {1}}]},)",
    "{'b': 1, 'a': 2}", "{2: 'x', 1: 'y', 3: 'z'}", "{1: 1, 'a': 2}", "{'a': 2, 1: 1}", "{None: 1, 1: 2}",
    "{True: 1, 0.5: 2, -3: 3}", "{'é': 1, 'e': 2, 'z': 3, 'É': 4}",
    "{'params': {'response': 'ok'}, 'x': [1.5, -2e+300]}",
]
for src in D:
    for fmt in ('default', 'sorted', 'compact'):
        dumps_case(fmt, src)
# sort_keys: list.sort's compares with a NaN key and keys of mixed types
POOL = ["'__nan__'", '1e999', '-1e999', '0.5', '-2', '3', '7.25', '1e16', '-0.0', "'a'", "'b'", 'None', 'False']
for n in range(300):
    keys = rnd.sample(POOL, rnd.randint(2, 9))
    if n % 3:
        keys = [k for k in keys if k not in ("'a'", "'b'", 'None')] or ['1', '2']
    dumps_case('sorted', '{' + ', '.join('%s: %d' % (k, i) for i, k in enumerate(keys)) + '}')

sys.stdout.write('# generated by gen_json.py with Python %s\n' % sys.version.split()[0])
sys.stdout.write('\n'.join(out) + '\n')
