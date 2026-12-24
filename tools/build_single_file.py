'''Build the one-file version of the driver for the submission (spec 0056).

The rules ask for one Python file. The driver (snakeoil3_gym.py) also reads two data files from maps/.
This script writes a copy of the driver with both files inside it as readable JSON text at the end.
The driving code is not changed; only the two places that open the data files are.

    python tools/build_single_file.py                     -> submission/WeShowSpeed.py, port 3001
    python tools/build_single_file.py --port 3002 --out submission/WeShowSpeed_3002.py

Run it again after every change of the driver or of maps/. Do not edit the built file by hand.
'''
import argparse
import json
import os

ROOT= os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MARK= "# ================ MAIN ================\n"

def swap(text, old, new):
    '''Replace old by new; stop if the driver no longer has exactly one such place.'''
    n= text.count(old)
    if n != 1:
        raise SystemExit('expected 1 place, found %d: %r' % (n, old))
    return text.replace(old, new)

def embed(path, name):
    '''Python source of the JSON file `path` as the string constant `name`, one line per track.'''
    with open(path, encoding='utf-8') as f:
        data= json.load(f)
    head= {k: v for k, v in data.items() if k != 'tracks'}
    rows= ['%s: %s' % (json.dumps(k), json.dumps(v, separators=(',', ':'))) for k, v in data['tracks'].items()]
    text= json.dumps(head)[:-1] + (', ' if head else '') + '"tracks": {\n' + ',\n'.join(rows) + '\n}}'
    if json.loads(text) != data:
        raise SystemExit('data changed while embedding %s' % path)
    if "'''" in text or text.endswith("'"):
        raise SystemExit('cannot quote %s' % path)
    return "%s= r'''%s'''\n" % (name, text)

def build(src, maps, port):
    with open(src, encoding='utf-8') as f:      # universal newlines: LF inside
        t= f.read()
    t= swap(t, 'import json\n', 'import io\nimport json\n')
    t= swap(t, "self.port= 3001\n", "self.port= %d\n" % port)
    for const, fname, var, data in (('MAPDB_FILE', 'track_maps.json', 'f', 'EMBEDDED_TRACK_MAPS'),
                                    ('MAPTUNE_FILE', 'track_tune.json', 'fh', 'EMBEDDED_TRACK_TUNE')):
        t= swap(t, "%s= os.path.join(os.path.dirname(os.path.abspath(__file__)), 'maps', '%s')" % (const, fname),
                "%s= 'inside this file: %s'" % (const, data))
        t= swap(t, "with open(path or %s, encoding='utf-8') as %s:" % (const, var),
                "with (open(path, encoding='utf-8') if path else io.StringIO(%s)) as %s:" % (data, var))
    note= ('# ================ TRACK DATA ================\n'
           '# Geometry of the stock TORCS road tracks and speed corrections for them (JSON, one line per track).\n'
           '# Added by tools/build_single_file.py; the driver recognises the track from its sensors on lap 1.\n')
    t= swap(t, MARK, note + embed(os.path.join(maps, 'track_maps.json'), 'EMBEDDED_TRACK_MAPS')
            + '\n' + embed(os.path.join(maps, 'track_tune.json'), 'EMBEDDED_TRACK_TUNE') + '\n' + MARK)
    compile(t, 'built file', 'exec')
    return t

def main():
    ap= argparse.ArgumentParser(description='Build the one-file driver for the submission.')
    ap.add_argument('--src', default=os.path.join(ROOT, 'snakeoil3_gym.py'), help='driver [snakeoil3_gym.py]')
    ap.add_argument('--maps', default=os.path.join(ROOT, 'maps'), help='folder with the data files [maps]')
    ap.add_argument('--out', default=os.path.join(ROOT, 'submission', 'WeShowSpeed.py'))
    ap.add_argument('--port', type=int, default=3001, help='default port of the built driver [3001]')
    a= ap.parse_args()
    t= build(a.src, a.maps, a.port)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, 'w', encoding='utf-8', newline='\n') as f:
        f.write(t)
    print('%s: %d KB, port %d' % (a.out, len(t.encode('utf-8')) // 1024, a.port))

if __name__ == "__main__":
    main()
