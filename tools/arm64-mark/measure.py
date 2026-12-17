"""Compare compressed mark target hints on the native ARM benchmark runner."""

import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import statistics
import subprocess
import tempfile
import time

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parents[1]
GC = SOURCE / 'third_party/GCutil'
CPU = os.environ['BENCHMARK_CPU']
REPORT = Path(os.environ['BENCHMARK_OUTPUT_DIR'])
ENGINE = Path(os.environ['ESCARGOT_ENGINE'])
WTB = Path(os.environ['BENCHMARK_HARNESS']) / 'test/web-tooling-benchmark'
ORDER = [
    ('base', 'strm', 'off', 'keep'),
    ('strm', 'keep', 'base', 'off'),
    ('keep', 'off', 'strm', 'base'),
    ('off', 'base', 'keep', 'strm'),
]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def apply_patch(root, name):
    subprocess.run(['git', 'apply', '--unidiff-zero', HERE / name], cwd=root, check=True)


def build_all(work):
    files = [GC / 'mark.c', GC / 'typd_mlc.c', SOURCE / 'src/shell/Shell.cpp',
             SOURCE / 'src/runtime/ThreadLocal.cpp']
    original = {path: path.read_bytes() for path in files}
    flags = json.loads((ENGINE.parent / 'compile_commands.json').read_text())
    mark = next(x for x in flags if x['file'].endswith('/mark.c'))
    assert '-DESCARGOT_USE_32BIT_IN_64BIT' in mark['command']
    assert '-DNO_PREFETCH' not in mark['command']
    bins = {}
    try:
        apply_patch(GC, 'targets.patch')
        code = files[0].read_text()
        guard = '#    if defined(__x86_64__) && !defined(NO_PREFETCH)'
        assert code.count(guard) == 1
        keep = code.replace(guard, guard.replace('__x86_64__', '__aarch64__'))
        begin = code.index('  /* Only prefetch objects newly queued')
        end = code.index('  return next;', begin)
        off = code[:begin] + code[end:]
        target = files[1].read_bytes()
        variants = {'base': original[files[0]], 'strm': code.encode(),
                    'keep': keep.encode(), 'off': off.encode()}
        for timed in (False, True):
            if timed:
                apply_patch(SOURCE, 'timing.patch')
            for tag, blob in variants.items():
                files[0].write_bytes(blob)
                files[1].write_bytes(original[files[1]] if tag == 'base' else target)
                subprocess.run(['cmake', '--build', ENGINE.parent, '--target',
                                'escargot', '--parallel', '6'], check=True)
                out = work / (tag + ('-timed' if timed else '-release'))
                subprocess.run(['strip', '-o', out, ENGINE], check=True)
                out.chmod(0o755)
                bins[timed, tag] = out
                print('BUILT', out.name, digest(out), digest(files[0]), flush=True)
                if not timed:
                    asm = subprocess.check_output(['objdump', '-d', '--disassemble=GC_mark_from',
                                                   ENGINE], text=True)
                    (REPORT / (tag + '-marker.asm')).write_text(asm)
                    print('HINTS', tag, re.findall(r'prfm\s+(\w+)', asm), flush=True)
                    subprocess.run(['objcopy', '--dump-section', '.text=' + str(work / (tag + '.text')),
                                    out, work / 'copy.elf'], check=True)
    finally:
        for path, blob in original.items():
            path.write_bytes(blob)
    a, b = [(work / (v + '.text')).read_bytes() for v in ('strm', 'keep')]
    changes = [i for i, (x, y) in enumerate(zip(a, b)) if x != y]
    report = dict(sizes=[len(a), len(b)], differences=len(changes),
                  first=[[i, a[i:i+4].hex(), b[i:i+4].hex()] for i in changes[:10]])
    print('TEXT', report, flush=True)
    (REPORT / 'hint-code.json').write_text(json.dumps(report, indent=2))
    return bins


def graph_inputs(work):
    phases = """var phaseRoots=[], cache=new Array(256), n=24000, sum=0;
for(var i=0;i<n;i++)phaseRoots.push({id:i,x:{v:i},y:{v:-i}});
var t=Date.now();
for(var pass=0;pass<96;pass++){
 var dense=pass>=32 && pass<64;
 for(var j=0;j<n;j++){
  var ix=(j*97+pass)%n, v=(j+pass)&65535;
  var item={v:v,a:[v+1,v+2]};
  cache[j&255]=item;
  if(dense || (j&1023)===0)phaseRoots[ix].x=item;
  sum=(sum+item.a[1]+phaseRoots[ix].x.v)|0;
 }
}
print("PHASES "+JSON.stringify({ms:Date.now()-t,hash:sum,tail:phaseRoots[137].x.v}));
"""
    dense = phases.replace('pass>=32 && pass<64', 'true')
    fixed = phases.replace('var t=', 'var stable=phaseRoots.map(function(r){return r.x;});\nvar t=')
    fixed = fixed.replace('.x=item;', '.x=stable[(ix+pass+997)%n];')
    retention = """var n=16000, slots=[], expected=new Int32Array(n), scratch=new Array(128), log=0;
for(var i=0;i<n;i++)slots.push({v:{key:0,nested:[0,37]}});
var t=Date.now();
for(var epoch=0;epoch<96;epoch++){
 var burst=(epoch%48)>=16 && (epoch%48)<32;
 for(var j=0;j<n;j++){
   var key=(epoch+1)*n+j, at=(j*97+epoch*437)%n;
   var item={key:key,nested:[key, key^37]};
   scratch[(j+epoch)&127]=item;
   if(burst || (j%97===0)){slots[at].v=item;expected[at]=key;}
 }
 if(epoch%4===3){
   for(var k=0;k<n;k++){var v=slots[k].v;
     if(v.key!==expected[k]||v.nested[0]!==expected[k]||v.nested[1]!== (expected[k]^37))throw Error('reference lost');
     log=(Math.imul(log,33)+v.key)|0;
   }
 }
}
print('RETAIN '+JSON.stringify({ms:Date.now()-t,hash:log,tail:expected[58]}));
"""
    scripts = {}
    for name, js, check in [('phases', phases, (-338078272, 20105)),
                            ('dense', dense, (-317390848, 6281)),
                            ('fixed', fixed, (-426594304, 1197)),
                            ('retention', retention, (-1974869628, 1294655))]:
        script = work / (name + '.js')
        script.write_text(js)
        scripts[name] = (script, check)
    return scripts


def read_times(text, mode, expected):
    found = json.loads(re.search(r'^(?:PHASES|RETAIN) (.+)$', text, re.M)[1])
    assert (found['hash'], found['tail']) == expected
    start, end = [re.search('^MASTER_MODE ' + point + ' (.+)', text, re.M)
                  for point in ('initial', 'finish')]
    a, b = [list(map(int, match[1].split())) for match in (start, end)]
    active = int(mode == 'mprotect')
    assert a[:2] == b[:2] == [active, active], (a, b)
    events = [list(map(int, x.split())) for x in
              re.findall('^STOP_INTERVAL (.+)', text[start.end():end.start()], re.M)]
    assert sum(ev[0] == 1 for ev in events) == b[2] - a[2]
    ms = [(ev[3] - ev[2]) / 1e6 for ev in events]
    assert ms and min(ms) >= 0
    return dict(mark_ms=sum(ms), events=len(ms), completed=b[2]-a[2],
                vdb=a[1], max_ms=max(ms), hash=found['hash'], tail=found['tail'])


def wtb_input(work):
    source = (WTB / 'dist/cli.js').read_text()
    assert 'minSamples: 3' in source
    # Retain enough precision for small changes in throughput.
    source = source.replace('hz.toFixed(2)', 'hz.toFixed(8)')
    path = work / 'wtb.js'
    path.write_text(source)
    print('WTB', digest(path), flush=True)
    return path


def measure(work, bins, block, tag, mode, case, script, expected):
    key = f'{case}-{mode}-{block}-{tag}'
    exe = work / 'escargot'
    shutil.copy2(bins[case != 'wtb', tag], exe)
    flag = '--gc-incremental' if mode == 'mprotect' else '-f'
    env = dict(PATH='/usr/bin:/bin', LANG='C', GC_USE_GETWRITEWATCH='0',
               BENCH_PAD='x' * (32 * block))
    if 'LD_LIBRARY_PATH' in os.environ:
        env['LD_LIBRARY_PATH'] = os.environ['LD_LIBRARY_PATH']
    print('START', key, flush=True)
    begin = time.monotonic()
    with (REPORT / (key + '.log')).open('w') as out:
        subprocess.run(['taskset', '-c', CPU, exe, flag, script], env=env,
                       cwd=WTB if case == 'wtb' else work, stdin=subprocess.DEVNULL,
                       stdout=out, stderr=subprocess.STDOUT, timeout=750, check=True)
    row = dict(block=block, tag=tag, mode=mode, case=case, seconds=time.monotonic()-begin)
    text = (REPORT / (key + '.log')).read_text()
    if case == 'wtb':
        values = re.findall(r'^\s*([a-z0-9-]+):\s*([\d.]+)\s+runs/s', text, re.M)
        assert len(values) == 18, values
        row['score'] = float(re.search(r'Geometric mean:\s*([\d.]+)\s+runs/s', text)[1])
        row['tests'] = {name: float(x) for name, x in values}
    else:
        row.update(read_times(text, mode, expected))
    print('DONE', key, round(row['seconds'], 3), row.get('mark_ms', row.get('score')), flush=True)
    with (REPORT / 'hints.jsonl').open('a') as out:
        out.write(json.dumps(row) + '\n')
    return row


def main():
    if os.environ['BENCHMARK_ARCHITECTURE'] != 'arm64':
        print('The compressed slot marker is only used by 64-bit engines.')
        return
    start = time.monotonic()
    with tempfile.TemporaryDirectory(dir=ENGINE.parent.parent, prefix='hints-') as tmp:
        work = Path(tmp)
        bins = build_all(work)
        scripts = graph_inputs(work)
        wtb = wtb_input(work)
        for block in range(len(ORDER)):
            for i, (case, (script, expected)) in enumerate(scripts.items()):
                for mode in ('mprotect', 'default'):
                    for tag in ORDER[(block + i) % len(ORDER)]:
                        measure(work, bins, block, tag, mode, case, script, expected)
        times = []
        for mode in ('mprotect', 'default'):
            for block, order in enumerate(ORDER):
                if times and time.monotonic() - start + 5 * statistics.mean(times) > 130 * 60:
                    print('Reached the time allowance for complete WTB blocks.')
                    return
                for tag in order:
                    row = measure(work, bins, block, tag, mode, 'wtb', wtb, None)
                    times.append(row['seconds'])


if __name__ == '__main__':
    main()
