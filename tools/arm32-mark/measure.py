"""Measure ARMv7 mark loops on the native host with a counterbalanced order."""
import json
import hashlib
import os
from pathlib import Path
import random
import re
import shutil
import signal
import statistics
import subprocess
import tempfile
import time

CPU = os.environ['BENCHMARK_CPU']
REPORT = Path(os.environ['BENCHMARK_OUTPUT_DIR'])
ENGINE = Path(os.environ['ESCARGOT_ENGINE'])
BIN = ENGINE.parent / 'build-arm32/arm32-mark'
RUNTIME = os.environ['BENCHMARK_RUNTIME_DIRECTORY']
LOADER = os.environ['BENCHMARK_RUNTIME_LOADER']
WTB = Path(os.environ['BENCHMARK_HARNESS']) / 'test/web-tooling-benchmark'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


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
    return dict(js_ms=found['ms'], mark_ms=sum(ms), events=len(ms), completed=b[2]-a[2],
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


def measure(work, block, tag, mode, case, script, expected):
    key = f'{case}-{mode}-{block}-{tag}'
    exe = work / 'escargot'
    shutil.copy2(BIN / (tag + ('-timed' if case != 'wtb' else '-release')), exe)
    flag = '--gc-incremental' if mode == 'mprotect' else '-f'
    env = dict(PATH='/usr/bin:/bin', LANG='C', GC_USE_GETWRITEWATCH='0',
               BENCH_PAD='x' * (32 * block))
    env['LD_LIBRARY_PATH'] = RUNTIME
    print('START', key, flush=True)
    with (REPORT / (key + '.log')).open('w') as out:
        cmd = ['taskset', '-c', CPU, LOADER, '--library-path', RUNTIME, exe, flag, script]
        begin = time.monotonic()
        with subprocess.Popen(cmd, env=env, cwd=WTB if case == 'wtb' else work,
                              stdin=subprocess.DEVNULL, stdout=out, stderr=subprocess.STDOUT) as proc:
            # Wait for exit directly, without the polling delay of a timed wait.
            signal.alarm(750)
            try:
                _, status, usage = os.wait4(proc.pid, 0)
                duration = time.monotonic() - begin
                proc.returncode = os.waitstatus_to_exitcode(status)
            except BaseException:
                proc.kill()
                raise
            finally:
                signal.alarm(0)
            if proc.returncode:
                raise subprocess.CalledProcessError(proc.returncode, cmd)
    row = dict(block=block, tag=tag, mode=mode, case=case, seconds=duration,
               cpu_seconds=usage.ru_utime+usage.ru_stime, user_seconds=usage.ru_utime,
               sys_seconds=usage.ru_stime, minflt=usage.ru_minflt, maxrss=usage.ru_maxrss)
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


def timeout(signum, frame):
    raise TimeoutError('benchmark exceeded 750 seconds')


def main():
    signal.signal(signal.SIGALRM, timeout)
    assert os.environ['BENCHMARK_ARCHITECTURE'] == 'arm32'
    records = json.loads((BIN / 'builds.json').read_text())
    for tag, item in records.items():
        for suffix in ('timed', 'release'):
            binary = BIN / f'{tag}-{suffix}'
            assert digest(binary) == item[binary.name]
            assert binary.read_bytes()[:5] == b'\x7fELF\x01'
        shutil.copyfile(BIN / (tag + '.asm'), REPORT / (tag + '.asm'))
    shutil.copyfile(BIN / 'builds.json', REPORT / 'builds.json')
    start = time.monotonic()
    with tempfile.TemporaryDirectory(dir=ENGINE.parent, prefix='mark-') as path:
        work = Path(path)
        scripts = graph_inputs(work)
        rows = []
        for block in range(4):
            for i, (case, (script, expected)) in enumerate(scripts.items()):
                for j, mode in enumerate(('mprotect', 'default')):
                    order = list(records)
                    random.Random(104729 + block // 2 * 257 + i * 11 + j).shuffle(order)
                    if block % 2:
                        order.reverse()
                    for tag in order:
                        rows.append(measure(work, block, tag, mode, case, script, expected))
            print('Block', block, 'done in', round(time.monotonic()-start), 's total', flush=True)
        summary = {}
        for tag in records:
            summary[tag] = {}
            for mode in ('mprotect', 'default'):
                groups = [[r for r in rows if r['block'] == b and r['tag'] == tag
                           and r['mode'] == mode] for b in range(4)]
                summary[tag][mode] = {
                    k: statistics.geometric_mean(sum(x[k] for x in group) for group in groups)
                    for k in ('mark_ms', 'js_ms', 'seconds', 'events')}
        (REPORT / 'screen.json').write_text(json.dumps(summary, indent=2))

        def rank(tag):
            return sum(summary[tag][m][k]/summary['base'][m][k]
                       for m in ('mprotect', 'default') for k in ('js_ms', 'mark_ms'))

        lead = min((t for t in records if t not in ('base', 'core')), key=rank)
        print('Graph challenger', lead, 'total seconds', time.monotonic()-start, flush=True)
        wtb = wtb_input(work)
        for mode, pairs in (('mprotect', 4), ('default', 2)):
            for block in range(pairs):
                order = ['base', 'core', lead] if block < 2 else ['core', lead, 'base']
                if block % 2:
                    order.reverse()
                for tag in order:
                    measure(work, block, tag, mode, 'wtb', wtb, None)


if __name__ == '__main__':
    main()
