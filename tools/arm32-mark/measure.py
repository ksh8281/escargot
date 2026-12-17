"""Measure ARMv7 mark loops on the native host with a counterbalanced order."""
import json
import hashlib
import os
from pathlib import Path
import random
import re
import shutil
import signal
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


def read_graph(text, expected):
    found = json.loads(re.search(r'^(?:PHASES|RETAIN) (.+)', text, re.M)[1])
    assert (found['hash'], found['tail']) == expected
    return dict(js_ms=found['ms'], hash=found['hash'], tail=found['tail'])


def read_modes(text, mode, timed, wtb):
    start, end = [re.search('^MASTER_MODE ' + point + ' (.+)', text, re.M)
                  for point in ('initial', 'finish')]
    a, b = [list(map(int, match[1].split())) for match in (start, end)]
    active = int(mode == 'mprotect')
    assert a[:2] == [active, active]
    # An unmodified Linux collector can turn off page protection at the
    # protected-region limit. Keep those WTB samples in the stock result.
    assert b[:2] == a[:2] or (wtb and active and b[:2] == [0, 0]), (a, b)
    info = dict(vdb=a[1], vdb_end=b[1], completed=b[2]-a[2], heap_end=b[3])
    limit = re.search(r'^GC_NOTICE 0 (\d+) .*incremental mode is turned off.*maps limit', text, re.M)
    if limit:
        info['limit_heap'] = int(limit[1])
        finished = re.findall(r'^\s*([a-z0-9-]+):\s*[\d.]+\s+runs/s', text[:limit.start()], re.M)
        info['limit_after'] = len(finished)
    if not timed:
        return info
    window = text[start.end():end.start()]
    matches = list(re.finditer('^STOP_INTERVAL (.+)', window, re.M))
    events = [list(map(int, line[1].split())) for line in matches]
    assert sum(ev[0] == 1 for ev in events) == info['completed']
    ms = [(ev[3] - ev[2]) / 1e6 for ev in events]
    assert ms and min(ms) >= 0
    info.update(mark_ms=sum(ms), events=len(ms), max_ms=max(ms),
                full=sum(ev[6] == 0 or ev[1] for ev in events),
                protected=sum(ev[6] == 1 for ev in events))
    if active and not b[1]:
        first = next((i for i, ev in enumerate(events) if not ev[6]), None)
        if first is not None:
            before = window[:matches[first].start()]
            tasks = re.findall(r'^\s*([a-z0-9-]+):\s*[\d.]+\s+runs/s', before, re.M)
            info.update(fallback_heap=events[first][7], fallback_after=len(tasks))
    return info


def wtb_input(work):
    source = (WTB / 'dist/cli.js').read_text()
    assert 'minSamples: 3' in source
    # Retain enough precision for small changes in throughput.
    source = source.replace('hz.toFixed(2)', 'hz.toFixed(8)')
    path = work / 'wtb.js'
    path.write_text(source)
    print('WTB', digest(path), flush=True)
    return path


def measure(work, block, tag, mode, case, script, expected, timed, diagnostic=False):
    primary = not diagnostic and timed == (case != 'wtb')
    suffix = 'timed' if timed else ('observed' if case == 'wtb' else 'release')
    if diagnostic:
        assert not timed and case == 'wtb' and mode == 'mprotect'
        suffix = 'diagnostic'
    key = f'{case}-{mode}-{block}-{tag}'
    if not primary:
        key = f'{suffix}-{key}'
    exe = work / 'escargot'
    shutil.copy2(BIN / f'{tag}-{suffix}', exe)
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
    row = dict(binary=suffix, block=block, tag=tag, mode=mode, case=case, seconds=duration,
               cpu_seconds=usage.ru_utime+usage.ru_stime, user_seconds=usage.ru_utime,
               sys_seconds=usage.ru_stime, minflt=usage.ru_minflt, maxrss=usage.ru_maxrss)
    text = (REPORT / (key + '.log')).read_text()
    if case == 'wtb':
        values = re.findall(r'^\s*([a-z0-9-]+):\s*([\d.]+)\s+runs/s', text, re.M)
        assert len(values) == 18, values
        row['score'] = float(re.search(r'Geometric mean:\s*([\d.]+)\s+runs/s', text)[1])
        row['tests'] = {name: float(x) for name, x in values}
    else:
        row.update(read_graph(text, expected))
    if suffix != 'release':
        row.update(read_modes(text, mode, timed, case == 'wtb'))
    print('DONE', key, round(row['seconds'], 3), row.get('mark_ms', row.get('score', row.get('js_ms'))), flush=True)
    dataset = 'hints' if primary else suffix
    with (REPORT / (dataset + '.jsonl')).open('a') as out:
        out.write(json.dumps(row) + '\n')
    return row


def timeout(signum, frame):
    raise TimeoutError('benchmark exceeded 750 seconds')


def main():
    signal.signal(signal.SIGALRM, timeout)
    assert os.environ['BENCHMARK_ARCHITECTURE'] == 'arm32'
    records = json.loads((BIN / 'builds.json').read_text())
    for tag, item in records.items():
        suffixes = ['timed', 'release', 'observed']
        if item.get('diagnostic_budget'):
            suffixes.append('diagnostic')
        for suffix in suffixes:
            binary = BIN / f'{tag}-{suffix}'
            assert digest(binary) == item[binary.name]
            assert binary.read_bytes()[:5] == b'\x7fELF\x01'
        shutil.copyfile(BIN / (tag + '.asm'), REPORT / (tag + '.asm'))
    shutil.copyfile(BIN / 'builds.json', REPORT / 'builds.json')
    start = time.monotonic()
    with tempfile.TemporaryDirectory(dir=ENGINE.parent, prefix='mark-') as path:
        work = Path(path)
        scripts = graph_inputs(work)
        assert list(records) == ['base', 'native']
        for block in range(8):
            for i, (case, (script, expected)) in enumerate(scripts.items()):
                for j, mode in enumerate(('mprotect', 'default')):
                    order = list(records)
                    random.Random(104729 + block // 2 * 257 + i * 11 + j).shuffle(order)
                    if block % 2:
                        order.reverse()
                    for timed in (True, False):
                        for tag in (order if timed else reversed(order)):
                            measure(work, block, tag, mode, case, script, expected, timed)
            print('Graph block', block, 'completed', round(time.monotonic()-start), flush=True)
        # Measure throughput without event logging. Reverse order in each pair
        # of blocks and vary the process layout identically within each block.
        wtb = wtb_input(work)
        fallback = False
        for timed, count in ((False, 8), (True, 2)):
            for block in range(count):
                modes = ['mprotect', 'default']
                if block % 2:
                    modes.reverse()
                for mode in modes:
                    order = list(records)
                    if (block + block // 2 + int(mode == 'mprotect')) % 2:
                        order.reverse()
                    for tag in order:
                        row = measure(work, block, tag, mode, 'wtb', wtb, None, timed)
                        fallback |= row['vdb'] != row['vdb_end']
        if fallback and records['base'].get('diagnostic_budget'):
            print('Rechecking with the host-scaled map budget', flush=True)
            for block in range(6):
                order = list(records)
                if (block + block // 2) % 2:
                    order.reverse()
                for tag in order:
                    measure(work, block, tag, 'mprotect', 'wtb', wtb, None, False, True)


if __name__ == '__main__':
    main()
