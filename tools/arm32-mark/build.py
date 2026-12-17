"""Compare complete GCutil builds with identical ARMv7 engine objects."""
import hashlib
import json
from pathlib import Path
import re
import shlex
import shutil
import subprocess as sp
import sys
import tempfile

from variants import VARIANTS, apply_review

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
BUILD = Path(sys.argv[1]).resolve()
GC = ROOT / 'third_party/GCutil'
OUT = BUILD / 'arm32-mark'
OUT.mkdir(exist_ok=True)
COMMANDS = json.loads((BUILD / 'compile_commands.json').read_text())
CACHE = (BUILD / 'CMakeCache.txt').read_text()


def tool(name):
    return re.search('^CMAKE_' + name + ':FILEPATH=(.*)$', CACHE, re.M)[1]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def add_timing(path, out):
    # The timing patch only inserts statements at the pinned source lines.
    patch = (HERE / 'timing.patch').read_text()
    block = patch.split('+++ b/' + str(path.relative_to(ROOT)) + '\n', 1)[1]
    block = block.split('diff --git ', 1)[0]
    chunks = re.split(r'(?m)^@@ -(\d+),0 \+[^\n]*\n', block)
    assert len(chunks) in (5, 7)
    lines = path.read_text().splitlines(keepends=True)
    for i in range(len(chunks) - 2, 0, -2):
        extra = chunks[i+1].splitlines(keepends=True)
        assert all(line.startswith('+') for line in extra)
        offset = int(chunks[i])
        lines[offset:offset] = [line[1:] for line in extra]
    new = out / path.name
    new.write_text(''.join(lines))
    return new


def compile_one(path, overlay, out, flags=()):
    item = next(x for x in COMMANDS if Path(x['file']).resolve() == path)
    cmd = shlex.split(item['command'])
    cmd = [v.replace(str(GC), str(overlay)) for v in cmd[:cmd.index('-o')]]
    assert '-DESCARGOT_USE_32BIT_IN_64BIT' not in cmd
    if path.is_relative_to(GC):
        src = overlay / path.relative_to(GC)
    else:
        src = add_timing(path, out)
        cmd += ['-I', str(path.parent)]
    obj = out / (src.name + '.o')
    sp.run([*cmd, *flags, '-o', obj, '-c', src], cwd=item['directory'], check=True)
    return obj


def link_command():
    source = sp.check_output(['ninja', '-C', BUILD, '-t', 'commands', 'escargot'], text=True)
    last = [x for x in source.splitlines() if ' -o escargot ' in x and 'libescargot.a' in x][-1]
    cmd = [v.replace('\\$', '$') for v in shlex.split(last)]
    assert cmd[:2] == [':', '&&']
    return [v for v in cmd[2:cmd.index('&&', 2)] if not v.startswith('-Wl,--dependency-file')]


def compile_all(temp):
    overlay = temp / 'gc'
    shutil.copytree(GC, overlay, ignore=shutil.ignore_patterns('.git'))
    sources = [Path(item['file']) for item in COMMANDS if Path(item['file']).parent == GC]
    files = [overlay / f for f in ('mark.c', 'typd_mlc.c', 'include/private/gc_pmark.h',
                                   'include/private/gc_hdrs.h')]
    base_cmd = link_command()
    link_shell = next(x for x in base_cmd if x.endswith('/Shell.cpp.o'))
    gc_lib = next(x for x in base_cmd if x.endswith('/libgc-lib.a'))
    shell_lib = 'libescargot.a'
    ar, strip, dump = tool('AR'), tool('STRIP'), tool('OBJDUMP')
    shell = compile_one(ROOT / 'src/shell/Shell.cpp', overlay, temp)
    events = compile_one(ROOT / 'src/runtime/ThreadLocal.cpp', overlay, temp)
    timed_lib = temp / shell_lib
    shutil.copyfile(BUILD / shell_lib, timed_lib)
    sp.run([ar, 'rs', timed_lib, events], check=True)
    # In the optional diagnostic build retain the upstream quarter-of-maps
    # budget, capped at 65536. The stock binaries use the existing limit.
    vm_limit = int(Path('/proc/sys/vm/max_map_count').read_text())
    budget = min(65536, vm_limit // 4)
    records = {}
    members = sp.check_output([ar, 't', BUILD / gc_lib], text=True).splitlines()
    assert sorted(path.name + '.o' for path in sources) == sorted(members)
    for name, revision in VARIANTS.items():
        if name == 'native':
            apply_review(overlay)
        record = {'revision': revision, 'objects': len(sources), 'vm_limit': vm_limit,
                  'files': {path.name: digest(path) for path in files}}
        for extended in (False, True):
            if extended and budget <= 16384:
                continue
            flags = []
            if extended:
                record['diagnostic_budget'] = budget
                flags.append(f'-DGC_UNMAPPED_REGIONS_SOFT_LIMIT={budget}')
            objects = [compile_one(path, overlay, temp, flags) for path in sources]
            archive = temp / 'libgc-lib.a'
            shutil.copyfile(BUILD / gc_lib, archive)
            sp.run([ar, 'rs', archive, *objects], check=True)
            assert sp.check_output([ar, 't', archive], text=True).splitlines() == members
            if not extended:
                disasm = sp.check_output([dump, '-dr', '--disassemble=GC_mark_from',
                                          temp / 'mark.c.o'], text=True)
                (OUT / (name + '.asm')).write_text(disasm)
            for suffix in (['diagnostic'] if extended else ['timed', 'release', 'observed']):
                cmd = list(base_cmd)
                cmd[cmd.index(gc_lib)] = str(archive)
                if suffix == 'timed':
                    cmd[cmd.index(shell_lib)] = str(timed_lib)
                if suffix != 'release':
                    cmd[cmd.index(link_shell)] = str(shell)
                binary = temp / 'engine'
                cmd[cmd.index('-o')+1] = str(binary)
                sp.run(cmd, cwd=BUILD, check=True)
                exe = OUT / f'{name}-{suffix}'
                sp.run([strip, '-o', exe, binary], check=True)
                exe.chmod(0o755)
                record[exe.name] = digest(exe)
        records[name] = record
        print('ARM32 variant', name, revision, flush=True)
    (OUT / 'builds.json').write_text(json.dumps(records, indent=2) + '\n')


with tempfile.TemporaryDirectory(dir=BUILD, prefix='build-mark-') as scratch:
    compile_all(Path(scratch))
