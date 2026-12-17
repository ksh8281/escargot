"""Restore the exact GCutil review sources over the engine's pinned checkout."""
import hashlib
from pathlib import Path
import re

HERE = Path(__file__).resolve().parent
VARIANTS = {'base': '85632a499a588af6eee2c3b98032523f3848ffe1', 'native': '65c1ca6c3d3fe11efb373f3ed7e23a5015b36a68'}


def git_blob(lines):
    raw = ''.join(lines).encode()
    return hashlib.sha1(f'blob {len(raw)}\0'.encode() + raw).hexdigest()


def apply_review(root):
    # The build container has neither git nor patch. Apply the zero-context
    # source delta and require both blob IDs recorded by git diff --full-index.
    delta = (HERE / 'native.patch').read_text()
    for change in delta.split('diff --git ')[1:]:
        before, after = re.search(r'^index (\w+)\.\.(\w+) ', change, re.M).groups()
        name = re.search(r'^\+\+\+ b/(.*)$', change, re.M)[1]
        assert name in {'mark.c', 'typd_mlc.c', 'include/private/gc_pmark.h',
                        'include/private/gc_hdrs.h'}
        path = root / name
        lines = path.read_text().splitlines(keepends=True)
        assert git_blob(lines) == before
        edits = re.split(r'(?m)^@@ -(\d+)(?:,(\d+))? \+[^\n]*\n', change)
        for i in range(len(edits) - 3, 0, -3):
            count = int(edits[i+1] or 1)
            index = int(edits[i]) - int(count > 0)
            chunk = edits[i+2].splitlines(keepends=True)
            removed = [line[1:] for line in chunk if line.startswith('-')]
            assert removed == lines[index:index+count]
            lines[index:index+count] = [line[1:] for line in chunk if line.startswith('+')]
        assert git_blob(lines) == after
        path.write_text(''.join(lines))
