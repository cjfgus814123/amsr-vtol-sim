#!/usr/bin/env python3
"""끝난 비행 여러 개를 한 그래프에 겹쳐 그린다. 사용법: ./compare.py 이름1 이름2 ..."""
import os
import sys

ROOT = os.path.dirname(os.path.abspath(__file__))
VENV = os.path.join(ROOT, 'venv')
if os.path.realpath(sys.prefix) != os.path.realpath(VENV) and os.path.exists(VENV + '/bin/python'):
    env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}
    os.execve(VENV + '/bin/python', [VENV + '/bin/python', *sys.argv], env)
sys.path.insert(0, os.path.join(ROOT, 'sim'))

import report  # noqa: E402

if len(sys.argv) < 2 or sys.argv[1].startswith('-'):
    sys.exit(__doc__)
outs = [os.path.join(ROOT, 'results', n) for n in sys.argv[1:]]
for o in outs:
    if not os.path.exists(o + '.npz'):
        sys.exit(f'결과가 없습니다: {o}.npz')
    report.summary(o)
png = os.path.join(ROOT, 'results', 'compare_' + '_'.join(sys.argv[1:]) + '.png')
report.plot(outs, png)
print('\n비교 그래프:', png)
