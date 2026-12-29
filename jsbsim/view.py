#!/usr/bin/env python3
"""끝난 비행을 3D로 다시 본다. 사용법: ./view.py 이름"""
import os
import sys

ROOT = os.path.dirname(os.path.abspath(__file__))
VENV = os.path.join(ROOT, 'venv')
if os.path.realpath(sys.prefix) != os.path.realpath(VENV) and os.path.exists(VENV + '/bin/python'):
    env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}
    os.execve(VENV + '/bin/python', [VENV + '/bin/python', *sys.argv], env)
sys.path.insert(0, os.path.join(ROOT, 'sim'))

import fly  # noqa: E402
import viewer  # noqa: E402

if len(sys.argv) != 2 or sys.argv[1].startswith('-'):
    sys.exit(__doc__)
out = os.path.join(ROOT, 'results', sys.argv[1])
if not os.path.exists(out + '.npz'):
    sys.exit(f'결과가 없습니다: {out}.npz')
viewer.replay(out, fly.COL)
