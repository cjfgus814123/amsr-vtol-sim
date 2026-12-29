"""비행 결과 요약, CSV 저장, 그래프"""
import json
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib import font_manager  # noqa: E402

from fly import COL  # noqa: E402

COLORS = ['#2a78d6', '#eb6834', '#1baf7a', '#eda100']


def load(out):
    d = dict(zip(COL, np.load(out + '.npz')['a'].T))
    return d, json.load(open(out + '.json'))


def segments(mask):
    i = np.flatnonzero(np.diff(np.r_[0, mask.astype(int), 0]))
    return list(zip(i[::2], i[1::2]))


def summary(out):
    d, J = load(out)
    ev = [e[1] for e in J['ev']]
    hover_only = not any(i[0] == 3000 for i in J['opt']['items'])
    end = ('추락' if '추락' in ev else '착륙까지 완료' if '착지' in ev else
           '정해진 시간까지 호버' if hover_only and '시동' in ev else '미완료(착지하지 못함)')
    if '시동' not in ev:
        end = '시동이 걸리지 않음'
    if any('RTL' in e for e in ev):
        end += ', 도중에 자동 복귀(RTL)함'
    t0 = next((t for t, e in J['ev'] if e == '시동'), 0)
    print(f'\n== {os.path.basename(out)} ==')
    print(f'결과        {end}')
    print(f'비행 시간   {d["t"][-1] - t0:.0f}초, 사용 에너지 {d["E"][-1]:.0f} Wh')

    def dips(code):
        r = []
        for i, j in segments(d['vt'] == code):
            k = slice(i, min(j + 60, len(d['t'])))  # 천이가 끝난 뒤 2.4초까지
            r.append(f'{d["t"][j - 1] - d["t"][i]:.1f}초 / {d["h"][i] - d["h"][k].min():.1f} m')
        return ', '.join(r)

    if (d['vt'] == 1).any():
        print(f'천이(고정익) 걸린 시간 / 고도 침하   {dips(1)}')
    if (d['vt'] == 2).any():
        print(f'천이(회전익) 걸린 시간 / 고도 침하   {dips(2)}')
    fw = d['vt'] == 4
    if fw.any():
        print(f'고정익 비행 고도 {d["h"][fw].min():.1f}~{d["h"][fw].max():.1f} m, 대기속도 {d["va"][fw].min():.1f}~{d["va"][fw].max():.1f} m/s, 최대 롤 {abs(d["phi"][fw]).max():.0f}도')
    mc = (d['vt'] == 3) & (d['h'] > 2)
    if mc.any():
        top = np.max([d[f'm{i}'] for i in (1, 2, 3, 4)], 0)[mc]
        print(f'호버 중 리프트 모터가 한계(명령 99.5% 이상)인 시간 {100 * (top > .995).mean():.0f}%')
    if hover_only:
        m = d['t'] > 60
        if m.any():
            want = J['opt']['items'][1][4][3]
            e = (d['psi'][m] - want + 180) % 360 - 180
            print(f'기수 오차(60초 이후) {e.min():.0f}~{e.max():.0f}도')
    warn = [m for m in J['msg'] if m[0] > 18 and any(w in m[1].lower() for w in ('fail', 'quad', 'lost', 'emerg', 'abort', 'invalid'))]
    for t, w in warn[:8]:
        print(f'PX4 경고 {t:.0f}초: {w}')


def csv(out):
    np.savetxt(out + '.csv', np.load(out + '.npz')['a'], delimiter=',', header=','.join(COL), comments='', fmt='%.5g')


def _font():
    have = {f.name for f in font_manager.fontManager.ttflist}
    for n in ('NanumGothic', 'Noto Sans CJK KR', 'Noto Sans CJK JP', 'Malgun Gothic', 'UnDotum'):
        if n in have:
            plt.rcParams['font.family'] = n
            break
    else:
        print('한글 글꼴이 없어 그래프 글자가 깨질 수 있습니다: sudo apt install fonts-nanum 후 rm -rf ~/.cache/matplotlib')
    plt.rcParams['axes.unicode_minus'] = False


def plot(outs, png):
    _font()
    f = plt.figure(figsize=(15, 10), dpi=110, layout='constrained')
    g = f.add_gridspec(4, 2, width_ratios=[1, 1.7])
    path = f.add_subplot(g[:, 0])
    ax = [f.add_subplot(g[i, 1]) for i in range(4)]
    for n, out in enumerate(outs):
        d, J = load(out)
        c, lab = COLORS[n % 4], os.path.basename(out)
        path.plot(d['e'], d['n'], c=c, lw=1.6, label=lab)
        ax[0].plot(d['t'], d['h'], c=c, lw=1.4)
        ax[1].plot(d['t'], d['va'], c=c, lw=1.4)
        ax[2].plot(d['t'], d['phi'], c=c, lw=1.2)
        ax[3].plot(d['t'], np.max([d[f'm{i}'] for i in (1, 2, 3, 4)], 0), c=c, lw=1.)
        if len(outs) == 1:
            ax[2].plot(d['t'], d['phi_sp'], c='#898781', lw=.9, ls='--', label='목표')
            ax[2].legend(frameon=False, loc='upper right')
            ax[3].plot(d['t'], d['push'], c=COLORS[1], lw=1.2, label='푸셔')
            ax[3].lines[0].set_label('리프트 4개 중 최대')
            ax[3].legend(frameon=False, loc='upper right')
            for a in ax:
                for i, j in segments((d['vt'] == 1) | (d['vt'] == 2)):
                    a.axvspan(d['t'][i], d['t'][j - 1], color='#eda100', alpha=.18, lw=0)
    for k, (n, e) in (J['opt'].get('points') or {'L': (0, 0)}).items():
        path.plot(e, n, 'k^' if k == 'L' else 'ko', ms=9 if k == 'L' else 5)
        path.annotate(k, (e, n), (7, 5), textcoords='offset points', fontsize=13)
    path.set_aspect('equal')
    path.set(xlabel='동쪽 (m)', ylabel='북쪽 (m)', title='위에서 본 경로')
    path.legend(frameon=False)
    for a, y in zip(ax, ('고도 (m)', '대기속도 (m/s)', '롤 (도)', '모터 명령 (0~1)')):
        a.set_ylabel(y)
    ax[0].set_title('노란 구간은 천이' if len(outs) == 1 else '비교')
    ax[3].set_xlabel('시간 (초)')
    for a in [path, *ax]:
        a.grid(c='#e1e0d9', lw=.7)
        a.spines[['top', 'right']].set_visible(False)
    f.savefig(png)
    plt.close(f)
