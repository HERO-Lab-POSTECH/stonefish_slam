"""평가 전용(정답을 읽음). smr 실시간 재생 한 판(runs/<tag>/)의 ① · ④ 를 운영자 12-20 11:0x 정의로 센다.
smr_score.py(옛 정의, 12-19 14:5x)는 고치지 않고, 같은 폴더의 그 파일에서 읽기 함수만 빌린다.

정의 (결정 기록 workspace/.cockpit/knowledge/decision/2026-12-20-krit-12-20-11-0x-1-m.md, id 75d65e7d — 글자 그대로 옮김):
  ① 항법 오차율 (%) = 100 x 종점 수평 오차 / 정답 이동 거리(수평). 목표 < 10 %.
       추정   = 실시간(인과) 해 = smr_score.py 가 옛 ① 에 쓰던 궤적 그대로(loop_dump.pkl 의 키프레임 자세 = 각 키프레임이
                자기 그래프 갱신을 마친 직후의 자세, smr_score.read_dump).
       종점   = 그 해의 마지막 키프레임 시각 tN. 종점 수평 오차 = 정렬한 마지막 키프레임 위치와 tN 의 정답 위치 사이 거리.
       정답 이동 거리 = 시작(첫 키프레임 시각 t0)부터 tN 까지 정답 궤적의 수평 길이 = smr_score.pslam_score 의 L 과 같은 셈.
  ④ SLAM 절대 위치 정확도 = 1 Hz 시간 격자에서 정답 대비 수평 오차 <= 1.0 m 인 시각의 비율. 목표 >= 0.80.
       추정   = 루프 최적화가 모두 끝난 최종 해 = smr_score.py 가 옛 ④ 에 쓰던 궤적 그대로(노드가 마지막으로 낸
                /stonefish_slam/slam/traj, 점 i = 키프레임 i, 시각은 덤프의 키프레임 시각, smr_score.node_final_of).
       격자   = t0 부터 tN 까지 1 초 간격: t0 + k, k = 0 .. floor(tN - t0). 점 수 = floor(tN - t0) + 1
                (tN - t0 가 정수가 아니면 마지막 격자점은 tN 앞에 선다).
       키프레임 사이 = 정렬한 추정 위치(x, y)를 시각에 대해 선형 보간.
       정답   = 그 시각에 정답 궤적(/bluerov2/odometry 의 x, y)을 선형 보간.
  정렬 = 첫 자세 SE(2) 한 번, 추정마다 따로 — smr_score.pslam_score 의 정렬 줄을 글자 그대로 옮긴 align_first_pose.
  보조 (보고만, 목표 없음, 같은 정렬): 평균 수평 오차(m) = 평균 e, ATE RMSE(m) = sqrt(평균 e^2).
       키프레임마다(실시간 해 · 최종 해 둘 다)와 최종 해의 1 Hz 격자 위(④ 와 같은 점들). 최적 정렬(Umeyama)이 아니다.
  ④ 를 세지 못하는 판(마지막 궤적이 덤프와 안 맞음 등)은 smr_score.node_final_of 의 까닭을 그대로 metrics.m4_missing 에
  적고 ④ = null. ① 은 그래도 낸다.

쓰는 법:
  smr_score_v2.py [--out-root DIR] RUN_DIR [RUN_DIR ...]
      판마다 score_v2.json(기본 RUN_DIR/score_v2.json, --out-root 를 주면 DIR/<판 이름>/score_v2.json)과 표준 출력 한 줄.
      판 폴더 꼴은 smr · smr1c 꾸러미의 runs/<tag>/ 그대로: bag/bag_0.db3(/bluerov2/odometry · /dead_reck/odom ·
      /stonefish_slam/slam/traj), loop_dump.pkl, launch.log. 서버 컨테이너에서는 smr_score.py 와 같은 자리에서
      `python3 /smr/smr_score_v2.py /runs/<tag> ...` 로 돈다(numpy 만 씀, gtsam 필요 없음).
  smr_score_v2.py --table PLAN_TSV RUNS_DIR OUT_PREFIX [V2_ROOT]
      plan 순서의 표 OUT_PREFIX.txt · OUT_PREFIX.json. 새 ① ④ 는 V2_ROOT/<tag>/score_v2.json(기본 V2_ROOT = RUNS_DIR),
      옛 ① ④ 는 RUNS_DIR/<tag>/score.json 에서 같은 줄에. numpy 없이 돈다(호스트 python3 -I).
score_v2.json: metrics.m1_end_err_pct · metrics.m4_within_1m_frac (+ m4_missing), causal · node_final 의 세부, 그리고
  self_check_vs_pslam = 바꾸지 않은 smr_score.pslam_score 와 L · 평균 오차 · 종점 오차의 차(같은 정렬 줄이라 0 이어야 함).
"""
import importlib.util
import json
import math
import os
import re
import sys

try:
    import numpy as np
except ImportError:     # --table 만 쓰는 호스트(numpy 없음): 채점 함수는 쓰지 못하고 표는 만든다
    np = None

HERE = os.path.dirname(os.path.abspath(__file__))
DEFINITION = 'krit 12-20 11:0x operator decision 75d65e7d: ① 100 e_end/L causal; ④ frac(1 Hz grid, e <= 1.0 m) final'
M1_TARGET_PCT = 10.0    # ① < 10 %
M4_TARGET = 0.80        # ④ >= 0.80
M4_RADIUS_M = 1.0       # ④ 수평 오차 <= 1.0 m (경계 포함)
GRID_DT_S = 1.0         # ④ 1 Hz 격자


def load_smr_score(path=None):
    """같은 폴더의 smr_score.py(옛 정의, 바꾸지 않음)를 모듈로 읽음. python -I 에서도 되도록 파일 경로로."""
    path = path or os.path.join(HERE, 'smr_score.py')
    spec = importlib.util.spec_from_file_location('smr_score', path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def align_first_pose(t, P, g):
    """첫 자세 SE(2) 정렬 한 번. smr_score.pslam_score 의 줄(g 정렬 · 보간 · L · th · R · A · e)을 글자 그대로 옮겼다.
    t (n,) s; P (n, 3) x y yaw; g (m, 5) 정답 행 t x y z yaw. -> dict(g 시각순 정답, G 키프레임 시각의 정답, L, A 정렬한
    추정 x y, e 키프레임마다 수평 오차)."""
    g = g[np.argsort(g[:, 0], kind='stable')]
    gy = np.unwrap(g[:, 4])
    gi = lambda tt, c: np.interp(tt, g[:, 0], g[:, c])  # noqa: E731
    assert t[0] >= g[0, 0] and t[-1] <= g[-1, 0], 'keyframes outside the gt span'
    G = np.stack([gi(t, 1), gi(t, 2), np.interp(t, g[:, 0], gy)], -1)
    m = (g[:, 0] >= t[0]) & (g[:, 0] <= t[-1])
    seg = np.vstack([[gi(t[0], 1), gi(t[0], 2), gi(t[0], 3)], g[m][:, 1:4], [gi(t[-1], 1), gi(t[-1], 2), gi(t[-1], 3)]])
    L = float(np.hypot(*np.diff(seg[:, :2], axis=0).T).sum())
    th = G[0, 2] - P[0, 2]
    c, s = np.cos(th), np.sin(th)
    R = np.array([[c, -s], [s, c]])
    A = (R @ P[:, :2].T).T + (G[0, :2] - R @ P[0, :2])
    e = np.hypot(*(A - G[:, :2]).T)
    return dict(g=g, G=G, L=L, A=A, e=e)


def err_stats(e):
    """보조: 평균 수평 오차 · ATE RMSE · 최대(m)."""
    return dict(e_mean_m=float(e.mean()), ate_rmse_m=float(np.sqrt((e ** 2).mean())), e_max_m=float(e.max()))


def m1_causal(t, P, g):
    """① 실시간 해: 100 x 종점(마지막 키프레임) 수평 오차 / 정답 이동 거리(t0 – tN 수평)."""
    a = align_first_pose(t, P, g)
    e_end = float(a['e'][-1])
    return dict(n_kf=int(len(t)), t_first=float(t[0]), t_end=float(t[-1]), L=a['L'], e_end_m=e_end,
                m1_end_err_pct=100.0 * e_end / a['L'], kf=err_stats(a['e']))


def grid_times(t0, tN):
    """④ 1 Hz 격자: t0 + k, k = 0 .. floor(tN - t0)."""
    n = int(math.floor((tN - t0) / GRID_DT_S)) + 1
    return t0 + GRID_DT_S * np.arange(n, dtype=float)


def m4_final(t, P, g):
    """④ 최종 해: 1 Hz 격자에서 수평 오차 <= 1.0 m 인 시각의 비율. 추정 위치는 정렬 뒤 키프레임 사이 선형 보간,
    정답은 그 시각에 선형 보간."""
    assert np.all(np.diff(t) > 0), 'keyframe stamps are not strictly increasing'
    a = align_first_pose(t, P, g)
    tg = grid_times(float(t[0]), float(t[-1]))
    ex, ey = np.interp(tg, t, a['A'][:, 0]), np.interp(tg, t, a['A'][:, 1])
    gx, gy = np.interp(tg, a['g'][:, 0], a['g'][:, 1]), np.interp(tg, a['g'][:, 0], a['g'][:, 2])
    eg = np.hypot(ex - gx, ey - gy)
    within = eg <= M4_RADIUS_M
    return dict(n_kf=int(len(t)), t_first=float(t[0]), t_end=float(t[-1]), L=a['L'],
                n_grid=int(len(tg)), grid_first=float(tg[0]), grid_last=float(tg[-1]), n_within=int(within.sum()),
                m4_within_1m_frac=float(within.mean()), e_end_m=float(a['e'][-1]),
                kf=err_stats(a['e']), grid=err_stats(eg))


def metrics_v2(t, Pc, Pn, g, m4_missing=None):
    """한 판의 새 ① ④. Pc = 실시간(인과) 해, Pn = 최종 해(None 이면 ④ = None)."""
    out = dict(causal=m1_causal(t, Pc, g))
    met = dict(m1_end_err_pct=out['causal']['m1_end_err_pct'], m4_within_1m_frac=None)
    if Pn is not None:
        out['node_final'] = m4_final(t, Pn, g)
        met['m4_within_1m_frac'] = out['node_final']['m4_within_1m_frac']
    else:
        met['m4_missing'] = m4_missing or 'no final estimate'
    out['metrics'] = met
    return out


def score_run_v2(R, ss):
    """판 폴더 하나. ss = smr_score 모듈(읽기 함수 · 비교용 pslam_score)."""
    db = f'{R}/bag/bag_0.db3'
    g = ss.read_odom(db, '/bluerov2/odometry')
    t, P, _ = ss.read_dump(f'{R}/loop_dump.pkl')
    try:
        Pn, missing, info = ss.node_final_of(db, len(t))
    except Exception as e:      # 읽지 못한 궤적 메시지: 그 판의 ④ 만 (smr_score.score_run 과 같은 처리)
        Pn, missing, info = None, f'traj read raised {type(e).__name__}: {e}', None
    out = dict(run=R, definition=DEFINITION)
    out.update(metrics_v2(t, P, Pn, g, missing))
    if info:
        out['traj'] = info
    try:
        log = open(f'{R}/launch.log', errors='replace').read()
        mode = re.search(r'SSM sequential: (\w+)', log)
        out['mode_logged'] = mode.group(1) if mode else None
    except OSError:
        out['mode_logged'] = None
    try:                        # 진단: 바꾸지 않은 pslam_score 와 같은 수인지(정렬 줄이 같으므로 차 0 이어야 함)
        dr = ss.read_odom(db, '/dead_reck/odom')
        chk = {}
        for name, PP in (('causal', P), ('node_final', Pn)):
            if PP is None:
                continue
            ps, mine = ss.pslam_score(t, PP, g, dr), out[name]
            chk[name] = dict(L_diff=mine['L'] - ps['L'], e_mean_diff=mine['kf']['e_mean_m'] - ps['e_mean'],
                             e_end_diff=mine['e_end_m'] - ps['e_end'], pslam_N1_pct=ps['N1_pct'])
        out['self_check_vs_pslam'] = chk
    except Exception as e:
        out['self_check_vs_pslam'] = f'not computed: {type(e).__name__}: {e}'
    return out


def main_score(argv):
    out_root = None
    if argv[:1] == ['--out-root']:
        out_root, argv = argv[1], argv[2:]
    if not argv:
        print(__doc__)
        return 2
    ss = load_smr_score()
    for R in argv:
        R = R.rstrip('/')
        o = score_run_v2(R, ss)
        dest = os.path.join(out_root, os.path.basename(R)) if out_root else R
        os.makedirs(dest, exist_ok=True)
        with open(os.path.join(dest, 'score_v2.json'), 'w') as fh:
            json.dump(o, fh, indent=1, ensure_ascii=False)
        c, m = o['causal'], o['metrics']
        if m['m4_within_1m_frac'] is None:
            m4 = 'n/a (%s)' % m.get('m4_missing')
        else:
            n = o['node_final']
            m4 = '%.4f (%d/%d)' % (m['m4_within_1m_frac'], n['n_within'], n['n_grid'])
        print(f"{R} mode={o['mode_logged']} n_kf={c['n_kf']} L={c['L']:.1f} "
              f"①={m['m1_end_err_pct']:.3f}% (e_end {c['e_end_m']:.3f} m) ④={m4}", flush=True)
    return 0


def table_rows(plan, runs, v2root):
    rows = []
    for line in open(plan):
        if not line.strip() or line.startswith('#'):
            continue
        tag, src, k, mode = line.rstrip('\n').split('\t')[:4]
        r = dict(tag=tag, src=src, K=int(k), mode=mode)
        p1, p2 = os.path.join(runs, tag, 'score.json'), os.path.join(v2root, tag, 'score_v2.json')
        if os.path.exists(p1):
            s1 = json.load(open(p1))
            r.update(m1_old=s1['metrics']['m1_nav_err_pct'], m4_old=s1['metrics']['m4_slam_acc'])
        r['scored'] = os.path.exists(p2)
        if r['scored']:
            s = json.load(open(p2))
            c, n = s['causal'], s.get('node_final')
            r.update(m1=s['metrics']['m1_end_err_pct'], m4=s['metrics']['m4_within_1m_frac'],
                     m4_missing=s['metrics'].get('m4_missing'), n_kf=c['n_kf'], L=c['L'], e_end_causal_m=c['e_end_m'],
                     e_mean_causal_m=c['kf']['e_mean_m'], ate_rmse_causal_m=c['kf']['ate_rmse_m'],
                     mismatch=s.get('mode_logged') != mode)
            if n:
                r.update(n_grid=n['n_grid'], n_within=n['n_within'], e_mean_final_m=n['kf']['e_mean_m'],
                         ate_rmse_final_m=n['kf']['ate_rmse_m'], e_mean_final_grid_m=n['grid']['e_mean_m'],
                         ate_rmse_final_grid_m=n['grid']['ate_rmse_m'])
        rows.append(r)
    return rows


def f_or(x, fmt, na='n/a'):
    return na if x is None else fmt % x


def main_table(plan, runs, outp, v2root=None):
    rows = table_rows(plan, runs, v2root or runs)
    L = ['smr — ① · ④ 새 정의(운영자 12-20 11:0x)로 다시 셈 (값만, 정답은 채점에만 씀)',
         '  ① 항법 오차율 % = 100 x 종점 수평 오차 / 정답 이동 거리(수평). 실시간(인과) 해, 종점 = 마지막 키프레임 시각. 목표 < 10 %',
         '  ④ SLAM 절대 위치 정확도 = 1 Hz 격자에서 수평 오차 <= 1.0 m 인 시각의 비율. 최종 해(노드의 마지막 궤적),'
         ' 키프레임 사이 선형 보간. 목표 >= 0.80',
         '  정렬은 첫 자세 SE(2) 한 번(추정마다). 옛 ① ④ (12-19 14:5x: 100 x 평균 오차 / L, 1 - 평균 오차 / L)는 참고로 같은 줄에.',
         '']
    miss = []
    for r in rows:
        if not r['scored'] or r['mismatch']:
            continue
        why = []
        if not r['m1'] < M1_TARGET_PCT:
            why.append(f"① {r['m1']:.3f} %")
        if r['m4'] is None:
            why.append(f"④ 세지 못함 ({r['m4_missing']})")
        elif not r['m4'] >= M4_TARGET:
            why.append(f"④ {r['m4']:.4f} ({r['n_within']}/{r['n_grid']})")
        if why:
            miss.append(f"  {r['tag']}: " + '  '.join(why))
    L.append('목표 밖 칸(① >= 10 % 또는 ④ < 0.80) · ④ 없음: ' + ('없음' if not miss else f'{len(miss)} 판'))
    L += miss + ['']
    L.append('%-7s %-24s %2s %-10s %4s %6s | %8s %8s | %7s %9s %8s' % (
        'tag', 'recording', 'K', 'mode', 'n_kf', 'L m', 'new①%', 'old①%', 'new④', 'in/grid', 'old④'))
    for r in rows:
        if not r['scored']:
            L.append('%-7s %-24s %2d %-10s  (score_v2.json 없음)' % (r['tag'], r['src'], r['K'], r['mode']))
            continue
        L.append('%-7s %-24s %2d %-10s %4d %6.1f | %8.3f %8s | %7s %9s %8s%s' % (
            r['tag'], r['src'], r['K'], r['mode'], r['n_kf'], r['L'], r['m1'], f_or(r.get('m1_old'), '%.3f'),
            f_or(r['m4'], '%.4f'), '%d/%d' % (r['n_within'], r['n_grid']) if r['m4'] is not None else '-',
            f_or(r.get('m4_old'), '%.5f'), '  MODE_MISMATCH' if r['mismatch'] else ''))
    L += ['', '보조(보고만, 목표 없음; 첫 자세 정렬, m): 실시간 해(키프레임) · 최종 해(키프레임) · 최종 해(1 Hz 격자)',
          '%-7s | %9s %9s %9s | %9s %9s | %9s %9s' % ('tag', 'c_mean', 'c_rmse', 'c_end', 'f_mean', 'f_rmse',
                                                     'fg_mean', 'fg_rmse')]
    for r in rows:
        if not r['scored']:
            continue
        L.append('%-7s | %9.3f %9.3f %9.3f | %9s %9s | %9s %9s' % (
            r['tag'], r['e_mean_causal_m'], r['ate_rmse_causal_m'], r['e_end_causal_m'],
            f_or(r.get('e_mean_final_m'), '%.3f'), f_or(r.get('ate_rmse_final_m'), '%.3f'),
            f_or(r.get('e_mean_final_grid_m'), '%.3f'), f_or(r.get('ate_rmse_final_grid_m'), '%.3f')))
    L.append('  c_mean · c_rmse · c_end = 실시간 해의 평균 수평 오차 · ATE RMSE · 종점 오차, f_ = 최종 해(키프레임), '
             'fg_ = 최종 해(④ 의 1 Hz 격자)')
    with open(outp + '.txt', 'w') as fh:
        fh.write('\n'.join(L) + '\n')
    with open(outp + '.json', 'w') as fh:
        json.dump(rows, fh, indent=1, ensure_ascii=False)
    print('\n'.join(L))
    return 0


if __name__ == '__main__':
    a = sys.argv[1:]
    if a[:1] == ['--table']:
        sys.exit(main_table(*a[1:5]))
    sys.exit(main_score(a))
