#!/usr/bin/env python3
"""综合实验结果汇总（论文第五章 tab:scenario_results）。

读取 scenario_runner.py 产出的 JSONL，按场景分组输出：
  - 平均原语数 P̄ ± σ          (eq:avg_primitive)
  - 单步成功率 R_step (95% CI) (eq:step_success)
  - 平均 token 用量 T̄ ± σ      (eq:avg_token)
  - 任务完成率 R_task (95% CI)  (eq:task_completion)

并直接打印可贴进 LaTeX 表格的行。

用法::

    python3 analyze.py results/citypark_*.jsonl results/lake_*.jsonl
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import statistics as stats
import sys
from pathlib import Path
from typing import Dict, Iterable, List


SCENARIO_LABEL_CN = {
    'citypark': '园区违停车辆检测',
    'lake':     '水库禁入区闯入检测',
}


# ── Wilson 95% CI（论文里报告的"成功次数/总次数"区间估计）───────────────────
def wilson_ci(success: int, total: int, z: float = 1.959964) -> tuple[float, float]:
    """二项比例的 Wilson 区间。total=0 时返回 (0,1)。"""
    if total <= 0:
        return (0.0, 1.0)
    p = success / total
    denom = 1 + z * z / total
    center = (p + z * z / (2 * total)) / denom
    margin = (z * math.sqrt(p * (1 - p) / total + z * z / (4 * total * total))
              / denom)
    return (max(0.0, center - margin), min(1.0, center + margin))


def mean_std(xs: Iterable[float]) -> tuple[float, float]:
    xs = list(xs)
    if not xs:
        return (0.0, 0.0)
    if len(xs) == 1:
        return (float(xs[0]), 0.0)
    return (stats.fmean(xs), stats.stdev(xs))


# ── 数据加载 ───────────────────────────────────────────────────────────────────
def load_jsonl(paths: List[str]) -> List[Dict]:
    """按输入顺序读取文件或 glob，保留包含异常和重置失败的回合。"""
    files: List[Path] = []
    for pat in paths:
        matches = [Path(p) for p in glob.glob(pat)]
        if matches:
            files.extend(matches)
        elif Path(pat).exists():
            files.append(Path(pat))
        else:
            print(f'[warn] 未匹配到文件：{pat}', file=sys.stderr)
    rows: List[Dict] = []
    for p in files:
        with open(p, 'r', encoding='utf-8') as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    rows.append(json.loads(line))
                except json.JSONDecodeError as exc:
                    print(f'[warn] {p}:bad line: {exc}', file=sys.stderr)
    return rows


# ── 单个场景的统计 ─────────────────────────────────────────────────────────────
def stats_for(rows: List[Dict]) -> Dict[str, float]:
    """返回 P̄/σ_P, R_step + (s,n), T̄/σ_T, R_task + (s,n)."""
    if not rows:
        return {}
    Ps = [int(r.get('num_primitives', 0)) for r in rows]
    Ss = [int(r.get('num_success', 0))    for r in rows]
    Ts = [int(r.get('total_tokens', 0))   for r in rows]
    completed = sum(1 for r in rows if r.get('task_completed'))

    p_mean, p_std = mean_std(Ps)
    t_mean, t_std = mean_std(Ts)
    s_sum = sum(Ss); p_sum = sum(Ps)
    r_step = (s_sum / p_sum) if p_sum else 0.0
    rs_lo, rs_hi = wilson_ci(s_sum, p_sum)
    r_task = completed / len(rows)
    rt_lo, rt_hi = wilson_ci(completed, len(rows))

    return dict(
        n_episodes=len(rows),
        p_mean=p_mean, p_std=p_std,
        s_sum=s_sum, p_sum=p_sum,
        r_step=r_step, r_step_lo=rs_lo, r_step_hi=rs_hi,
        t_mean=t_mean, t_std=t_std,
        completed=completed,
        r_task=r_task, r_task_lo=rt_lo, r_task_hi=rt_hi,
    )


# ── 终端展示 + LaTeX 行 ────────────────────────────────────────────────────────
def fmt_pm(mean: float, std: float, prec: int = 1) -> str:
    return f'{mean:.{prec}f}±{std:.{prec}f}'


def fmt_pct_ci(p: float, lo: float, hi: float) -> str:
    return f'{p*100:.1f}\\% [{lo*100:.1f},{hi*100:.1f}]'


def fmt_count_ratio(s: int, n: int) -> str:
    return f'{s}/{n}'


def print_console_table(per_scenario: Dict[str, Dict[str, float]]) -> None:
    sep = '─' * 92
    print(sep)
    print(f'{"场景":<22}{"N":>4}  {"P̄±σ":>10}  {"R_step (s/n)":>22}  {"T̄±σ":>16}  {"R_task":>14}')
    print(sep)
    for sc, s in per_scenario.items():
        if not s:
            continue
        label = SCENARIO_LABEL_CN.get(sc, sc)
        print(
            f'{label:<22}{s["n_episodes"]:>4}  '
            f'{fmt_pm(s["p_mean"], s["p_std"]):>10}  '
            f'{s["r_step"]*100:>5.1f}% ({s["s_sum"]}/{s["p_sum"]}){"":>4}  '
            f'{fmt_pm(s["t_mean"], s["t_std"], 0):>16}  '
            f'{s["r_task"]*100:>5.1f}% ({s["completed"]}/{s["n_episodes"]})'
        )
    print(sep)


def print_latex_rows(per_scenario: Dict[str, Dict[str, float]],
                     overall: Dict[str, float]) -> None:
    print('\n% ── LaTeX rows for tab:scenario_results ───────────────────────────')
    for sc, s in per_scenario.items():
        if not s:
            continue
        label = SCENARIO_LABEL_CN.get(sc, sc)
        print(
            f'{label} & '
            f'${fmt_pm(s["p_mean"], s["p_std"])}$ & '
            f'${s["r_step"]*100:.1f}\\%$ ({fmt_count_ratio(s["s_sum"], s["p_sum"])}) & '
            f'${fmt_pm(s["t_mean"], s["t_std"], 0)}$ & '
            f'${s["r_task"]*100:.1f}\\%$ ({fmt_count_ratio(s["completed"], s["n_episodes"])}) \\\\'
        )
    if overall:
        print(
            f'\\textbf{{总体}} & '
            f'$\\mathbf{{{fmt_pm(overall["p_mean"], overall["p_std"])}}}$ & '
            f'$\\mathbf{{{overall["r_step"]*100:.1f}\\%}}$ '
            f'({fmt_count_ratio(overall["s_sum"], overall["p_sum"])}) & '
            f'$\\mathbf{{{fmt_pm(overall["t_mean"], overall["t_std"], 0)}}}$ & '
            f'$\\mathbf{{{overall["r_task"]*100:.1f}\\%}}$ '
            f'({fmt_count_ratio(overall["completed"], overall["n_episodes"])}) \\\\'
        )
    print('% ── 95% Wilson CI（脚注或附录用）─────────────────────────────────')
    for sc, s in per_scenario.items():
        if not s:
            continue
        label = SCENARIO_LABEL_CN.get(sc, sc)
        print(
            f'%   {label}: '
            f'R_step 95% CI = [{s["r_step_lo"]*100:.1f}, {s["r_step_hi"]*100:.1f}]%, '
            f'R_task 95% CI = [{s["r_task_lo"]*100:.1f}, {s["r_task_hi"]*100:.1f}]%'
        )


def main() -> int:
    ap = argparse.ArgumentParser(description='综合实验结果汇总（论文 tab:scenario_results）')
    ap.add_argument('inputs', nargs='+', help='JSONL 文件路径或 glob')
    ap.add_argument('--show-failures', action='store_true', help='打印每个失败回合的 fail_reason')
    args = ap.parse_args()

    rows = load_jsonl(args.inputs)
    if not rows:
        print('未读取到任何回合记录', file=sys.stderr)
        return 1

    by_scenario: Dict[str, List[Dict]] = {}
    for r in rows:
        by_scenario.setdefault(r.get('scenario', 'unknown'), []).append(r)

    per_scenario: Dict[str, Dict[str, float]] = {}
    for sc, sc_rows in by_scenario.items():
        per_scenario[sc] = stats_for(sc_rows)

    overall = stats_for(rows)

    print(f'\n样本量：{len(rows)} 回合，分布：'
          + ', '.join(f'{sc}={len(rs)}' for sc, rs in by_scenario.items()))

    print_console_table(per_scenario)
    print('\n总体（合并所有场景）：')
    print_console_table({'__overall__': overall})
    print_latex_rows(per_scenario, overall)

    if args.show_failures:
        print('\n失败回合详情：')
        for r in rows:
            if not r.get('task_completed'):
                print(f'  ep{r["episode_id"]:03d} seed={r["seed"]} '
                      f'scenario={r["scenario"]} → {r.get("fail_reason","?")}')

    return 0


if __name__ == '__main__':
    sys.exit(main())
