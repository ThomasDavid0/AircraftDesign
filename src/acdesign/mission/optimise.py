"""Mission optimisation: a direct search over a few plan variables.

The simulator is cheap (a few-hour mission in about a second) and its result
moves in small steps with the variables (time steps, a loiter ending a turn
later), so a gradient-free search is used: a compass (pattern) search within
bounds. From the start it tries each variable a step up and down, moves to the
first improvement and keeps that direction (a pattern move) while it improves;
when no step improves, the steps are halved, down to each variable's smallest
step. Evaluations are cached on the variables rounded to their smallest step.

The plan is a frozen dataclass (its fields the variables); the objective takes
a plan and returns (score to maximise, anything to keep with it). What to
maximise and which checks to penalise is the caller's: e.g. the margin at
landing at the low end with each infeasible leg penalised
(examples/february/february_plan.py).
"""

from __future__ import annotations

import time
from collections.abc import Callable
from dataclasses import dataclass, fields, replace

import numpy as np
import pandas as pd
from loguru import logger


@dataclass
class OptimiseResult:
    best: object  # the plan
    score: float
    info: object
    history: pd.DataFrame  # every evaluation, in order: the variables, score and whether it was the best so far
    evaluations: int
    seconds: float


def optimise(
    f: Callable[[object], tuple[float, object]],
    x0,
    bounds: dict[str, tuple[float, float]],
    steps: dict[str, float],
    min_steps: dict[str, float],
    max_evals: int = 200,
    names: list[str] | None = None,
) -> OptimiseResult:
    """Maximise f over the plan's fields in `bounds` (others stay as in x0);
    see the module docstring."""
    names = names or [n.name for n in fields(x0) if n.name in bounds]
    step = {n: float(steps[n]) for n in names}
    cache: dict[tuple, tuple[float, object]] = {}
    rows = []
    t_start = time.perf_counter()

    def key(p):
        return tuple(round(getattr(p, n) / min_steps[n]) for n in names)

    def clip(p, n, v):
        lo, hi = bounds[n]
        return replace(p, **{n: float(np.clip(v, lo, hi))})

    def evaluate(p):
        k = key(p)
        if k not in cache:
            cache[k] = f(p)
            rows.append({**{n: getattr(p, n) for n in names}, "score": cache[k][0]})
        return cache[k]

    best = x0
    for n in names:
        best = clip(best, n, getattr(best, n))
    best_score, best_info = evaluate(best)
    while len(cache) < max_evals:
        improved = False
        for n in names:
            for sign in (1, -1):
                cand = clip(best, n, getattr(best, n) + sign * step[n])
                if key(cand) == key(best):
                    continue
                s, info = evaluate(cand)
                if s > best_score + 1e-9:
                    # pattern move: keep going that way while it improves
                    while s > best_score + 1e-9 and len(cache) < max_evals:
                        best, best_score, best_info = cand, s, info
                        cand = clip(best, n, getattr(best, n) + sign * step[n])
                        if key(cand) == key(best):
                            break
                        s, info = evaluate(cand)
                    improved = True
                    break
            if len(cache) >= max_evals:
                break
        if not improved:
            if all(step[n] <= min_steps[n] * 1.0001 for n in names):
                break
            step = {n: max(step[n] / 2, min_steps[n]) for n in names}
    seconds = time.perf_counter() - t_start
    hist = pd.DataFrame(rows)
    hist["best_so_far"] = hist.score.cummax()
    logger.info(f"optimise: {len(cache)} evaluations in {seconds:.0f} s, score {hist.score.iloc[0]:.3g} -> {best_score:.3g}")
    return OptimiseResult(best, best_score, best_info, hist, len(cache), seconds)
