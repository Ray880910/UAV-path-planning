# This file implements the 3-opt heuristic used to refine candidate routes.
from __future__ import annotations

from typing import Callable, Iterable, List, Sequence, Tuple

Route = List[str]
EvaluateFn = Callable[[Sequence[str]], float]


#==========================================================================================
# Enumerate valid 3-opt segment boundaries for a route length.

def _candidate_segments(n: int) -> Iterable[Tuple[int, int, int]]:
    for i in range(1, n - 3):
        for j in range(i + 1, n - 2):
            for k in range(j + 1, n - 1):
                yield i, j, k


#==========================================================================================
# Reconnect a route according to one selected 3-opt reconnection pattern.

def _reconnect(route: Sequence[str], i: int, j: int, k: int, pattern: int) -> Route:
    a = route[:i]
    b = route[i:j]
    c = route[j:k]
    d = route[k:]
    if pattern == 0:
        return list(route)
    if pattern == 1:
        return list(a + b[::-1] + c + d)
    if pattern == 2:
        return list(a + b + c[::-1] + d)
    if pattern == 3:
        return list(a + c + b + d)
    if pattern == 4:
        return list(a + c[::-1] + b[::-1] + d)
    if pattern == 5:
        return list(a + c + b[::-1] + d)
    if pattern == 6:
        return list(a + b[::-1] + c[::-1] + d)
    return list(a + c[::-1] + b + d)


#==========================================================================================
# Improve a route by repeatedly applying the best beneficial 3-opt move.

def three_opt(route: Route, evaluate: EvaluateFn, max_passes: int = 3) -> Route:

    if len(route) < 5:
        return route
    best_route = list(route)
    best_cost = evaluate(best_route)
    for _ in range(max_passes):
        improved = False
        for i, j, k in _candidate_segments(len(best_route)):
            for pattern in range(1, 8):
                candidate = _reconnect(best_route, i, j, k, pattern)
                cost = evaluate(candidate)
                if cost + 1e-6 < best_cost:
                    best_cost = cost
                    best_route = candidate
                    improved = True
                    break
            if improved:
                break
        if not improved:
            break
    return best_route


__all__ = ["three_opt"]
