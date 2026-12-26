"""Tries settings of an algorithm in many runs, says which is best, and how sure that is."""

from thunderjaw._core.lab import (
    Acceptance,
    Comparison,
    Experiment,
    Failed,
    Goal,
    Limit,
    Param,
    Results,
    Rule,
    Search,
    Summary,
    Training,
    least,
    limit,
    log,
    most,
    real,
    whole,
)


def Random() -> Search:
    return Search.random()


def Grid(steps: int = 10) -> Search:
    return Search.grid(steps)


def Halving(first: int = 2, cut: int = 3) -> Search:
    return Search.halving(first, cut)


def CmaEs(width: float = 0.3, size: int | None = None, new_seeds: bool = True) -> Search:
    return Search.cma_es(width, size, new_seeds)


def Bayes(first: int | None = None, batch: int = 1) -> Search:
    return Search.bayes(first, batch)


def Pareto(batch: int = 1) -> Search:
    return Search.pareto(batch)


__all__ = [
    "Acceptance", "Bayes", "CmaEs", "Comparison", "Experiment", "Failed", "Goal", "Grid", "Halving",
    "Limit", "Param", "Pareto", "Random", "Results", "Rule", "Search", "Summary",
    "Training",
    "least", "limit", "log", "most", "real", "whole",
]
