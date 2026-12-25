"""Docking duration policy; zero disables only the total elapsed-time limit."""
import math


def valid_runtime(limit):
    return math.isfinite(limit) and (limit == 0 or 10 <= limit <= 120)


def within_runtime(elapsed, limit):
    return limit == 0 or elapsed <= limit
