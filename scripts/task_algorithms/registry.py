#!/usr/bin/env python3
"""Registry for task allocation algorithms.

The registry degrades gracefully if optional algorithm dependencies are missing.
This keeps the GUI usable even when a heavier algorithm (for example MURDTAP
requiring numpy) is unavailable in the current Python environment.
"""

from task_algorithms.auction import AuctionAlgorithm
from task_algorithms.cbba import CbbaAlgorithm


ALGORITHM_REGISTRY = {
    AuctionAlgorithm.name: AuctionAlgorithm,
    CbbaAlgorithm.name: CbbaAlgorithm,
}
ALGORITHM_IMPORT_ERRORS = {}


try:
    from task_algorithms.murdtap import MurdtapAlgorithm
except Exception as e:
    ALGORITHM_IMPORT_ERRORS["murdtap"] = str(e)
else:
    ALGORITHM_REGISTRY[MurdtapAlgorithm.name] = MurdtapAlgorithm


try:
    from task_algorithms.hungarian import HungarianAlgorithm
except Exception as e:
    ALGORITHM_IMPORT_ERRORS["hungarian"] = str(e)
else:
    ALGORITHM_REGISTRY[HungarianAlgorithm.name] = HungarianAlgorithm


def list_algorithm_names():
    return sorted(ALGORITHM_REGISTRY.keys())


def get_algorithm(name):
    key = str(name or "").strip()
    if key in ALGORITHM_IMPORT_ERRORS:
        raise RuntimeError(f"Allocation algorithm '{key}' is unavailable: {ALGORITHM_IMPORT_ERRORS[key]}")
    if key not in ALGORITHM_REGISTRY:
        raise KeyError(f"Unknown allocation algorithm: {name}")
    return ALGORITHM_REGISTRY[key]()


def get_algorithm_default_options(name):
    key = str(name or "").strip()
    if key in ALGORITHM_IMPORT_ERRORS:
        raise RuntimeError(f"Allocation algorithm '{key}' is unavailable: {ALGORITHM_IMPORT_ERRORS[key]}")
    if key not in ALGORITHM_REGISTRY:
        raise KeyError(f"Unknown allocation algorithm: {name}")
    return dict(ALGORITHM_REGISTRY[key].default_options())


def get_unavailable_algorithms():
    return dict(ALGORITHM_IMPORT_ERRORS)
