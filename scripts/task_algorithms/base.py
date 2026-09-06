#!/usr/bin/env python3
"""Base interface for task allocation algorithms."""

from abc import ABC, abstractmethod


class AllocationAlgorithm(ABC):
    name = "base"

    @classmethod
    def default_options(cls):
        return {}

    @abstractmethod
    def solve(self, problem, options=None):
        raise NotImplementedError
