"""Encodings shared by S_upper and S_lower."""
import numpy as np


def one_hot(k, n):
    v = np.zeros(n, np.float32)
    v[k] = 1.0
    return v
