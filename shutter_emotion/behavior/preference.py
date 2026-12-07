import numpy as np

STATES = [(v, a) for v in (-1, 0, 1) for a in (-1, 0, 1)]

# Feature function
def phi(s, xi):
    (vH, aH), (vR, aR) = s, xi
    return np.array(
        [
            -abs(vR - vH),  # Does human want valence matching?
            -abs(aR - aH), # Does human want arousal matching?
            vR, # Does human want more positivity in general?
            aR # Does human want more energy in general?
        ], dtype=float)

# Reward function
def reward(s, xi, w):
    return w @ phi(s, xi)

# Bradley-Terry: P(xi1 > xi2 | s)
def prob(s, xi1, xi2, w):
    return 1 / (1 + np.exp(reward(s, xi2, w) - reward(s, xi1, w)))

# Fit using Bradely Terry model
def fit(comparisons, lr=0.1, steps=5000, l2=0.01):
    w = np.zeros(4)
    for _ in range(steps):
        grad = np.mean([(1 - prob(s, win, lose, w)) * (phi(s, win) - phi(s, lose))
                        for s, win, lose in comparisons], axis=0)
        w += lr * (grad - l2 * w)
    return w

def choose_response(s, w):
    return max(STATES, key=lambda xi: reward(s, xi, w))