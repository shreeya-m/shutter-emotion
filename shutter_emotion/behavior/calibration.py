"""
Calibrating preference for certain emotional attunement styles

Before demo, we use pairwise comparison querying to fit the model's weights
according to a certain preference, encoded in a reward function. The weights
are saved to `config/pref_weights.json`
"""

import json, random, subprocess, sys, time
from behavior.behavior_controller import RESPONSES
from behavior.preference import fit

def play(xi):
    subprocess.run(['ros2', 'param', 'set', '/behavior_controller', 'behavior', RESPONSES[xi][0]])
    time.sleep(8)

# Queries that isolate for valence match, arousal match, 
# positivity, and energy
QUERIES = [
    # pure positivity bias
    ((0, 0), (1, 0), (-1, 0)),
    # pure energy bias
    ((0, 0), (0, 1), (0, -1)),
    # mirror sadness vs cheer up
    ((-1, -1), (-1, -1), (1, -1)),
    # match exhaustion vs energize
    ((0, -1), (0, -1), (0, 1)),
    # match high intensity vs calm down
    ((-1, 1), (-1, 1), (-1, -1)),
]

def main():
    queries = QUERIES[:]
    random.shuffle(queries)
    comparisons = []
    for s, a, b in queries:
        if random.random() < 0.5:  # randomize play order
            a, b = b, a
        print('Imagine you feel', RESPONSES[s][0])
        print('Playing response 1')
        play(a)
        print('Playing response 2')
        play(b)
        a_wins = input('Preferred 1 or 2? ').strip() == '1'
        comparisons.append((s, a, b) if a_wins else (s, b, a))
    w = fit(comparisons)
    with open(f'config/weights_{sys.argv[1]}.json', 'w') as f:
        json.dump({'w': w.tolist(), 'comparisons': comparisons}, f)
