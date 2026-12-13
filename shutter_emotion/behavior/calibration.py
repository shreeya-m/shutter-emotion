"""
Calibrating preference for certain emotional attunement styles

Before demo, we use pairwise comparison querying to fit the model's weights
according to a certain preference, encoded in a reward function. The weights
are saved per participant as `config/<participant>_pref_weights.json`

Usage:
- Start a behavior_controller node
    ros2 run shutter_emotion calibration <participant>
- Stop the behavior controller node and start a new one:
    ros2 launch shutter_emotion demo.launch.py weights:=<participant>_pref
"""

import glob, json, os, random, re, subprocess, sys, time
from datetime import datetime

from ament_index_python.packages import get_package_share_directory

from behavior.behavior_controller import RESPONSES
from behavior.preference import fit

PLAY_SEC = 8.0
GAP_SEC = 1.0 #time to return to neutral

def set_behavior(name):
    subprocess.run(['ros2', 'param', 'set', '/behavior_controller', 'behavior', name],
                   check=True, stdout=subprocess.DEVNULL)

def play(xi):
    set_behavior('neutral')
    time.sleep(GAP_SEC)
    set_behavior(RESPONSES[xi][0])
    time.sleep(PLAY_SEC)

def ask(prompt, choices):
    while True:
        ans = input(prompt).strip().lower()
        if ans in choices:
            return ans
        print('  please type one of:', ', '.join(choices))

def config_dirs():
    """
    :return: [installed share config dir, source config dir (if found)]
    """
    share = get_package_share_directory('shutter_emotion')
    dirs = [os.path.join(share, 'config')]
    # <ws>/install/shutter_emotion/share/shutter_emotion -> <ws>/src/**/shutter_emotion/config
    ws = os.path.abspath(os.path.join(share, '..', '..', '..', '..'))
    for pkg_xml in glob.glob(os.path.join(ws, 'src', '**', 'shutter_emotion', 'package.xml'),
                             recursive=True):
        src_config = os.path.join(os.path.dirname(pkg_xml), 'config')
        if os.path.realpath(src_config) != os.path.realpath(dirs[0]):
            dirs.append(src_config)
        break
    return dirs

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
    participant = sys.argv[1]
    filename = f'{participant}_pref_weights.json'
    dirs = config_dirs()

    queries = QUERIES[:]
    random.shuffle(queries)
    comparisons = []
    try:
        for i, (s, a, b) in enumerate(queries, 1):
            if random.random() < 0.5:  # randomize play order
                a, b = b, a
            while True:
                print(f'\n[{i}/{len(queries)}] Imagine you feel', RESPONSES[s][0])
                print('Playing response 1')
                play(a)
                print('Playing response 2')
                play(b)
                set_behavior('neutral')
                ans = ask('Preferred 1 or 2? (r = replay) ', ['1', '2', 'r'])
                if ans != 'r':
                    break
            comparisons.append((s, a, b) if ans == '1' else (s, b, a))
    finally:
        print("Queries finished. Enjoy interacting!")
        set_behavior('')

    w = fit(comparisons)
    data = {
        'participant': participant,
        'time': datetime.now().isoformat(timespec='seconds'),
        'w': w.tolist(),
        'comparisons': comparisons,
    }
    print('\nweights [valence match, arousal match, positivity, energy] =', w.round(3).tolist())
    for d in dirs:
        path = os.path.join(d, filename)
        with open(path, 'w') as f:
            json.dump(data, f, indent=2)
        print('saved', path)
    print(f'\nrun with: weights:={participant}_pref')

if __name__ == '__main__':
    main()
