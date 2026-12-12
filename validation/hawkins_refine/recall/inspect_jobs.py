"""Read the archived scorer output and per-query traces without rerunning estimation."""
import json
from argparse import ArgumentParser
from collections import Counter
from pathlib import Path

parser = ArgumentParser()
parser.add_argument('run', type=Path)
parser.add_argument('--map', default='C5')
parser.add_argument('--mode', default='L6')
args = parser.parse_args()
results = json.loads((args.run / 'scoring/results.json').read_text())
folder = args.run / 'localization' / args.map / args.mode / 'localization'
trials = results['localization'][args.map][args.mode]['trials']
for name, trial in trials.items():
    print(name, trial['candidates']['counts'])
    with (folder / name / 'verification.jsonl').open() as raw:
        searches = [x for line in raw if (x := json.loads(line))['event'] == 'search']
    completed = [x for x in trial['candidates']['prefix'] if 'proposals' in x]
    assert len(completed) == len(searches)
    for event, score in zip(searches, completed):
        outcomes = Counter(p['reason'] for p in event['proposals'])
        assert sum(outcomes.values()) == score['proposals']
        print('  attempt', event['attempt'], score['gravity'], 'seeds', score['proposals'],
              'opposite', score['opposite_seeds'], 'correct seeds', score['correct_seeds'],
              'correct refined', score['correct_refined'], 'kept', len(event['candidates']),
              'fit outcomes', dict(outcomes))
