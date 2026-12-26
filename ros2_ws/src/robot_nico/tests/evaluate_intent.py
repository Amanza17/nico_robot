"""Exam of the fast classifier alone, without ROS:  python3 evaluate_intent.py [output.json]"""
import json
from pathlib import Path
import re
import sys
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
from intent_core import FastIntent, plain  # noqa: E402
import train_intent  # noqa: E402


def grade(got, action, place, environment):
    """None = does not apply, as in evaluate_voice.py."""
    return (got['action'] in action.split('|'),
            None if not place else bool(re.search(plain(place), plain(got['place']))),
            None if environment == 'any' or not place else got['environment'] == environment)


def main():
    model = FastIntent(ROOT/'config/intent.npz')
    known = {' '.join(s[1]) for s in train_intent.examples()}
    report = {}
    for name in ('voice_phrases', 'voice_phrases_new', 'voice_phrases_blind', 'voice_phrases_final', 'voice_phrases_modes'):
        rows = []
        for text, *expected in yaml.safe_load((ROOT/f'tests/{name}.yaml').read_text()):
            assert plain(text) not in known, f'exam phrase in the training: {text}'
            begin = time.perf_counter()
            got = model(text)
            rows.append(dict(text=text, expected=expected, seconds=time.perf_counter()-begin,
                             ok=grade(got, *expected), **got))
        report[name] = rows
        for limit in (0.0, 0.6, 0.7, 0.8):
            sure = [r for r in rows if r['confidence'] >= limit]
            totals = [f'{sum(r["ok"][k] is True for r in sure)}/{sum(r["ok"][k] is not None for r in sure)}' for k in range(3)]
            print(f'{name:20s} sure>={limit}: answers {len(sure)}/{len(rows)}  action {totals[0]}  place {totals[1]}  '
                  f'environment {totals[2]}')
        for r in rows:
            if False in r['ok']:
                print('   X', f'{r["confidence"]:.2f}', r['text'], '->', r['action'], '|', r['place'], '|', r['environment'])
    every = [r['seconds'] for rows in report.values() for r in rows]
    print(f'mean {1000*sum(every)/len(every):.2f} ms, max {1000*max(every):.2f} ms')
    if len(sys.argv) > 1:
        json.dump(report, open(sys.argv[1], 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
