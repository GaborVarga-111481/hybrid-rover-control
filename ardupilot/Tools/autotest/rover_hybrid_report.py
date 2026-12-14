#!/usr/bin/env python3
'''
Render hybrid_results.jsonl (written by rover_hybrid.py) as markdown tables
following the thesis tables 6.1 - 6.6.

usage: rover_hybrid_report.py [hybrid_results.jsonl] > results.md
'''

import json
import re
import sys

TABLES = [   # (key used in rover_hybrid.py, heading)
    ('joy', 'Table 6.1 - Disarmed vehicle and on-board joystick (T1-T11)'),
    ('hb', 'Table 6.2 - Handbrake and HOLD with RC link (T12-T18)'),
    ('fs', 'Table 6.3 - RC loss and failsafe (T19-T24)'),
    ('arm', 'Table 6.4 - Arming script, RC channel 6 (T25-T30)'),
    ('rev', 'Table 6.5 - Reversing, RC channel 7 (T31-T35)'),
    ('safety', 'Table 6.6 - Safety cases (B1-B6 = S1-S6)'),
    ('tel', 'ELRS custom telemetry, end to end (TEL1, not in the thesis tables)'),
]


def key(r):
    m = re.match(r'([A-Z])(\d+)', r['id'])
    return (m.group(1), int(m.group(2))) if m else (r['id'], 0)


def cell(s):
    return str(s).replace('|', '\\|').replace('\n', ' ')


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else 'hybrid_results.jsonl'
    results = {}
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line:
                r = json.loads(line)
                results[r['id']] = r          # last run of a case wins

    out = []
    total = {}
    for (table, title) in TABLES:
        rows = sorted([r for r in results.values() if r['table'] == table], key=key)
        if not rows:
            continue
        out.append('### %s\n' % title)
        out.append('| ID | Situation | Expected | Result | Measured | Coverage |')
        out.append('|---|---|---|---|---|---|')
        for r in rows:
            verdict = r['verdict']
            if r['coverage'].startswith('not testable'):
                verdict = 'N/A'
            total[verdict] = total.get(verdict, 0) + 1
            meas = '; '.join('%s: %s' % (k, v) for k, v in r['measurements'].items()) or '-'
            out.append('| %s | %s | %s | **%s** | %s | %s |' % (
                r['id'], cell(r['title']), cell(r['expected']), verdict, cell(meas), cell(r['coverage'])))
        out.append('')
        details = [r for r in rows if r['checks'] or r['notes'] or r.get('error')]
        for r in details:
            out.append('<details><summary>%s checks</summary>\n' % r['id'])
            for c in r['checks']:
                out.append('- %s %s%s' % ('[x]' if c['ok'] else '[ ] **FAILED**', cell(c['desc']),
                                          (' - observed: %s' % cell(c['observed'])) if c['observed'] else ''))
            for n in r['notes']:
                out.append('- note: %s' % cell(n))
            if r.get('error'):
                out.append('- error: %s' % cell(r['error']))
            out.append('\n</details>\n')
    summary = ', '.join('%s %u' % (k, v) for k, v in sorted(total.items()))
    print('Summary: %s\n' % summary)
    print('\n'.join(out))


if __name__ == '__main__':
    main()
