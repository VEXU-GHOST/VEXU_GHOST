#!/usr/bin/env python3
"""Build the CI results comment for a PR from downloaded ci_results artifacts.

usage: report.py <results-dir> <out.md> [--jobs JSON] [--baseline-coverage coverage.json]
<results-dir> holds one sub-directory per artifact (as written by actions/download-artifact).
"""
import argparse
import glob
import json
import os

MARKER = '<!-- vexu-ghost-ci-report -->'
ICON = {'pass': ':white_check_mark:', 'fail': ':x:', 'warn': ':warning:', 'skip': ':fast_forward:',
        'success': ':white_check_mark:', 'failure': ':x:', 'cancelled': ':no_entry_sign:',
        'skipped': ':fast_forward:', 'missing': ':grey_question:'}


def read_status(results, name):
    for path in glob.glob(os.path.join(results, '**', f'{name}.status'), recursive=True):
        with open(path) as f:
            lines = f.read().splitlines() + ['', '']
        return lines[0] or 'missing', lines[1]
    return 'missing', ''


def find_json(results, name):
    for path in glob.glob(os.path.join(results, '**', name), recursive=True):
        with open(path) as f:
            return json.load(f)
    return None


def find_text(results, name):
    for path in glob.glob(os.path.join(results, '**', name), recursive=True):
        with open(path) as f:
            return f.read()
    return None


def pct(cov):
    return cov.get('line_percent') if cov else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('results')
    ap.add_argument('out')
    ap.add_argument('--jobs', default='{}', help='JSON of needs.<job>.result')
    ap.add_argument('--baseline-coverage')
    ap.add_argument('--run-url', default='')
    ap.add_argument('--sha', default='')
    args = ap.parse_args()
    jobs = json.loads(args.jobs)
    r = args.results

    rows = []
    for label, job, status in [
        ('ROS build', 'ros-build', 'build'),
        ('ROS tests', 'ros-build', 'tests'),
        ('V5 firmware (CLYDE)', 'pros-firmware', 'pros-CLYDE'),
        ('V5 firmware (BLINKY)', 'pros-firmware', 'pros-BLINKY'),
        ('Sensor host firmware (RP2040)', 'sensor-host-firmware', 'sensor-host'),
        ('Lint (report only)', 'ros-build', 'lint'),
        ('Coverage (report only)', 'ros-build', 'coverage'),
    ]:
        s, detail = read_status(r, status)
        if s == 'missing' and job not in jobs:
            continue
        if s == 'missing' and jobs.get(job) in ('skipped', 'cancelled'):
            s, detail = jobs[job], f'job {jobs[job]}'
        rows.append(f'| {label} | {ICON.get(s, s)} {s} | {detail} |')

    out = [MARKER, '## CI results', '']
    if args.sha:
        out.append(f'Commit `{args.sha[:8]}`' + (f' · [workflow run]({args.run_url})' if args.run_url else ''))
        out.append('')
    out += ['| Check | Result | Details |', '| --- | --- | --- |'] + rows + ['']

    tests = find_json(r, 'tests.json')
    if tests:
        failing = {k: v for k, v in tests['targets'].items() if v['failures']}
        out.append(f"**Tests:** {tests['total_tests']} test cases in {len(tests['targets'])} targets, "
                   f"{tests['failed_tests']} failed. Only targets in `scripts/ci/stable_tests.txt` "
                   "block merging; the rest are quarantined.")
        out.append('')
        if failing:
            out += ['<details><summary>Failing tests</summary>', '',
                    '| Target | Blocking | Failed cases |', '| --- | --- | --- |']
            for k, v in sorted(failing.items()):
                cases = ', '.join(f'`{c}`' for c in v['failures'][:10])
                if len(v['failures']) > 10:
                    cases += f" and {len(v['failures']) - 10} more"
                out.append(f"| `{k}` | {'yes' if v['stable'] else 'no (quarantined)'} | {cases} |")
            out += ['', '</details>', '']
        for k in tests.get('missing_stable_targets', []):
            out.append(f'- :x: stable test target `{k}` did not run')

    cov = find_json(r, 'coverage.json')
    if cov:
        line = f"**Coverage:** {pct(cov):.1f}% of lines in first-party code"
        if args.baseline_coverage and os.path.exists(args.baseline_coverage):
            with open(args.baseline_coverage) as f:
                base = pct(json.load(f))
            if base is not None:
                line += f" ({pct(cov) - base:+.1f} points vs `develop`)"
        out.append(line + '.')
        files = cov.get('files', [])
        per_pkg = {}
        for fl in files:
            parts = fl['filename'].split('/')
            pkg = parts[1] if len(parts) > 1 else parts[0]
            agg = per_pkg.setdefault(pkg, [0, 0])
            agg[0] += fl.get('line_covered', 0)
            agg[1] += fl.get('line_total', 0)
        if per_pkg:
            out += ['', '<details><summary>Coverage by package</summary>', '',
                    '| Package | Lines covered |', '| --- | --- |']
            for pkg, (c, t) in sorted(per_pkg.items()):
                out.append(f'| {pkg} | {100.0 * c / t if t else 0:.1f}% ({c}/{t}) |')
            out += ['', '</details>']
        out.append('')

    lint = find_text(r, 'lint.md')
    if lint:
        out += ['<details><summary>Lint report (does not block)</summary>', '', lint.strip(), '',
                '</details>', '']

    out.append('Artifacts (firmware binaries, JUnit XML, coverage, logs) are on the workflow run.')
    os.makedirs(os.path.dirname(args.out) or '.', exist_ok=True)
    with open(args.out, 'w') as f:
        f.write('\n'.join(out) + '\n')


if __name__ == '__main__':
    main()
