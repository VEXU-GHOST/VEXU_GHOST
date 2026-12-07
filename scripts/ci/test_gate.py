#!/usr/bin/env python3
"""Summarize colcon JUnit results and fail only on stable (non-quarantined) tests."""
import argparse
import glob
import json
import os
import sys
import xml.etree.ElementTree as ET


def load_stable(path):
    if not os.path.exists(path):
        return set()
    with open(path) as f:
        return {ln.strip() for ln in f if ln.strip() and not ln.startswith('#')}


def parse_results(build_base):
    targets = {}
    for xml in sorted(glob.glob(os.path.join(build_base, '*', 'test_results', '**', '*.xml'),
                            recursive=True)):
        pkg = os.path.relpath(xml, build_base).split(os.sep)[0]
        name = os.path.splitext(os.path.basename(xml))[0]
        if name.endswith('.gtest'):
            name = name[:-len('.gtest')]
        key = f'{pkg}/{name}'
        entry = targets.setdefault(key, {'package': pkg, 'tests': 0, 'failures': [], 'skipped': 0})
        try:
            root = ET.parse(xml).getroot()
        except ET.ParseError as e:
            entry['failures'].append(f'unreadable result file: {e}')
            continue
        for case in root.iter('testcase'):
            entry['tests'] += 1
            if case.find('skipped') is not None:
                entry['skipped'] += 1
            elif case.find('failure') is not None or case.find('error') is not None:
                entry['failures'].append(f"{case.get('classname', '')}.{case.get('name', '')}")
    return targets


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--build-base', required=True)
    ap.add_argument('--stable', required=True)
    ap.add_argument('--out', required=True)
    args = ap.parse_args()

    stable = load_stable(args.stable)
    targets = parse_results(args.build_base)
    blocking, quarantined = [], []
    for key, t in sorted(targets.items()):
        t['stable'] = key in stable
        if t['failures']:
            (blocking if t['stable'] else quarantined).append(key)
    missing_stable = sorted(stable - set(targets))

    summary = {
        'targets': targets,
        'total_tests': sum(t['tests'] for t in targets.values()),
        'failed_tests': sum(len(t['failures']) for t in targets.values()),
        'blocking_failures': blocking,
        'quarantined_failures': quarantined,
        'missing_stable_targets': missing_stable,
    }
    with open(os.path.join(args.out, 'tests.json'), 'w') as f:
        json.dump(summary, f, indent=1, sort_keys=True)

    print(f"{summary['total_tests']} tests in {len(targets)} targets, "
          f"{summary['failed_tests']} failed")
    for key in quarantined:
        print(f'QUARANTINED FAILURE (not blocking): {key}: {targets[key]["failures"]}')
    for key in blocking:
        print(f'STABLE TEST FAILED: {key}: {targets[key]["failures"]}')
    for key in missing_stable:
        print(f'STABLE TEST DID NOT RUN: {key}')

    status = 'fail' if blocking or missing_stable else 'pass'
    detail = f"{summary['total_tests']} tests, {summary['failed_tests']} failed"
    with open(os.path.join(args.out, 'tests.status'), 'w') as f:
        f.write(f'{status}\n{detail}\n')
    return 1 if status == 'fail' else 0


if __name__ == '__main__':
    sys.exit(main())
