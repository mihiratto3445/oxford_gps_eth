#!/usr/bin/env python
"""Fail unless every TEST() in tests/*.cpp ran and passed.

catkin_test_results only checks the result files that exist. A test target that
was never built (e.g. gtest not found, so catkin_add_gtest skipped it) leaves no
file and goes unnoticed. This script lists every TEST(Suite, Name) in the test
sources and requires a passing <testcase> for each one in the JUnit results.

Usage: check_test_results.py <tests source dir> <test results dir>
Works with Python 2 (Kinetic, Melodic) and Python 3 (Noetic).
"""
from __future__ import print_function

import glob
import os
import re
import sys
import xml.etree.ElementTree as ET

TEST_RE = re.compile(r'^\s*TEST(?:_F)?\(\s*(\w+)\s*,\s*(\w+)\s*\)', re.MULTILINE)


def declared_tests(src_dir):
    tests = []
    for path in sorted(glob.glob(os.path.join(src_dir, '*.cpp'))):
        with open(path) as f:
            for suite, name in TEST_RE.findall(f.read()):
                tests.append((os.path.basename(path), suite, name))
    return tests


def result_cases(results_dir):
    """Map 'Suite.Name' -> list of passed flags, plus the files read."""
    cases = {}
    files = []
    for root, _, names in os.walk(results_dir):
        for fname in names:
            if not fname.endswith('.xml'):
                continue
            path = os.path.join(root, fname)
            files.append(path)
            try:
                tree = ET.parse(path)
            except ET.ParseError as e:
                print('ERROR: cannot parse %s: %s' % (path, e))
                cases.setdefault('__unparseable__', []).append(False)
                continue
            for tc in tree.iter('testcase'):
                name = tc.get('name', '')
                classname = tc.get('classname', '')
                passed = (tc.find('failure') is None and tc.find('error') is None and
                          tc.find('skipped') is None and tc.get('status', 'run') == 'run')
                # gtest: classname="Suite" name="Name"; rostest may prefix either part
                key = '%s.%s' % (classname.split('.')[-1], name.split('.')[-1])
                cases.setdefault(key, []).append(passed)
    return cases, files


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    src_dir, results_dir = sys.argv[1], sys.argv[2]

    tests = declared_tests(src_dir)
    cases, files = result_cases(results_dir)
    print('Declared tests: %d in %s' % (len(tests), src_dir))
    print('Result files:   %d in %s' % (len(files), results_dir))
    for path in sorted(files):
        print('  ' + os.path.relpath(path, results_dir))

    missing, failed = [], []
    for source, suite, name in tests:
        key = '%s.%s' % (suite, name)
        results = cases.get(key)
        if not results:
            missing.append('%s: %s' % (source, key))
        elif not all(results):
            failed.append('%s: %s' % (source, key))

    if '__unparseable__' in cases:
        failed.append('unparseable result file(s), see above')
    if not tests:
        failed.append('no TEST() found in %s' % src_dir)

    for label, items in (('NOT RUN', missing), ('FAILED', failed)):
        for item in items:
            print('%s: %s' % (label, item))
    if missing or failed:
        print('Test check FAILED: %d declared, %d not run, %d failed' % (len(tests), len(missing), len(failed)))
        return 1
    print('Test check passed: all %d declared tests ran and passed' % len(tests))
    return 0


if __name__ == '__main__':
    sys.exit(main())
