#!/usr/bin/env python3
"""Reuse existing CPU tests; exclude only the explicitly expensive RT checks."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import unittest

MODULE = Path(__file__).resolve().parents[1]
NS3 = MODULE.parents[1]
SERVER = MODULE / 'model/ns3sionna'
os.environ['CUDA_VISIBLE_DEVICES'] = ''
sys.path.insert(0, str(SERVER))
sys.path.insert(0, str(SERVER / 'tests'))


def flatten(suite):
    for item in suite:
        if isinstance(item, unittest.TestSuite):
            yield from flatten(item)
        else:
            yield item


class DiagnosticResult(unittest.TextTestResult):
    def addError(self, test, error):
        super().addError(test, error)
        exception = error[1]
        if isinstance(exception, subprocess.SubprocessError):
            self.stream.writeln(f'Native stdout: {getattr(exception, "stdout", None)}')
            self.stream.writeln(f'Native stderr: {getattr(exception, "stderr", None)}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--strict', action='store_true',
        help='Run live RT regressions and treat any skipped test as a failure',
    )
    args = parser.parse_args()
    runner = list((NS3 / 'build/utils').glob('*test-runner-*'))
    if len(runner) != 1:
        raise RuntimeError('Build test-runner and sionna-test first')
    for suite in ('he-effective-sinr-mapping', 'sionna', 'sionna-mimo-csi-feedback', 'dl-mu-mimo-runtime',
                  'sionna-ideal-rate', 'dl-mu-mimo-ru', 'he-dl-mu-spectrum-ru', 'ul-mu-mimo',
                  'he-ul-mu-mimo-phy-adapter'):
        subprocess.run([str(runner[0]), '--suite=' + suite, '--verbose'], check=True, cwd=NS3)
    subprocess.run([sys.executable, str(SERVER / 'tests/test_imports.py')], check=True)
    # Import checks must establish the actual RT backend in this process too.
    import benchmark_sumimo
    benchmark_sumimo.runtime()
    modules = ('test_cpu_environment', 'test_random_streams', 'test_experiment_bundle', 'test_provenance', 'test_calibrate_eesm', 'test_benchmark_sumimo',
               'test_benchmark_rt_convergence', 'test_benchmark_cache_ipc', 'test_benchmark_mobility_storage', 'test_benchmark_live_scaling', 'test_benchmark_physical_aging', 'test_benchmark_backends',
               'test_mimo_data_contract', 'test_passive_irs', 'test_passive_objects', 'test_irs_stage1', 'test_mobility_storage', 'test_lookahead_storage',
               'test_deterministic_mobility', 'test_coherence_time_units')
    tests = unittest.TestLoader().loadTestsFromNames(modules)
    selected = unittest.TestSuite()
    for test in flatten(tests):
        requires_fresh_rt = (
            type(test).__name__ == 'TestServerGeometry'
            or test._testMethodName == 'test_fresh_process_real_traces_match_all_budgets_and_seeds'
        )
        if requires_fresh_rt and not args.strict:
            print('Separate RT validation:', test.id(), flush=True)
        else:
            selected.addTest(test)
    result = unittest.TextTestRunner(verbosity=2, resultclass=DiagnosticResult).run(selected)
    if args.strict and result.skipped:
        print(f'Strict regression run failed: {len(result.skipped)} skipped tests', file=sys.stderr)
        return 1
    return 0 if result.wasSuccessful() else 1


if __name__ == '__main__':
    raise SystemExit(main())
