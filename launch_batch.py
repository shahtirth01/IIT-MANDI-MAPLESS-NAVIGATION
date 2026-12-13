"""Reproduce each paired matrix in a fresh directory, preserving all stops."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from threadpoolctl import threadpool_limits
from mentorpi_launch_experiment import run


def case(job):
    with threadpool_limits(limits=1):
        return run(*job)


def jobs(root):
    for suite, number in [('arena',4), ('arena',11), ('atlas',12)]:
        for variant in ('baseline','packet','survey','anchored'):
            yield suite, number, 7, variant, root/'trial-d'
    for name, seeds, variants in [
        ('trial-d',(7,82937),('fixed','calibrated','online')),
        ('trial-g',(7,93721),('reachable_fixed','reachable_online')),
    ]:
        for seed in seeds:
            for suite, numbers in [('arena',range(1,21)),('atlas',range(11,21))]:
                for number in numbers:
                    for variant in variants:
                        yield suite, number, seed, variant, root/name


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--workers',type=int,default=5)
    args = parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for row in pool.map(case,jobs(args.output)):
            print(row,flush=True)
