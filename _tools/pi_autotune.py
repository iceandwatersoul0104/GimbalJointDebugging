"""Run a repeatable CAN1 PI gain search on the raised chassis."""

import argparse
import csv
from dataclasses import asdict, dataclass
import hashlib
import importlib.util
import json
from pathlib import Path
import re
import shutil
import sys
import time

import numpy as np

import pi_board as board


WHEELS = (0x201, 0x202, 0x203, 0x204)
WEIGHTS = np.array([0.55, 0.20, 0.15, 0.10])
FIELD_NAMES = ['elapsed_ms'] + [f'{kind}_{wheel:03x}' for kind in ('target', 'rpm', 'cmd') for wheel in WHEELS]


@dataclass(frozen=True)
class Profile:
    rpm: int = 600
    duration_ms: int = 2500
    step_ms: int = 10
    settle_band: float = 0.05
    settle_dwell_ms: int = 200
    output_slew_per_s: float = 12000.0


def resample(samples, profile):
    rows = np.asarray(samples, dtype=float)
    if rows.ndim != 2 or rows.shape[1] != len(FIELD_NAMES) or not np.isfinite(rows).all():
        raise ValueError('Incomplete or invalid trial samples')
    t = rows[:, 0]
    grid = np.arange(0, profile.duration_ms + 1, profile.step_ms)
    intervals = np.diff(t)
    if (len(t) < 0.9 * len(grid) or t[0] != 0 or t[-1] < profile.duration_ms
            or (intervals <= 0).any() or (intervals > 30).any()):
        raise ValueError('Trial lacks the fixed time window or has an excessive sample gap')
    result = np.column_stack([np.interp(grid, t, column) for column in rows[:, 1:].T])
    target = result[:, :4]
    if np.max(np.abs(target[0])) > 1 or np.max(np.abs(np.abs(target[-20:]) - profile.rpm)) > 1:
        raise ValueError('Trial does not contain the fixed zero-to-reference speed profile')
    return grid, result


def score(samples, profile):
    grid, data = resample(samples, profile)
    target, speed, output = np.split(data, 3, axis=1)
    direction = np.sign(target[-1])
    error = np.abs(target - speed).mean(axis=1) / profile.rpm
    e = (error[0] / 2 + error[1:-1].sum() + error[-1] / 2) / (len(grid) - 1)
    m = np.maximum((speed * direction).max(axis=0) / profile.rpm - 1, 0).mean()
    violation = ((np.abs(target - direction * profile.rpm) > 1)
                 | (np.abs(speed * direction - profile.rpm) > profile.settle_band * profile.rpm))
    normalized_times = []
    for wheel in violation.T:
        last_bad = np.flatnonzero(wheel)[-1] + 1 if wheel.any() else 0
        if last_bad == len(grid) or grid[-1] - grid[last_bad] < profile.settle_dwell_ms:
            normalized_times.append(1.0)
        else:
            normalized_times.append(grid[last_bad] / profile.duration_ms)
    u = np.abs(np.diff(output, axis=0)).mean() / (profile.output_slew_per_s * profile.step_ms / 1000)
    metrics = np.clip([e, m, np.mean(normalized_times), u], 0, 1)
    return dict(zip(('E', 'M', 'T', 'U', 'J'), [*map(float, metrics), float(metrics @ WEIGHTS)]))


def optimize(evaluate, initial, budget):
    """Bounded best-neighbour pattern search, refining after a full poll."""
    scores = {}
    center = initial
    step = (0.5, 1.0)
    scores[center] = evaluate(*center)
    while len(scores) < budget and step[0] >= 0.0625:
        kp, ki = center
        neighbors = [(kp - step[0], ki), (kp + step[0], ki), (kp, ki - step[1]), (kp, ki + step[1])]
        for point in neighbors:
            if len(scores) >= budget:
                break
            if 1 <= point[0] <= 3 and 0 <= point[1] <= 4 and point not in scores:
                scores[point] = evaluate(*point)
        best = min(scores, key=scores.get)
        if scores[best] < scores[center] - 1e-9:
            center = best
        else:
            step = (step[0] / 2, step[1] / 2)
    return min(scores, key=scores.get)


def write_csv(path, fields, rows):
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def read_csv(path):
    with path.open(newline='', encoding='utf-8') as stream:
        return list(csv.DictReader(stream))


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def config_value(name):
    config = (board.ROOT / 'Core/Inc/chassis_config.h').read_text(encoding='utf-8')
    return float(re.search(rf'^#define {name} ([0-9.]+)f\b', config, re.M)[1])


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')


def restore(args):
    manifest = json.loads((args.out / 'manifest.json').read_text(encoding='utf-8'))
    baseline = args.out / manifest['baseline_image']
    tuning = args.out / manifest['tuning_image']
    board.flash(args.probe, args.frequency, tuning, baseline, exact_sector=args.out / 'pre-test-sector.bin')
    (args.out / 'firmware-state.txt').write_text('original firmware restored and verified\n', encoding='utf-8')
    print('ORIGINAL FIRMWARE RESTORED AND VERIFIED', flush=True)


def run(args):
    root = args.out.resolve()
    root.mkdir(parents=True, exist_ok=True)
    if (root / 'manifest.json').exists():
        raise FileExistsError('Use a new output directory for each search')
    baseline = root / 'baseline/GimbalJointDebugging.hex'
    baseline.parent.mkdir()
    shutil.copy2(args.baseline, baseline)
    shutil.copy2(args.baseline.with_suffix('.map'), baseline.with_suffix('.map'))
    tuning = args.tuning.resolve() if args.tuning else board.build_firmware(args.uv4, root / 'tuning')
    if not tuning.is_relative_to(root):
        raise ValueError('Keep the tuning image and MAP inside the run directory')
    initial = tuple(config_value(f'CHASSIS_WHEEL_K{name}') for name in 'PI')
    if not (1 <= initial[0] <= 3 and 0 <= initial[1] <= 4):
        raise ValueError('Baseline gains outside the tuning firmware bounds')
    profile = Profile(output_slew_per_s=max(config_value('CHASSIS_WHEEL_CURRENT_RISE_RATE'),
                                           config_value('CHASSIS_WHEEL_CURRENT_RELEASE_RATE')))
    manifest = {
        'profile': asdict(profile), 'weights': WEIGHTS.tolist(), 'baseline': initial,
        'budget': args.budget, 'repeats': args.repeats, 'bench': args.bench_note,
        'baseline_image': baseline.relative_to(root).as_posix(), 'baseline_sha256': sha256(baseline),
        'tuning_image': tuning.relative_to(root).as_posix(), 'tuning_sha256': sha256(tuning),
        'source_sha256': {name: sha256(board.ROOT / name) for name in
                          ('Core/Inc/chassis_config.h', 'Core/Src/chassis_control.c', 'Core/Src/ctrl.c',
                           '_tools/pi_board.py', '_tools/pi_autotune.py')},
    }
    write_json(root / 'manifest.json', manifest)
    board.flash(args.probe, args.frequency, baseline, tuning, backup=root / 'pre-test-sector.bin')
    state = root / 'firmware-state.txt'
    state.write_text('temporary tuning firmware installed\n', encoding='utf-8')
    print('TUNING FIRMWARE READY: switch from HL to CL centered, then hold forward', flush=True)
    trials = []
    failure = None
    try:
        with board.connect(args.probe, args.frequency) as session:
            bench = board.Bench(session.target, tuning)

            def evaluate(kp, ki):
                scores = []
                for rep in range(1, args.repeats + 1):
                    number = len(trials) + 1
                    print(f'Trial {number}: Kp={kp:g} Ki={ki:g} repeat={rep}/{args.repeats}', flush=True)
                    status, fault, raw = bench.trial(kp, ki, 90.0 if not trials else 12.0)
                    indexed = {wheel: i for i, wheel in enumerate(bench.order)}
                    samples = [(r[0], *(r[1 + group*4 + indexed[wheel]]
                                          for group in range(3) for wheel in WHEELS)) for r in raw]
                    csv_name = f'trial-{number:03d}.csv'
                    write_csv(root / csv_name, FIELD_NAMES, (dict(zip(FIELD_NAMES, r)) for r in samples))
                    result = dict(trial=number, kp=kp, ki=ki, repeat=rep, status=status, fault=fault, file=csv_name)
                    trials.append(result)
                    write_json(root / 'trials.json', trials)
                    if status != 2:
                        raise RuntimeError(f'Firmware stopped the test, state={status}, fault=0x{fault:02X}')
                    result.update(score(samples, profile))
                    write_json(root / 'trials.json', trials)
                    scores.append(result['J'])
                    print(f"Trial {number} J={result['J']:.6f}", flush=True)
                return float(np.mean(scores))

            optimize(evaluate, initial, args.budget)
    except (Exception, KeyboardInterrupt) as exc:
        failure = exc
        print(f'Search interrupted: {exc}', file=sys.stderr, flush=True)
    finally:
        print('TESTS STOPPED: release stick and select HL for firmware restoration', flush=True)
        try:
            with board.connect(args.probe, args.frequency) as session:
                for _ in board.Bench.wait(65):
                    try:
                        board.safe_to_flash(session.target, tuning)
                    except RuntimeError:
                        continue
                    break
                else:
                    raise TimeoutError('Still waiting for HL/OFF and four zero speeds/commands')
            restore(args)
        except Exception as exc:
            print(f'Original firmware restoration requires attention: {exc}', file=sys.stderr, flush=True)
            failure = failure or exc
        if results_exist(trials, args.repeats):
            if importlib.util.find_spec('matplotlib') is None:
                print('Measured data saved; run the report command with a matplotlib-enabled Python', flush=True)
            else:
                report(root)
    if failure is not None:
        raise SystemExit(str(failure))


def results_exist(trials, repeats):
    counts = {}
    for row in trials:
        if 'J' in row:
            key = row['kp'], row['ki']
            counts[key] = counts.get(key, 0) + 1
    return any(count == repeats for count in counts.values())


def report(root):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    manifest = json.loads((root / 'manifest.json').read_text(encoding='utf-8'))
    profile = Profile(**manifest['profile'])
    trials = json.loads((root / 'trials.json').read_text(encoding='utf-8'))
    groups = {}
    for trial in trials:
        if trial['status'] != 2 or 'J' not in trial:
            continue
        rows = [[float(row[key]) for key in FIELD_NAMES] for row in read_csv(root / trial['file'])]
        trial.update(score(rows, profile))
        grid, series = resample(rows, profile)
        groups.setdefault((trial['kp'], trial['ki']), []).append((trial, series))
    stats = []
    for (kp, ki), measured in groups.items():
        if len(measured) == manifest['repeats']:
            stats.append(dict(kp=kp, ki=ki, trials=len(measured), **{
                metric: float(np.mean([trial[metric] for trial, _ in measured])) for metric in ('E', 'M', 'T', 'U', 'J')
            }, J_sd=float(np.std([trial['J'] for trial, _ in measured]))))
    if not stats:
        raise ValueError('No complete repeated candidates to compare')
    baseline = next(row for row in stats if (row['kp'], row['ki']) == tuple(manifest['baseline']))
    best = min(stats, key=lambda row: row['J'])
    write_csv(root / 'candidates.csv', list(stats[0]), stats)
    columns = ['trial', 'kp', 'ki', 'repeat', 'status', 'fault', 'file', 'E', 'M', 'T', 'U', 'J']
    write_csv(root / 'trials.csv', columns, trials)
    write_json(root / 'result.json', {'baseline': baseline, 'best': best, 'tested_candidates': len(stats)})

    before, after = [np.mean([series for _, series in groups[(row['kp'], row['ki'])]], axis=0)
                     for row in (baseline, best)]
    plt.style.use('seaborn-v0_8-whitegrid')
    fig, axes = plt.subplots(2, 2, figsize=(10.5, 6.5), sharex=True, layout='constrained')
    for i, axis in enumerate(axes.flat):
        direction = np.sign(before[-1, i])
        axis.plot(grid / 1000, before[:, i] * direction, '--', c='0.20', label='Target')
        axis.plot(grid / 1000, before[:, 4+i] * direction, c='#a54d22', label='Baseline')
        axis.plot(grid / 1000, after[:, 4+i] * direction, c='#087f8c', label='Best tested')
        axis.set(title=f'Wheel 0x{WHEELS[i]:03X}', xlabel='Time (s)', ylabel='Rotor speed (RPM)')
    axes.flat[0].legend(loc='lower right')
    fig.suptitle('Raised chassis · measured PI response', fontweight='bold')
    fig.savefig(root / 'response.png', dpi=165)
    plt.close(fig)

    fig, (trend, search) = plt.subplots(1, 2, figsize=(11.5, 4.4), layout='constrained')
    valid = [trial for trial in trials if 'J' in trial]
    trend.plot([row['trial'] for row in valid], [row['J'] for row in valid], 'o-', color='#087f8c', lw=1.4)
    trend.axhline(baseline['J'], ls='--', c='#a54d22', label='Baseline mean')
    trend.axhline(best['J'], ls=':', c='#145750', label='Best candidate mean')
    trend.set(xlabel='Pulse number', ylabel='J (lower is better)', title='Measured trial scores')
    trend.legend()
    points = search.scatter([r['kp'] for r in stats], [r['ki'] for r in stats], c=[r['J'] for r in stats],
                            cmap='viridis_r', s=105, edgecolors='0.25')
    search.scatter(best['kp'], best['ki'], marker='*', s=280, facecolors='none', edgecolors='#b63322', label='Best')
    search.legend()
    search.set(xlabel='Kp', ylabel='Ki', title='Parameter search · measured means', xlim=(0.8, 3.2), ylim=(-0.35, 4.35))
    fig.colorbar(points, ax=search, label='Mean J')
    fig.savefig(root / 'search.png', dpi=165)
    plt.close(fig)
    print(json.dumps({'baseline': baseline, 'best': best}, ensure_ascii=False), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    build = sub.add_parser('build')
    build.add_argument('--out', type=Path, required=True)
    build.add_argument('--uv4', type=Path, required=True)
    live = sub.add_parser('run')
    live.add_argument('--baseline', type=Path, required=True)
    live.add_argument('--tuning', type=Path)
    live.add_argument('--uv4', type=Path)
    live.add_argument('--budget', type=int, default=9)
    live.add_argument('--repeats', type=int, default=2)
    live.add_argument('--bench-note', required=True, help='Record the chassis mounting and test conditions')
    rollback = sub.add_parser('restore')
    for cmd in (live, rollback):
        cmd.add_argument('--out', type=Path, required=True)
        cmd.add_argument('--probe', required=True)
        cmd.add_argument('--frequency', type=int, default=500_000)
    replay = sub.add_parser('report')
    replay.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    if args.command == 'build':
        print(board.build_firmware(args.uv4, args.out))
    elif args.command == 'run':
        if not args.tuning and not args.uv4:
            parser.error('run requires --tuning or --uv4')
        if not 5 <= args.budget <= 25 or not 2 <= args.repeats <= 4:
            parser.error('use 5–25 candidates and 2–4 repeats per candidate')
        run(args)
    elif args.command == 'restore':
        restore(args)
    else:
        report(args.out)


if __name__ == '__main__':
    main()
