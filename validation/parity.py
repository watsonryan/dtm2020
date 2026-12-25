#!/usr/bin/env python3
## @file parity.py
# @brief Build the C++ and Fortran drivers and compare deterministic DTM2020 cases.
# @author Watson
"""Compare DTM2020 C++ against local MCM Fortran routines."""

## @namespace parity
# @brief Fortran compilation, deterministic drivers and per-field error statistics.

import argparse
import csv
import hashlib
import json
import math
import os
import platform
import random
import statistics
import subprocess
import sys
import tempfile
from pathlib import Path

## @brief Directory containing the drivers, build rules and reference manifest.
here = Path(__file__).resolve().parent
## @brief Source tree containing the C++ library and tracked operational fixture.
repository = here.parent
## @brief Seed used to restart the pseudorandom sequence for each mode.
seed = 20201225
## @brief Driver output order, with uncertainty in percent only for operational modes.
fields = (
    'temperature_k exospheric_temp_k density_g_cm3 mean_mol_mass_g '
    'd_h_g_cm3 d_he_g_cm3 d_o_g_cm3 d_n2_g_cm3 d_o2_g_cm3 d_n_g_cm3 sigma_pct'
).split()
## @brief Largest accepted relative error for each nonzero reference field.
limit = 1e-11
## @brief GNU Fortran executable selected by the FC environment variable.
fc = os.environ.get('FC', 'gfortran')
## @brief Use binary64 REAL and DOUBLE PRECISION, check bounds and disable contraction.
fort_flags = ['-std=legacy', '-fdefault-real-8', '-fdefault-double-8', '-ffp-contract=off',
              '-O0', '-ffree-line-length-none', '-fcheck=bounds']


## @brief Generate repeatable inputs for the selected reference implementation.
# @param mode Operational mode (`mcm` or `plain`) or `research`.
# @return Pairs of group name and numeric inputs. Hourly profiles append the 24 samples
# used to verify the C++ history builder after the ten packed ap60 values.
def cases(mode):
    r = random.Random(seed).uniform

    ## @brief Draw a location, time and flux pair before adding the activity drivers.
    # @return Altitude, latitude, longitude, local solar hours, day, daily flux and mean flux.
    def point():
        mean = r(80, 205)
        return [r(150, 1000), r(-90, 90), r(0, 360), r(0, 24), r(1, 366), mean + r(-15, 15), mean]

    if mode == 'research':
        for altitude in [300, 800]:
            for flux in [80, 180]:
                yield 'benchmark_inputs', [altitude, 0, 0, 12, 180, flux, flux] + [15] * 10
        for _ in range(2500):
            yield 'varying_history', point() + [r(0, 150) for _ in range(10)]
        for _ in range(2500):
            yield 'high_activity', point() + [r(170, 656) for _ in range(10)]
        for lat in range(-90, 91):
            for flux in [139.99, 140, 160, 180, 190, 200]:
                yield 'latitude_grid', [650, lat, 30, 12, 180, flux, 100, 2, 2, 200, 2, 2, 42, 2, 2, 2, 2]
        for ap in [400, 600]:
            yield 'diagnostics', [400, 0, 0, 12, 180, 120, 120] + [ap] * 10
        for _ in range(1000):
            # Derive every slot from the same 24 hourly samples, indexed by hours ago.
            floor, peak, center, width = r(2, 70), r(300, 600), r(0, 23), r(2, 8)
            history = [
                floor + (peak - floor) * math.exp(-0.5 * ((hour - center) / width) ** 2)
                for hour in range(24)
            ]
            slots = [history[4], *history[:4], statistics.mean(history)]
            slots += [statistics.mean(history[i:i+3]) for i in (5, 9, 14, 19)]
            yield 'hourly_profile', point() + slots + history
        for ap in (0, 0.1, 2, 2.5, 154, 166.87, 166.89, 179, 293.99, 294, 294.01, 617, 656.99, 657):
            yield 'table_edges', [400, 0, 0, 12, 180, 120, 120] + [ap] * 10
        for sign in (-1, 1):
            for lat in (29.999, 30, 30.001, 69.999, 70, 70.001):
                for flux in (139.999, 140, 159.999, 160, 179.999, 180, 189.999, 190, 199.999, 200):
                    yield 'branch_edges', [400, sign * lat, 0, 23.999, 60, flux, 100,
                                           2, 10, 200, 3, 5, 42, 30, 50, 9, 6]

    if mode == 'mcm':
        with (repository / 'testdata/operational_vectors.csv').open() as f:
            reader = csv.reader(f)
            next(reader, None)
            golden = list(reader)
        if len(golden) != 36 or any(len(row) != 19 for row in golden):
            raise ValueError('Expected 36 golden inputs in this snapshot')
        for row in golden:
            yield 'golden_inputs', list(map(float, row[:9]))
        for _ in range(2500):
            yield 'random', point() + [r(0, 9), r(0, 9)]

    if mode != 'research':
        for _ in range(1000):
            q = point()
            q[0] = r(120.001, 150)
            yield 'transition', q + [r(0, 9), r(0, 9)]
    activity = [3, 2] if mode != 'research' else [2, 10, 200, 3, 5, 42, 30, 50, 9, 6]
    for alt in [120.001, 149.999, 150, 150.001, 199.99, 200, 200.01, 499.99, 500, 500.01,
                1000, 1499.999, 1500]:
        for lat in [-90, 0, 90]:
            for day in [1, 366]:
                yield 'boundaries', [alt, lat, 291, 0, day, 125, 120] + activity
    for _ in range(256):
        q = point()
        q[0] = r(1000, 1500)
        yield 'upper_atmosphere', q + activity


## @brief Fingerprint the exact file bytes used for validation.
# @param path Source, fixture or coefficient file.
# @return Lowercase hexadecimal SHA-256 digest.
def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


## @brief Verify the local Fortran sources and coefficient tables against the manifest.
# @param root Root of the supplied SWAMI MCM checkout.
# @return Manifest with the upstream revision and checked file digests.
# @throws ValueError If a file differs from the pinned version.
def verify_reference(root):
    manifest = json.loads((here / 'reference.json').read_text())
    for name, expected in manifest['sha256'].items():
        actual = digest(root / name)
        if actual != expected:
            raise ValueError(f'{name}: expected SHA-256 {expected}, got {actual}')
    return manifest


## @brief Build a Fortran driver using the verified external routines.
# @details Standalone builds substitute the MCM table reader in a temporary copy.
# The research copy also corrects the history array extent and longitude intent.
# @param mode Reference variant to compile, one of `mcm`, `plain` or `research`.
# @param work Temporary directory for the adjusted sources and executable.
# @param root Verified SWAMI MCM source tree.
# @return Path to the executable for this variant.
def compile_fortran(mode, work, root):
    mcm = root / 'src/libswamif/dtm2020_F107_Kp-subr_MCM.f90'
    sigma = root / 'src/libswamif/dtm2020_sigma_function.f90'
    target = work / mode
    flags = [fc, *fort_flags]
    fort = mcm
    if mode != 'mcm':
        # Standalone lecdtm reads an uninitialized unit. Use the MCM reader,
        # whose unit is supplied by the driver. Only modify temporary files.
        name = 'dtm2020_F30_Hp-subr.f90' if mode == 'research' else 'dtm2020_F107_Kp-subr.f90'
        source = (root / 'src/dtm2020' / name).read_text()
        reader = mcm.read_text()
        reader = reader[reader.index('subroutine lecdtm(iu10)'):]
        start = source.index('subroutine lecdtm')
        end = source.index('end subroutine lecdtm') + len('end subroutine lecdtm')
        source = source[:start] + reader + '\n' + source[end:]
        if mode == 'research':
            # dtm5 consumes ten slots and GEOGM writes its longitude argument.
            source = source.replace('dimension(7), intent(in) :: ap60', 'dimension(10), intent(in) :: ap60')
            source = source.replace('intent(in) :: XLAT,XLONG', 'intent(in) :: XLAT\n  real, intent(inout) :: XLONG')
            flags.append('-DRESEARCH')
        fort = work / name
        fort.write_text(source)
    subprocess.run([*flags, here / 'driver.F90', fort, sigma, '-o', target], check=True, cwd=work)
    return target


## @brief Build the Release comparison driver against the CMake library target.
# @param work Temporary CMake build directory.
# @return Path to the C++ executable shared by all three modes.
def compile_cpp(work):
    subprocess.run(['cmake', '-S', here, '-B', work, '-G', 'Ninja', '-DCMAKE_BUILD_TYPE=Release',
                    '-DCMAKE_EXPORT_COMPILE_COMMANDS=ON'], check=True)
    subprocess.run(['cmake', '--build', work, '--target', 'dtm2020_compare'], check=True)
    return work / 'dtm2020_compare'


## @brief Check the number, width and finiteness of the driver output records.
# @param text Standard output from one driver invocation.
# @param count Required number of records.
# @param width Required number of fields in each record.
# @return Numeric output rows in input order.
# @throws ValueError If the shape or a numeric field is invalid.
def parse_rows(text, count, width):
    lines = text.splitlines()
    if len(lines) != count:
        raise ValueError(f'Expected {count} output rows, got {len(lines)}')
    result = []
    for i, line in enumerate(lines):
        row = list(map(float, line.split()))
        if len(row) != width or not all(map(math.isfinite, row)):
            raise ValueError(f'Invalid output at case {i}: {line}')
        result.append(row)
    return result


## @brief Run one driver with the complete input sequence for a mode.
# @param command Executable and arguments selecting the model and table.
# @param queries Pairs of group name and numeric input values.
# @param width Expected output fields per case.
# @return Parsed output rows aligned with the supplied cases.
def evaluate(command, queries, width):
    data = ''.join(' '.join(map(str, q)) + '\n' for _, q in queries)
    result = subprocess.run(command, input=data, text=True, stdout=subprocess.PIPE, timeout=60, check=True)
    try:
        return parse_rows(result.stdout, len(queries), width)
    except ValueError as exc:
        raise ValueError(f'{command[0]}: {exc}') from exc


## @brief Measure relative error without an absolute floor for trace species.
# @param actual Value produced by the implementation under test.
# @param reference Expected value used as the denominator.
# @return Absolute relative difference, zero for equality or infinity for a zero mismatch.
def relative(actual, reference):
    if actual == reference:
        return 0.0
    return abs(actual - reference) / abs(reference) if reference else math.inf


## @brief Identify the model inputs in driver and CSV order.
# @param mode Operational mode (`mcm` or `plain`) or `research`.
# @return Column names for the shared coordinates and the selected model's drivers.
def input_fields(mode):
    inputs = ['altitude_km', 'latitude_deg', 'longitude_deg', 'local_time_h', 'day_of_year']
    if mode == 'research':
        return inputs + ['f30', 'f30m'] + [f'ap60_{i}' for i in range(10)]
    return inputs + ['f107', 'f107m', 'kp_delayed_3h', 'kp_mean_24h']


## @brief Write paired outputs and summarize differences by input group and field.
# @param mode Model variant used to select columns and name the CSV.
# @param queries Group names and packed model inputs in case order.
# @param reference Fortran outputs aligned with the queries.
# @param actual C++ outputs in the same order and units.
# @param output Directory for the detailed CSV.
# @return Summary records with relative and absolute errors, failure counts and worst case IDs.
def compare(mode, queries, reference, actual, output):
    columns = fields[:-1] if mode == 'research' else fields
    inputs = input_fields(mode)
    groups = {}
    with (output / f'{mode}.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        headers = [f'{prefix}_{col}' for prefix in ('fortran', 'cpp') for col in columns]
        writer.writerow(['group', 'case_id', *inputs, *headers])
        for i, (group, q) in enumerate(queries):
            groups.setdefault(group, []).append(i)
            writer.writerow([group, i, *q, *reference[i], *actual[i]])

    for group, indices in groups.items():
        for j, col in enumerate(columns):
            errors = [relative(actual[i][j], reference[i][j]) for i in indices]
            worst = indices[errors.index(max(errors))]
            yield dict(mode=mode, group=group, metric=col, cases=len(indices),
                       median_relative=statistics.median(errors),
                       p95_relative=sorted(errors)[math.ceil(len(errors) * .95) - 1],
                       max_relative=max(errors),
                       max_absolute=max(abs(actual[i][j] - reference[i][j]) for i in indices),
                       failed_cases=sum(e > limit for e in errors), worst_case_id=worst)


## @brief Identify a build tool for the run metadata.
# @param tool Executable that accepts the `--version` option.
# @return First line of the reported version.
def version(tool):
    return subprocess.check_output([tool, '--version'], text=True).splitlines()[0]


## @brief Regenerate the offline synthetic fixture with the verified MCM executable.
# @param fort Operational Fortran executable compiled for binary64.
# @param work Temporary directory for the fixed-width coefficient table.
# @param output Report directory for the regenerated CSV.
# @throws ValueError If the table, input grid or frozen reference values disagree.
def check_synthetic(fort, work, output):
    data = repository / 'testdata'
    lines = (data / 'operational_regression_coeff.dat').read_text().splitlines()
    # The bundled table uses whitespace separators. lecdtm expects I4,9(E13.6,E9.2).
    table = work / 'synthetic.dat'
    if int(lines[1]) != len(lines) - 2:
        raise ValueError('Invalid synthetic coefficient count')
    with table.open('w') as fp:
        print(lines[0], file=fp)
        print(f'{int(lines[1]):4d}', file=fp)
        for i, line in enumerate(lines[2:], 1):
            row = list(map(float, line.split()))
            if len(row) != 19 or row[0] != i:
                raise ValueError(f'Invalid synthetic coefficient row {i}')
            pairs = zip(row[1::2], row[2::2])
            print(f'{i:4d}' + ''.join(f'{x:13.6E}{y:9.2E}' for x, y in pairs), file=fp)
    with (data / 'operational_regression_vectors.csv').open(newline='') as fp:
        header, *rows = csv.reader(fp)
    if len(rows) != 256 or any(len(row) != 19 for row in rows):
        raise ValueError('Expected 256 synthetic vectors')
    queries = [('synthetic', list(map(float, row[:9]))) for row in rows]
    results = evaluate([fort, table], queries, 11)
    with (output / 'operational_regression_vectors.csv').open('w', newline='') as fp:
        writer = csv.writer(fp, lineterminator='\n')
        writer.writerow(header)
        for row, result in zip(rows, results):
            writer.writerow([*row[:9], *result[:10]])
    for i, (row, result) in enumerate(zip(rows, results)):
        for name, frozen, actual in zip(fields, row[9:], result):
            if not relative(float(frozen), actual) <= limit:
                raise ValueError(f'Synthetic vector {i} differs from Fortran for {name}')


## @brief Verify the reference, run all modes and publish the comparison reports.
# @details Mark the run incomplete before building so a failed attempt invalidates
# any previous pass. A completed comparison records the status and per-field metrics.
# @param root Local SWAMI MCM checkout.
# @param output Destination for metadata, detailed results and the summary CSV.
# @throws ValueError If inputs, driver output or numerical agreement fail validation.
# @throws subprocess.SubprocessError If a tool or driver fails or times out.
def run(root, output):
    output.mkdir(exist_ok=True, parents=True)
    status = output / 'metadata.json'
    # A failed rebuild must never leave a previous passing result marked current.
    status.write_text(json.dumps({'passed': False, 'incomplete': True}) + '\n')
    reference = verify_reference(root)
    sources = [repository / 'CMakeLists.txt', repository / 'testdata/operational_vectors.csv',
               repository / 'testdata/operational_regression_coeff.dat',
               repository / 'testdata/operational_regression_vectors.csv']
    for sub in ['src', 'include', 'cmake', 'validation']:
        sources += [p for p in (repository / sub).rglob('*') if p.is_file() and output not in p.parents and
                    p.suffix in {'.hpp', '.cpp', '.cmake', '.txt', '.F90', '.py', '.json'}]
    metadata = {
        'reference': reference, 'relative_limit': limit, 'seed': seed,
        'python': platform.python_version(), 'platform': platform.platform(),
        'cmake': version('cmake'), 'cxx': version(os.environ.get('CXX', 'c++')),
        'fortran': version(fc), 'fortran_flags': fort_flags,
        'sha256': {str(p.relative_to(repository)): digest(p) for p in sorted(sources)},
    }
    metrics = []
    counts = {}
    with tempfile.TemporaryDirectory(dir=output) as temp:
        work = Path(temp).resolve()
        cpp = compile_cpp(work)
        metadata['cpp_commands'] = [
            entry['command'].replace(str(work), '<build>').replace(str(repository), '<source>')
            for entry in json.loads((work / 'compile_commands.json').read_text())
        ]
        for mode in ['mcm', 'plain', 'research']:
            fort = compile_fortran(mode, work, root)
            if mode == 'mcm':
                check_synthetic(fort, work, output)
            table = 'DTM_2020_F30_ap60.dat' if mode == 'research' else 'DTM_2020_F107_Kp.dat'
            coeff = root / 'data' / table
            # Only the C++ driver needs the 24 original measurements to test from_hourly.
            cpp_queries = list(cases(mode))
            n_inputs = len(input_fields(mode))
            queries = [(group, q[:n_inputs]) for group, q in cpp_queries]
            counts[mode] = len(queries)
            if not queries:
                raise ValueError(f'No cases for {mode}')
            width = 10 if mode == 'research' else 11
            oracle = evaluate([fort, coeff], queries, width)
            result = evaluate([cpp, mode, coeff], cpp_queries, width)
            rows = list(compare(mode, queries, oracle, result, output))
            metrics.extend(rows)
            density = max(row['max_relative'] for row in rows if row['metric'] == 'density_g_cm3')
            print(f'{mode}: {len(queries)} cases, max relative density difference {density:.6g}')
    with (output / 'summary.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=metrics[0].keys())
        writer.writeheader()
        writer.writerows(metrics)
    failed = [row for row in metrics if row['failed_cases']]
    metadata.update(counts=counts, passed=not failed)
    status.write_text(json.dumps(metadata, indent=2) + '\n')
    if failed:
        for row in failed:
            print(f"{row['mode']} {row['group']} {row['metric']}: {row['failed_cases']} failures, "
                  f"worst case {row['worst_case_id']} ({row['max_relative']:.6g})", file=sys.stderr)
        raise ValueError(f'{len(failed)} metric groups exceeded {limit:g}')
    print(f"Passed {sum(counts.values())} cases, full results in {output}")


if __name__ == '__main__':
    ## @brief Command-line parser for the required reference checkout and report directory.
    parser = argparse.ArgumentParser(description=__doc__)
    # Doxygen treats keyword arguments in these calls as module-level variables.
    ## @cond
    parser.add_argument('--mcm', type=Path, required=True, help='Local SWAMI MCM source tree')
    parser.add_argument('--output', type=Path, default=repository / 'build/validation/parity')
    ## @endcond
    ## @brief User-selected paths for the comparison.
    args = parser.parse_args()
    try:
        run(args.mcm.resolve(), args.output.resolve())
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        sys.exit(f'Validation failed: {exc}')
