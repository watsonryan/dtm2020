## @file check_vectors.py
# @brief Compare a regenerated operational fixture with its tracked reference.
# @author Watson
"""Check an independently regenerated operational fixture across compilers."""

## @namespace check_vectors
# @brief Validation of regenerated operational CSV fixtures.

import argparse
import csv
import math
import sys
from pathlib import Path

if __package__:
    from . import parity
else:
    import parity


## @brief Operational input columns requiring exact numeric equality.
inputs = parity.input_fields('mcm')
## @brief Expected CSV schema with ten model outputs and no uncertainty column.
header = inputs + parity.fields[:-1]


## @brief Read the 36 operational cases after validating the CSV structure.
# @param path Tracked or regenerated operational fixture.
# @return Input and output values as finite numbers in file order.
# @throws ValueError If the header, row count, field count or a value is invalid.
def read_vectors(path):
    with path.open(newline='') as stream:
        reader = csv.reader(stream, strict=True)
        if next(reader, None) != header:
            raise ValueError(f'{path}: invalid operational header')
        rows = []
        for line, row in enumerate(reader, start=2):
            values = list(map(float, row))
            if len(values) != len(header) or not all(map(math.isfinite, values)):
                raise ValueError(f'{path}:{line}: expected {len(header)} finite fields')
            rows.append(values)
        if len(rows) != 36:
            raise ValueError(f'{path}: expected 36 records, got {len(rows)}')
        return rows


## @brief Check identical inputs and enforce the parity tolerance on every output.
# @param reference Tracked fixture defining the expected order and values.
# @param generated Candidate CSV produced by the Fortran generator.
# @throws ValueError If either fixture is invalid or a field fails comparison.
def check(reference, generated):
    expected = read_vectors(reference)
    actual = read_vectors(generated)
    for line, (ref, result) in enumerate(zip(expected, actual), start=2):
        for i, (name, x, y) in enumerate(zip(header, ref, result)):
            if i < len(inputs):
                mismatch = x != y
            else:
                mismatch = parity.relative(y, x) > parity.limit
            if mismatch:
                raise ValueError(f'{generated}:{line}: {name} expected {x}, got {y}')


if __name__ == '__main__':
    ## @brief Command-line parser for the two operational fixture paths.
    parser = argparse.ArgumentParser(description=__doc__)
    # Doxygen treats keyword arguments in these calls as module-level variables.
    ## @cond
    parser.add_argument('reference', type=Path)
    parser.add_argument('generated', type=Path)
    ## @endcond
    ## @brief Reference and generated paths in comparison order.
    args = parser.parse_args()
    try:
        check(args.reference, args.generated)
    except (csv.Error, OSError, ValueError) as exc:
        sys.exit(f'Fixture validation failed: {exc}')
    print(f'Passed 36 operational vectors with relative output tolerance {parity.limit:g}')
