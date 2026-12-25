## @file test_parity.py
# @brief Test case generation, fixture checks and reporting without the external reference.
# @author Watson
"""Offline contract checks for the optional Fortran validation harness."""

## @namespace test_parity
# @brief Offline regression tests for the Fortran comparison tools.

import collections
import csv
import json
import math
import tempfile
import unittest
from pathlib import Path

if __package__:
    from . import check_vectors, parity
else:
    import check_vectors
    import parity


## @brief Offline tests for reproducibility and the numerical pass criteria.
class ParityTests(unittest.TestCase):
    ## @brief Accept harmless formatting changes and reject invalid or mismatched fixture rows.
    def test_operational_fixture(self):
        reference = parity.repository / 'testdata/operational_vectors.csv'
        with reference.open(newline='') as stream:
            rows = list(csv.reader(stream))
        with tempfile.TemporaryDirectory() as tmp:
            generated = Path(tmp) / 'vectors.csv'

            ## @brief Round-trip candidate records through a temporary CSV and compare them.
            # @param records Header and data rows for the candidate fixture.
            def compare(records):
                with generated.open('w', newline='') as stream:
                    csv.writer(stream).writerows(records)
                check_vectors.check(reference, generated)

            rows[1][0] = '130'
            rows[1][9] = float(rows[1][9]) * (1 + parity.limit / 2)
            compare(rows)
            with self.assertRaisesRegex(ValueError, 'expected 36 records'):
                compare(rows[:-1])
            for i, j, value in [(0, 1, 'wrong'), (1, 0, 130.00001), (1, 9, 'nan'),
                                (1, 9, 'inf'), (1, 9, 0), (1, -1, 1e-30)]:
                modified = [row.copy() for row in rows]
                modified[i][j] = value
                with self.subTest(row=i, column=j, value=value), self.assertRaises(ValueError):
                    compare(modified)

    ## @brief Verify the deterministic mode counts, altitude boundaries and driver widths.
    def test_case_coverage(self):
        for mode, count in [('mcm', 3870), ('plain', 1334), ('research', 7560)]:
            with self.subTest(mode=mode):
                rows = list(parity.cases(mode))
                self.assertEqual(len(rows), count)
                self.assertEqual(rows, list(parity.cases(mode)))
                groups = collections.Counter(group for group, _ in rows)
                self.assertEqual(groups['upper_atmosphere'], 256)
                self.assertEqual(groups['boundaries'], 78)
                self.assertEqual(groups['hourly_profile'], 1000 if mode == 'research' else 0)
                heights = {q[0] for _, q in rows}
                self.assertTrue({120.001, 149.999, 150, 150.001, 1500} <= heights)
                for group, q in rows:
                    extra = 24 if group == 'hourly_profile' else 0
                    self.assertEqual(len(q), len(parity.input_fields(mode)) + extra)
                    self.assertTrue(all(map(math.isfinite, q)))

    ## @brief Reject missing or extra records, short rows and nonfinite outputs.
    def test_output_shape_and_finiteness(self):
        self.assertEqual(parity.parse_rows('1 2\n3 4\n', 2, 2), [[1, 2], [3, 4]])
        for text in ('1 2', '1 2\n3 4\n5 6', '1 2\n3', '1 2\n3 inf', '1 2\n3 NaN'):
            with self.subTest(text=text), self.assertRaises(ValueError):
                parity.parse_rows(text, 2, 2)

    ## @brief Require exact agreement at zero even when a density is extremely small.
    def test_zero_reference_is_exact(self):
        self.assertEqual(parity.relative(0, 0), 0)
        self.assertEqual(parity.relative(1e-39, 0), math.inf)
        self.assertEqual(parity.relative(0, 1e-39), 1)
        self.assertEqual(parity.relative(3, 2), .5)

    ## @brief Check failure counts, worst case IDs and the 95th percentile for every field.
    def test_each_metric_is_checked(self):
        queries = list(parity.cases('mcm'))[:2]
        reference = [[1.] * 11, [1.] * 11]
        actual = [[1. + parity.limit / 2] * 11, [1. + 2 * parity.limit] * 11]
        with tempfile.TemporaryDirectory() as tmp:
            rows = list(parity.compare('mcm', queries, reference, actual, Path(tmp)))
        self.assertEqual([row['metric'] for row in rows], parity.fields)
        for row in rows:
            self.assertEqual(row['failed_cases'], 1)
            self.assertEqual(row['worst_case_id'], 1)
            self.assertAlmostEqual(row['max_relative'], parity.limit * 2)
            self.assertEqual(row['p95_relative'], row['max_relative'])

    ## @brief Ensure a changed reference digest invalidates an earlier passing report.
    def test_mismatched_file_invalidates_previous_report(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            report = root / 'metadata.json'
            report.write_text('{"passed":true}')
            (root / 'data').mkdir()
            (root / 'data/DTM_2020_F107_Kp.dat').write_text('wrong table')
            with self.assertRaisesRegex(ValueError, 'SHA-256'):
                parity.run(root, root)
            self.assertFalse(json.loads(report.read_text())['passed'])


if __name__ == '__main__':
    unittest.main()
