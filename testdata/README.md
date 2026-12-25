# Test fixtures

| File | Purpose |
|---|---|
| `operational_regression_coeff.dat` | Synthetic coefficients with a molecular nitrogen harmonic sensitive to the MCM transition |
| `operational_regression_vectors.csv` | 256 double-precision MCM Fortran outputs for the synthetic table |
| `research_synthetic_coeff.dat` | Synthetic hydrogen response used to isolate cumulative activity damping |
| `operational_vectors.csv` | 36 double-precision operational vectors from MCM. Requires the matching external F10.7/Kp table to evaluate. |

The first nine CSV fields specify altitude, latitude, longitude, local hour, day of year, daily and mean flux and both Kp inputs. The remaining ten fields are the two temperatures, total density, relative mass and six species mass densities in legacy order. See the header rows for exact names, [model notes](../docs/model_notes.md) for units and [numerical conventions](../docs/numerical_fidelity.md) for tolerances.

Keep authorized model tables outside version control. The two reference tests accept an explicit path as their first argument, followed in precedence by the CMake file option and the default table name here. A missing explicit file is an error. [Fortran regeneration](../docs/validation.md) writes to the build tree by default.
