#!/usr/bin/env bash
## @file generate_operational_vectors_fortran.sh
# @brief Generate and validate operational CSV vectors with the supplied MCM Fortran source.
# @author Watson

set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
REF_FORTRAN_ROOT="${REF_FORTRAN_ROOT:-}"
REF_OPERATIONAL_F90="${REF_OPERATIONAL_F90:-}"
REF_COEFF_FILE="${REF_COEFF_FILE:-}"
if (( $# > 1 )); then
  echo "usage: $0 [output.csv]" >&2
  exit 2
fi
OUT_CSV="${1:-$ROOT/build/validation/operational_vectors.csv}"

if [[ -n "${REF_FORTRAN_ROOT}" ]]; then
  if [[ -z "${REF_OPERATIONAL_F90}" ]]; then
    REF_OPERATIONAL_F90="${REF_FORTRAN_ROOT}/src/libswamif/dtm2020_F107_Kp-subr_MCM.f90"
  fi
  if [[ -z "${REF_COEFF_FILE}" ]]; then
    REF_COEFF_FILE="${REF_FORTRAN_ROOT}/data/DTM_2020_F107_Kp.dat"
  fi
fi

if [[ -z "${REF_OPERATIONAL_F90}" || -z "${REF_COEFF_FILE}" ]]; then
  echo "error: set REF_FORTRAN_ROOT or both REF_OPERATIONAL_F90 and REF_COEFF_FILE"
  echo "example: REF_FORTRAN_ROOT=/path/to/reference_fortran tools/generate_operational_vectors_fortran.sh"
  exit 1
fi

if [[ ! -f "$REF_OPERATIONAL_F90" || ! -f "$REF_COEFF_FILE" || -d "$OUT_CSV" ]]; then
  echo "error: expected a reference source, a coefficient file and an output filename" >&2
  exit 1
fi

# Publish only a complete output. Leave tracked vectors untouched by default.
mkdir -p "$(dirname "$OUT_CSV")"
work="$(mktemp -d "$(dirname "$OUT_CSV")/dtm2020-vecgen.XXXXXX")"
trap 'rm -f "$work/driver.f90" "$work/vecgen" "$work/vectors.csv" && rmdir "$work"' EXIT
cat > "$work/driver.f90" <<'F90'
!> @file driver.f90
!! @brief Emit operational reference rows from the local dtm3 implementation.
!! @author Watson

!> @brief Evaluate the fixed grid and write the nine input and ten result columns.
!! @return Zero on success or a nonzero process status for an invalid table or output.
program vecgen
  use, intrinsic :: ieee_arithmetic, only: ieee_is_finite
  implicit none
  integer :: i, j, k, ios, count, idx
  character(len=4096) :: coeff_path, output_path
  real :: day, alti, hl, alat, xlon, tz, tinf, ro, wmm
  real, dimension(2) :: f, fbar
  real, dimension(4) :: akp
  real, dimension(6) :: d
  real, dimension(4) :: altitudes
  real, dimension(3) :: latitudes
  real, dimension(3) :: ltimes
  real, dimension(3) :: days
  real :: pi

  external :: dtm3, lecdtm

  pi = acos(-1.0)
  altitudes = (/130.0, 200.0, 400.0, 800.0/)
  latitudes = (/-45.0, 0.0, 45.0/)
  ltimes = (/2.0, 12.0, 20.0/)
  days = (/30.0, 180.0, 330.0/)

  f = (/130.0, 0.0/)
  fbar = (/125.0, 0.0/)
  akp = (/2.0, 0.0, 3.0, 0.0/)

  call get_command_argument(1, coeff_path, status=ios)
  if (ios /= 0) error stop "invalid coefficient path"
  call get_command_argument(2, output_path, status=ios)
  if (ios /= 0) error stop "invalid output path"
  open(unit=42, file=trim(coeff_path), status='old', action='read')
  ! MCM's lecdtm silently accepts premature EOF. Check the declared records first.
  read(42, '(/,i4)') count
  if (count < 1 .or. count > 96) error stop "invalid coefficient count"
  do i = 1, count
    read(42, '(i4)') idx
    if (idx /= i) error stop "out-of-order coefficient row"
  end do
  rewind(42)
  call lecdtm(42)
  close(42)

  open(unit=43, file=trim(output_path), status='new', action='write')
  write(43,'(A)') 'altitude_km,latitude_deg,longitude_deg,local_time_h,day_of_year,f107,f107m,kp_delayed_3h,kp_mean_24h,temperature_k,exospheric_temp_k,density_g_cm3,mean_mol_mass_g,d_h_g_cm3,d_he_g_cm3,d_o_g_cm3,d_n2_g_cm3,d_o2_g_cm3,d_n_g_cm3'

  do i = 1, size(altitudes)
    alti = altitudes(i)
    do j = 1, size(latitudes)
      alat = latitudes(j) * pi / 180.0
      xlon = modulo(30.0 * real(j), 360.0) * pi / 180.0
      do k = 1, size(ltimes)
        hl = ltimes(k) * pi / 12.0
        day = days(k)
        call dtm3(day, f, fbar, akp, alti, hl, alat, xlon, tz, tinf, ro, d, wmm)
        if (.not. all(ieee_is_finite([tz, tinf, ro, wmm, d]))) error stop "nonfinite result"
        if (min(tz, tinf, ro, wmm) <= 0 .or. any(d < 0)) error stop "invalid result"
        write(43,'(*(g0,:,","))') &
          alti, latitudes(j), modulo(30.0 * real(j), 360.0), ltimes(k), day, f(1), fbar(1), akp(1), akp(3), &
          tz, tinf, ro, wmm, d(1), d(2), d(3), d(4), d(5), d(6)
      end do
    end do
  end do

  close(43)
end program vecgen
F90

"${FC:-gfortran}" -std=legacy -fdefault-real-8 -fdefault-double-8 -O0 -ffp-contract=off -fcheck=bounds -ffree-line-length-none \
  "$work/driver.f90" "$REF_OPERATIONAL_F90" -o "$work/vecgen"
"$work/vecgen" "$REF_COEFF_FILE" "$work/vectors.csv"
if [[ "$(wc -l < "$work/vectors.csv")" -ne 37 ]]; then
  echo "error: expected a header and 36 operational vectors" >&2
  exit 1
fi
mv "$work/vectors.csv" "$OUT_CSV"
echo "Wrote $OUT_CSV"
