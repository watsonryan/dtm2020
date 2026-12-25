!> @file driver.F90
!! @brief Run the single-precision MCM or standalone DTM2020 reference routines.
!! @author Watson

!> @brief Evaluate one input record per line using the table in the first command argument.
!! @details Read altitude in km, latitude and longitude in degrees, local solar hours,
!! day of year, daily and mean solar flux, then either two Kp values or ten ap60 values.
!! Defining RESEARCH selects dtm5 with ap60. Otherwise dtm3 uses Kp and also reports
!! the uncertainty in percent. Both modes write temperatures in K, density in g/cm^3,
!! mean molecular mass and six partial densities in g/cm^3 to standard output.
!! @return Zero at end of input or a nonzero process status on a read or argument error.
program compare
  implicit none
  !> @brief Path to the coefficient file for the selected reference model.
  character(len=4096) :: path
  !> @brief Time and location, atmospheric outputs, species densities and solar flux pairs.
  real :: day, alt, lt, lat, lon, tz, tinf, ro, wmm, d(6), f(2), fbar(2)
  !> @brief Angular constants shared with the reference routines and operational uncertainty.
  real :: pi, deupi, cdr, sard, sigma
  !> @brief Research history and operational Kp vector with populated slots one and three.
  real :: ap60(10), akp(4)
  !> @brief Command argument and input status, negative at end of input.
  integer :: ios
  !> @brief Angular constants in the order required by the reference common block.
  common /cons/ pi, deupi, cdr, sard
  pi = acos(-1.)
  deupi = 2.*pi
  cdr = pi/180.
  sard = 0.
  call get_command_argument(1, path, status=ios)
  if (ios /= 0) error stop "invalid coefficient path"
  open(10,file=trim(path),status="old")
  call lecdtm(10)
  close(10)
  f = 0.
  fbar = 0.
  akp = 0.
  do
#ifdef RESEARCH
    read(*,*,iostat=ios) alt,lat,lon,lt,day,f(1),fbar(1),ap60
#else
    read(*,*,iostat=ios) alt,lat,lon,lt,day,f(1),fbar(1),akp(1),akp(3)
#endif
    if (ios < 0) exit
    if (ios > 0) error stop 'invalid inputs'
#ifdef RESEARCH
    call dtm5(day,f,fbar,ap60,alt,lt*pi/12.,lat*pi/180.,lon*pi/180.,tz,tinf,ro,d,wmm)
    write(*,'(*(es26.17e3,1x))') tz,tinf,ro,wmm,d
#else
    call dtm3(day,f,fbar,akp,alt,lt*pi/12.,lat*pi/180.,lon*pi/180.,tz,tinf,ro,d,wmm)
    call sigma_function(lat,lt,day,alt,fbar(1),akp(1),sigma)
    write(*,'(*(es26.17e3,1x))') tz,tinf,ro,wmm,d,sigma
#endif
  end do
end program compare
