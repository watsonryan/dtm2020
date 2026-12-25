/**
 * @file sample.cpp
 * @brief Demonstrate checked loading and operational evaluation at 400 km.
 * @author Watson
 */
#include <dtm2020/dtm2020.hpp>
#include <iostream>

/// @brief Print mass density in kg/m³ and temperature in kelvin for a fixed query.
/// @param argc Argument count including the program name.
/// @param argv Program name followed by the operational coefficient path.
/// @return Zero on success, 1 for invalid usage, 2 for load failure or 3 for evaluation failure.
int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "Usage: dtm2020_sample DTM_2020_F107_Kp.dat\n";
    return 1;
  }
  auto model = dtm2020::OperationalModel::load(argv[1]);
  if (!model) {
    std::cerr << dtm2020::FormatError(model.error()) << '\n';
    return 2;
  }
  const dtm2020::OperationalQuery query{.altitude_km = 400,
                                        .latitude_deg = 45,
                                        .longitude_deg = -75,
                                        .local_solar_time_hours = 12,
                                        .day_of_year = 100,
                                        .f107_previous_day = 120,
                                        .f107_average = 115,
                                        .kp_delayed_3h = 3,
                                        .kp_mean_24h = 2};
  const auto sample = model->evaluate(query);
  if (!sample) {
    std::cerr << dtm2020::FormatError(sample.error()) << '\n';
    return 3;
  }
  std::cout << sample->mass_density_kg_m3() << " kg/m^3 at " << sample->temperature_k() << " K\n";
}
