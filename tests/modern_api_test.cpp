/**
 * @file modern_api_test.cpp
 * @brief Verify checked models, SI accessors, batches and reusable vertical profiles.
 * @author Watson
 */
#include "dtm2020/dtm2020.hpp"
#include "dtm2020/dtm2020_operational.hpp"
#ifdef DTM2020_ENABLE_RESEARCH
#include "dtm2020/dtm2020_research.hpp"
#endif

#include <array>
#include <atomic>
#include <cfenv>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <limits>
#include <source_location>
#include <thread>
#include <utility>
#include <vector>

/// @brief Compare checked and legacy results, batch boundaries and shared profiles.
namespace {
using namespace dtm2020;
/// @brief Synthetic operational coefficient table used by offline tests.
const auto table =
    std::filesystem::path(DTM2020_SOURCE_DIR) / "testdata/operational_regression_coeff.dat";
/// @brief A 130 km sample inside the optional MCM transition layer.
constexpr OperationalQuery point{130, 40, -75, 12, 100, 120, 115, 3, 2};

/// @brief Report the failing call site and exit even in optimized builds.
/// @param ok Condition that must hold.
/// @param location Source location of the assertion, captured by default.
void Check(bool ok, std::source_location location = std::source_location::current()) {
  if (!ok) {
    std::cerr << "check failed at " << location.file_name() << ':' << location.line() << '\n';
    std::exit(EXIT_FAILURE);
  }
}

/// @brief Flatten model outputs for exact comparisons across evaluation paths.
/// @param v Legacy output record.
/// @return Two temperatures, total density, relative mass and six species densities.
auto Fields(const Outputs& v) {
  return std::array{v.temperature_k, v.exospheric_temp_k, v.density_g_cm3, v.mean_mol_mass_g,
                    v.d_h_g_cm3,     v.d_he_g_cm3,        v.d_o_g_cm3,     v.d_n2_g_cm3,
                    v.d_o2_g_cm3,    v.d_n_g_cm3};
}

/// @brief Check the density derivative against the closed-form vertical law of both fixtures.
/// @tparam Model Operational or research evaluator.
/// @tparam Query Corresponding model input type.
/// @param model A model loaded from its bundled synthetic table.
/// @param q Fixed location and activity, with height varied by this check.
template <class Model, class Query> void CheckGradient(const Model& model, const Query& q) {
  // Both fixtures have T∞ = 1000 K, T120 = 500 K and T'120 = 100 K/km.
  // Above the N2 transition the boundary abundances are independent of altitude.
  constexpr double radius = 6356.77;
  constexpr double sigma = 100. / (1000. - 500.);
  constexpr double ratio = radius / (radius + 120.);
  constexpr double gamma = 980.665 * ratio * ratio / (sigma * 831.4 * 1000.);
  constexpr std::array masses{1, 4, 16, 28, 32, 14};
  constexpr std::array diffusion{-0.4, -0.38, 0., 0., 0., 0.};
  const auto profile = model.prepare_profile(q);
  Check(profile.has_value());
  for (double z : {160., 400., 800.}) {
    const auto center = profile->evaluate(z);
    Check(center.has_value());
    const double scale = (radius + 120.) / (radius + z);
    const double t = 1000. - 500. * std::exp(-sigma * (z - 120.) * scale);
    const auto values = Fields(center->legacy());
    double expected = 0.;
    for (std::size_t i = 0; i < masses.size(); ++i) {
      const double g = gamma * masses[i];
      // Differentiate each species' logarithmic density, then sum the mass derivatives.
      expected -=
          values[4 + i] * sigma * scale * scale * (g + (1. + diffusion[i] + g) * (1000. - t) / t);
    }
    const auto density = [&](double altitude) {
      auto query = q;
      query.altitude_km = altitude;
      const auto sample = model.evaluate(query);
      const auto cached = profile->evaluate(altitude);
      Check(sample && cached && Fields(sample->legacy()) == Fields(cached->legacy()));
      return sample->legacy().density_g_cm3;
    };
    const auto slope = [&](double h) { return (density(z + h) - density(z - h)) / (2. * h); };
    for (double step : {0.064, 0.016}) {
      const double estimate = (4. * slope(step / 2.) - slope(step)) / 3.;
      Check(std::abs(estimate / expected - 1.) < 2e-9);
    }
  }
}

/// @brief Check SI conversions, batch failure indices, concurrent reads and move semantics.
/// @tparam Model Checked operational or research model.
/// @tparam Query Query type paired with the model.
/// @param model Model copy to exercise and move from.
/// @param q Valid starting query for scalar, batch and profile comparisons.
template <class Model, class Query> void Exercise(Model model, Query q) {
  CheckGradient(model, q);
  Check(!model.evaluate({}));
  Check(!model.prepare_profile({}));
  auto one = model.evaluate(q);
  Check(one.has_value());
  const auto raw = one->legacy();
  Check(one->temperature_k() == raw.temperature_k);
  Check(one->exospheric_temperature_k() == raw.exospheric_temp_k);
  Check(one->mean_particle_mass_kg() == raw.mean_mol_mass_g * 1.6606e-27);
  Check(one->mass_density_kg_m3() == raw.density_g_cm3 * 1000);
  Check(!one->partial_density_kg_m3(static_cast<Species>(99)));
  double total = 0;
  for (int i = 0; i < 6; ++i) {
    auto value = one->partial_density_kg_m3(static_cast<Species>(i));
    Check(value && *value == Fields(raw)[i + 4] * 1000 && *value >= 0);
    total += *value;
  }
  Check(std::abs(total / one->mass_density_kg_m3() - 1) < 2e-15);
  auto wrapped = q;
  wrapped.longitude_deg += 360;
  wrapped.local_solar_time_hours -= 24;
  const auto cycle = model.evaluate(wrapped);
  Check(cycle && Fields(cycle->legacy()) == Fields(raw));
  for (double latitude : {-90., -78.4828, 78.5, 90.}) {
    auto polar = q;
    polar.latitude_deg = latitude;
    polar.longitude_deg = latitude < 0 ? 110.987 : 291.;
    std::feclearexcept(FE_ALL_EXCEPT);
    Check(model.evaluate(polar).has_value());
    Check(std::fetestexcept(FE_INVALID | FE_DIVBYZERO) == 0);
  }

  std::array queries{q, q, q};
  queries[1].altitude_km = 120;
  std::array<Sample, 4> results{};
  Check(model.evaluate_batch({}, {}).has_value());
  const auto short_result = model.evaluate_batch(queries, std::span(results).first(2));
  Check(!short_result && short_result.error().index == 0 && results[0].temperature_k() == 0);
  const auto failed = model.evaluate_batch(queries, results);
  Check(!failed && failed.error().index == 1 &&
        failed.error().error.code == ErrorCode::kInvalidInput);
  Check(Fields(results[0].legacy()) == Fields(raw));
  Check(results[1].temperature_k() == 0 && results[2].temperature_k() == 0);
  queries[1].altitude_km = 510;
  Check(model.evaluate_batch(queries, results).has_value());
  Check(results.back().temperature_k() == 0);
  for (std::size_t i = 0; i < queries.size(); ++i) {
    const auto scalar = model.evaluate(queries[i]);
    Check(scalar && Fields(results[i].legacy()) == Fields(scalar->legacy()));
  }

  const auto profile = model.prepare_profile(q);
  Check(profile.has_value());
  for (double altitude :
       {120., -1., std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(), std::numeric_limits<double>::max()})
    Check(!profile->evaluate(altitude));
  constexpr std::array heights{120.001, 130., 149.999, 150., 150.001, 200., 400., 800., 1500.};
  std::array<Sample, heights.size()> expected{};
  for (std::size_t i = 0; i < heights.size(); ++i) {
    auto query = q;
    query.altitude_km = heights[i];
    auto scalar = model.evaluate(query);
    Check(scalar.has_value());
    expected[i] = *scalar;
  }

  std::atomic<bool> ok{true};
  std::vector<std::thread> workers;
  for (unsigned thread = 0; thread < 4; ++thread) {
    workers.emplace_back([&, thread] {
      for (unsigned j = 0; j < 400; ++j) {
        const auto i = (j + thread) % heights.size();
        auto query = q;
        query.altitude_km = heights[i];
        const auto scalar = model.evaluate(query);
        const auto cached = profile->evaluate(heights[i]);
        if (!cached || !scalar || Fields(cached->legacy()) != Fields(expected[i].legacy()) ||
            Fields(scalar->legacy()) != Fields(expected[i].legacy()))
          ok = false;
      }
    });
  }
  for (auto& thread : workers)
    thread.join();
  Check(ok);
  auto copy = std::move(model);
  Check(!model.evaluate(q) && !model.prepare_profile(q) && copy.evaluate(q));
  auto moved = *profile;
  auto kept = std::move(moved);
  Check(!moved.evaluate(250) && kept.evaluate(250));
}

/// @brief Test diagnostics, uncertainty and profile lifetime with both transition settings.
void Operational() {
  const auto diagnostic =
      FormatError(MakeError(ErrorCode::kInvalidInput, "line\n2", "file\r\"x\""));
  Check(diagnostic == R"(code=invalid_input message="line\n2" detail="file\r\"x\"")");
  const auto missing = OperationalModel::load(table / "missing");
  Check(!missing && missing.error().code == ErrorCode::kFileOpenFailed);
  auto model = OperationalModel::load(table);
  auto plain = OperationalModel::load(table, {.emulate_mcm_transition = false});
  Check(model && plain);
  Exercise(*model, point);
  Exercise(*plain, point);
  auto q = point;
  auto sigma = model->density_uncertainty_percent(q);
  Check(sigma && *sigma > 0);
  q = {200, 8, 0, 15, 365, 220, 220, 0, 0};
  sigma = model->density_uncertainty_percent(q);
  Check(!sigma && sigma.error().code == ErrorCode::kNumericalFailure);
  q.kp_mean_24h = -1;
  auto invalid_sigma = model->density_uncertainty_percent(q);
  Check(!invalid_sigma &&
        invalid_sigma.error().location == "OperationalModel::density_uncertainty_percent");
  Check(!model->density_uncertainty_percent(q) && !model->evaluate(q));
  q = point;
  q.f107_previous_day = 1e-100;
  Check(!model->evaluate(q));
  q.f107_previous_day = 0;
  Check(!model->evaluate(q));

  // A profile prepared above 150 km retains the lower transition after destruction of its model.
  q = point;
  q.altitude_km = 500;
  auto profile = model->prepare_profile(q);
  Check(profile.has_value());
  auto before = model->evaluate(point);
  auto alternate = plain->evaluate(point);
  Check(before && alternate && before->mass_density_kg_m3() != alternate->mass_density_kg_m3());
  model = std::unexpected(Error{});
  auto after = profile->evaluate(point.altitude_km);
  Check(after && Fields(after->legacy()) == Fields(before->legacy()));
}

#ifdef DTM2020_ENABLE_RESEARCH
/// @brief Verify ap60 ordering, bounds and independent histories on a shared model.
void Research() {
  std::array<double, 24> hourly{};
  for (std::size_t i = 0; i < hourly.size(); ++i)
    hourly[i] = static_cast<double>(i * i);
  auto packed = Ap60History::from_hourly(hourly);
  Check(packed &&
        packed->as_array() == std::array<double, 10>{16, 0, 1, 4, 9, 4324. / 24., 110. / 3.,
                                                     302. / 3., 677. / 3., 1202. / 3.});
  hourly.fill(657);
  const auto maximum = Ap60History::from_hourly(hourly);
  Check(maximum && maximum->average_24h == 657);
  for (double bad : {658., -1., std::numeric_limits<double>::quiet_NaN()}) {
    hourly.back() = bad;
    Check(!Ap60History::from_hourly(hourly));
  }
  constexpr Ap60History history{.four_hours_ago = 3,
                                .current = 4,
                                .one_hour_ago = 5,
                                .two_hours_ago = 6,
                                .three_hours_ago = 7,
                                .average_24h = 8,
                                .average_5_to_7h = 9,
                                .average_9_to_11h = 10,
                                .average_14_to_16h = 11,
                                .average_19_to_21h = 12};
  static_assert(history.as_array() == std::array<double, 10>{3, 4, 5, 6, 7, 8, 9, 10, 11, 12});
  auto model = ResearchModel::load(table.parent_path() / "research_synthetic_coeff.dat");
  Check(model.has_value());
  ResearchQuery query{400, -32, 30, 12, 180, 140, 100, history};
  auto underflow = query;
  underflow.f30_average = 1e-100;
  Check(!model->evaluate(underflow));
  Exercise(*model, query);
  const auto quiet = query;
  query.ap60 = {400, 480, 600, 610, 481, 390, 412, 388, 300, 294};
  Exercise(*model, query);

  // Exercise different activity histories against the same model at the same time.
  const auto check_histories = [&](std::array<ResearchQuery, 2> inputs) {
    std::array<Sample, 2> baseline{};
    Check(model->evaluate_batch(inputs, baseline).has_value());
    Check(Fields(baseline[0].legacy()) != Fields(baseline[1].legacy()));
    std::array<Sample, 2> outputs{};
    for (int i = 0; i < 256; ++i) {
      Check(model->evaluate_batch(inputs, outputs).has_value());
      for (std::size_t j = 0; j < outputs.size(); ++j)
        Check(Fields(outputs[j].legacy()) == Fields(baseline[j].legacy()));
    }
  };
  std::thread worker(check_histories, std::array{quiet, query});
  check_histories(std::array{query, quiet});
  worker.join();
  query.ap60.average_19_to_21h = 657.01;
  Check(!model->evaluate(query));
  query.ap60 = {};
  Check(!model->evaluate(query));
}
#endif
} // namespace

/// @brief Run the checked API tests for every enabled model.
/// @return Zero after all checks pass. A failed check terminates the test immediately.
int main() {
  Operational();
#ifdef DTM2020_ENABLE_RESEARCH
  Research();
#endif
}
