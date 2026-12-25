/**
 * @file model.cpp
 * @brief C++23 query conversion, checked evaluation, batching and profile preparation.
 * @author Watson
 */
#include "dtm2020/model.hpp"

#include "dtm2020/dtm2020_operational.hpp"
#ifdef DTM2020_ENABLE_RESEARCH
#include "dtm2020/dtm2020_research.hpp"
#endif
#include "profile.hpp"

#include <cmath>
#include <numeric>
#include <utility>

namespace dtm2020 {
/** @brief Internal adapters between the checked C++23 and legacy model interfaces. */
namespace {

/**
 * @brief Map named operational drivers into the legacy dtm3 input layout.
 * @param q Position, local solar time, day of year, F10.7 and Kp drivers.
 * @return Operational inputs with the original units and time offsets preserved.
 */
OperationalInputs ToInputs(const OperationalQuery& q) {
  return {.altitude_km = q.altitude_km,
          .latitude_deg = q.latitude_deg,
          .longitude_deg = q.longitude_deg,
          .local_time_h = q.local_solar_time_hours,
          .day_of_year = q.day_of_year,
          .f107 = q.f107_previous_day,
          .f107m = q.f107_average,
          .kp_delayed_3h = q.kp_delayed_3h,
          .kp_mean_24h = q.kp_mean_24h};
}

#ifdef DTM2020_ENABLE_RESEARCH
/**
 * @brief Map a research query into the legacy dtm5 input layout.
 * @param q Position, local solar time, day of year, rescaled F30 and named ap60 history.
 * @return Research inputs with the ten ap60 entries in dtm5 order.
 */
ResearchInputs ToInputs(const ResearchQuery& q) {
  return {.altitude_km = q.altitude_km,
          .latitude_deg = q.latitude_deg,
          .longitude_deg = q.longitude_deg,
          .local_time_h = q.local_solar_time_hours,
          .day_of_year = q.day_of_year,
          .f30 = q.f30_previous_day,
          .f30m = q.f30_average,
          .ap60 = q.ap60.as_array()};
}
#endif

/**
 * @brief Report an attempt to use a model after ownership has moved.
 * @return An invalid-input error suitable for any checked model operation.
 */
std::unexpected<Error> EmptyModel() {
  return std::unexpected(MakeError(ErrorCode::kInvalidInput, "cannot use a moved-from model"));
}

/**
 * @brief Dispatch one checked query and expose the result through the SI sample interface.
 * @tparam Model Legacy operational or research evaluator.
 * @tparam Query Matching public query type.
 * @param model Shared evaluator, empty after a move.
 * @param query Position and weather drivers for one point.
 * @return A sample, a moved-from model error or the original evaluator diagnostic.
 */
template <class Model, class Query>
std::expected<Sample, Error> Evaluate(const std::shared_ptr<const Model>& model,
                                      const Query& query) {
  if (!model)
    return EmptyModel();
  auto result = model->Evaluate(ToInputs(query));
  if (!result)
    return std::unexpected(std::move(result.error()));
  return Sample(result.value());
}

/**
 * @brief Evaluate queries in order and stop before writing the first failed sample.
 * @tparam Model Checked operational or research model.
 * @tparam Query Matching public query type.
 * @param model Model shared by all queries.
 * @param queries Input sequence in caller order.
 * @param[out] output Caller storage. A short buffer is left untouched.
 * @return Success or the number of samples written and the error that stopped evaluation.
 */
template <class Model, class Query>
std::expected<void, BatchError> EvaluateBatch(const Model& model, std::span<const Query> queries,
                                              std::span<Sample> output) {
  if (output.size() < queries.size()) {
    return std::unexpected(
        BatchError{0, MakeError(ErrorCode::kInvalidInput, "output span too short")});
  }
  for (std::size_t i = 0; i < queries.size(); ++i) {
    auto result = model.evaluate(queries[i]);
    if (!result)
      return std::unexpected(BatchError{i, std::move(result.error())});
    output[i] = *result;
  }
  return {};
}

} // namespace

std::expected<OperationalModel, Error> OperationalModel::load(const std::filesystem::path& path,
                                                              OperationalOptions options) {
  auto result = Dtm2020Operational::LoadFromFile(path, {options.emulate_mcm_transition});
  if (!result)
    return std::unexpected(std::move(result.error()));
  return OperationalModel(std::make_shared<const Dtm2020Operational>(std::move(result.value())));
}

std::expected<Sample, Error> OperationalModel::evaluate(const OperationalQuery& query) const {
  return Evaluate(model_, query);
}

std::expected<void, BatchError>
OperationalModel::evaluate_batch(std::span<const OperationalQuery> queries,
                                 std::span<Sample> output) const {
  return EvaluateBatch(*this, queries, output);
}

std::expected<Profile, Error>
OperationalModel::prepare_profile(const OperationalQuery& query) const {
  if (!model_)
    return EmptyModel();
  auto data = std::make_shared<detail::ProfileData>();
  auto result = model_->EvaluateImpl(ToInputs(query), data.get());
  if (!result)
    return std::unexpected(std::move(result.error()));
  return Profile(std::move(data));
}

std::expected<double, Error>
OperationalModel::density_uncertainty_percent(const OperationalQuery& query) const {
  if (!model_)
    return EmptyModel();
  const auto inputs = ToInputs(query);
  // Apply the same input checks as scalar evaluation even though the
  // empirical uncertainty polynomial uses only a subset of the drivers.
  if (auto error = Dtm2020Operational::ValidateInputs(inputs)) {
    error->location = "OperationalModel::density_uncertainty_percent";
    return std::unexpected(std::move(*error));
  }
  const auto sigma = model_->DensityUncertaintyPercent(inputs);
  if (!std::isfinite(sigma) || sigma < 0) {
    return std::unexpected(MakeError(ErrorCode::kNumericalFailure,
                                     "uncertainty estimate is negative or nonfinite", {},
                                     "OperationalModel::density_uncertainty_percent"));
  }
  return sigma;
}

#ifdef DTM2020_ENABLE_RESEARCH
std::expected<Ap60History, Error> Ap60History::from_hourly(std::span<const double, 24> hours_ago) {
  for (std::size_t i = 0; i < hours_ago.size(); ++i) {
    if (!(hours_ago[i] >= 0 && hours_ago[i] <= 657))
      return std::unexpected(MakeError(ErrorCode::kInvalidInput, "ap60 must be in [0, 657]",
                                       "hours ago = " + std::to_string(i),
                                       "Ap60History::from_hourly"));
  }
  // Average on the ap60 scale. The nonlinear conversion to Hp60 is part of dtm5.
  const auto mean = [](std::span<const double> values) {
    return std::accumulate(values.begin(), values.end(), 0.0) / static_cast<double>(values.size());
  };
  return Ap60History{.four_hours_ago = hours_ago[4],
                     .current = hours_ago[0],
                     .one_hour_ago = hours_ago[1],
                     .two_hours_ago = hours_ago[2],
                     .three_hours_ago = hours_ago[3],
                     .average_24h = mean(hours_ago),
                     .average_5_to_7h = mean(hours_ago.subspan<5, 3>()),
                     .average_9_to_11h = mean(hours_ago.subspan<9, 3>()),
                     .average_14_to_16h = mean(hours_ago.subspan<14, 3>()),
                     .average_19_to_21h = mean(hours_ago.subspan<19, 3>())};
}

std::expected<ResearchModel, Error> ResearchModel::load(const std::filesystem::path& path) {
  auto result = Dtm2020Research::LoadFromFile(path);
  if (!result)
    return std::unexpected(std::move(result.error()));
  return ResearchModel(std::make_shared<const Dtm2020Research>(std::move(result.value())));
}

std::expected<Sample, Error> ResearchModel::evaluate(const ResearchQuery& query) const {
  return Evaluate(model_, query);
}

std::expected<void, BatchError>
ResearchModel::evaluate_batch(std::span<const ResearchQuery> queries,
                              std::span<Sample> output) const {
  return EvaluateBatch(*this, queries, output);
}

std::expected<Profile, Error> ResearchModel::prepare_profile(const ResearchQuery& query) const {
  if (!model_)
    return EmptyModel();
  auto data = std::make_shared<detail::ProfileData>();
  auto result = model_->EvaluateImpl(ToInputs(query), data.get());
  if (!result)
    return std::unexpected(std::move(result.error()));
  return Profile(std::move(data));
}
#endif

} // namespace dtm2020
