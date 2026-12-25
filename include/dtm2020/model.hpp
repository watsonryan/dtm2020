/**
 * @file model.hpp
 * @brief Checked scalar, batch and vertical profile evaluation for both DTM2020 variants.
 * @author Watson
 */
#pragma once

#include "dtm2020/error.hpp"
#include "dtm2020/input.hpp"
#include "dtm2020/output.hpp"

#include <expected>
#include <filesystem>
#include <memory>
#include <span>
#include <utility>

namespace dtm2020 {
namespace detail {
struct ProfileData;
}
class Dtm2020Operational;
class Dtm2020Research;

/**
 * @brief An immutable vertical profile at one position, time and weather state.
 *
 * A profile owns the information needed for a sweep and may outlive the originating model.
 * Concurrent calls to evaluate() can share the same profile.
 */
class Profile {
public:
  /**
   * @brief Sample the atmosphere at a new altitude with all other inputs held fixed.
   * @param altitude_km Altitude in km above 120. The documented range ends at 1,500 km.
   * @return A sample in SI units or an error for invalid altitude, an empty profile
   *         or a numerical failure.
   * @note An operational profile retains its MCM transition setting across the 150 km boundary.
   */
  [[nodiscard]] std::expected<Sample, Error> evaluate(double altitude_km) const;

private:
  /// @brief Construct profiles from prepared operational data.
  friend class OperationalModel;
  /// @brief Construct profiles from prepared research data.
  friend class ResearchModel;

  /**
   * @brief Take shared ownership of the prepared vertical model.
   * @param data Boundary conditions and any altitude-dependent nitrogen terms.
   */
  explicit Profile(std::shared_ptr<const detail::ProfileData> data) : data_(std::move(data)) {}
  std::shared_ptr<const detail::ProfileData> data_; ///< Immutable state shared by profile copies.
};

/// @brief Compatibility settings applied at load time to every operational evaluation.
struct OperationalOptions {
  /// @brief Attenuate selected N₂ terms between 120 and 150 km. Disable for standalone dtm3.
  bool emulate_mcm_transition{true};
};

/**
 * @brief Operational DTM2020 driven by daily F10.7 and three-hourly Kp.
 *
 * Copies share immutable coefficients. Concurrent evaluations may share a model if each
 * call writes to separate output storage. Callers supply time-aligned weather drivers.
 */
class OperationalModel {
public:
  /**
   * @brief Read the operational coefficients and select the low-altitude transition.
   * @param path Path to the F10.7/Kp table, normally `DTM_2020_F107_Kp.dat`.
   * @param options Compatibility settings. The default follows the MCM transition.
   * @return A reusable model or a file-open or parse error.
   */
  [[nodiscard]] static std::expected<OperationalModel, Error>
  load(const std::filesystem::path& path, OperationalOptions options = {});

  /**
   * @brief Evaluate a single thermospheric state.
   * @param query Location, time, delayed F10.7 and Kp inputs and their means.
   * @return A sample in SI units or an error for invalid inputs or numerical failure.
   */
  [[nodiscard]] std::expected<Sample, Error> evaluate(const OperationalQuery& query) const;

  /**
   * @brief Evaluate independent queries in input order on the calling thread.
   * @param[in] queries Operational states, possibly empty.
   * @param[out] output Caller-owned storage for at least one sample per query.
   * @return Success after writing one sample per query, or a BatchError identifying
   *         the first unwritten row. A short buffer fails before any write.
   * @note The failing row and all subsequent entries, including spare capacity, remain unchanged.
   */
  [[nodiscard]] std::expected<void, BatchError>
  evaluate_batch(std::span<const OperationalQuery> queries, std::span<Sample> output) const;

  /**
   * @brief Prepare a sweep with fixed location, time and operational drivers.
   * @param query Complete initial state, including a valid altitude.
   * @return An independent profile or the error from evaluating the initial state.
   */
  [[nodiscard]] std::expected<Profile, Error> prepare_profile(const OperationalQuery& query) const;

  /**
   * @brief Estimate one standard deviation of total density as a percentage.
   * @param query Complete operational state. The altitude term is held at its nearest
   *              endpoint outside the 200–500 km interval.
   * @return A nonnegative percentage, an input error or ErrorCode::kNumericalFailure
   *         if the empirical estimate is negative or nonfinite.
   * @see Dtm2020Operational::DensityUncertaintyPercent for the raw polynomial result.
   */
  [[nodiscard]] std::expected<double, Error>
  density_uncertainty_percent(const OperationalQuery& query) const;

private:
  /**
   * @brief Wrap a successfully loaded operational evaluator.
   * @param model Immutable evaluator shared by copies of this handle.
   */
  explicit OperationalModel(std::shared_ptr<const Dtm2020Operational> model)
      : model_(std::move(model)) {}
  std::shared_ptr<const Dtm2020Operational> model_; ///< Operational coefficients and options.
};

#ifdef DTM2020_ENABLE_RESEARCH
/**
 * @brief Research DTM2020 driven by rescaled F30 and hourly ap60.
 *
 * Available when `DTM2020_ENABLE_RESEARCH` is enabled. Each call maintains its own
 * activity history. Copies can share the immutable coefficients across worker threads.
 */
class ResearchModel {
public:
  /**
   * @brief Read the research coefficients.
   * @param path Path to the F30/ap60 table, normally `DTM_2020_F30_ap60.dat`.
   * @return A reusable model or a file-open or parse error.
   */
  [[nodiscard]] static std::expected<ResearchModel, Error> load(const std::filesystem::path& path);

  /**
   * @brief Evaluate a single research state using the supplied activity history.
   * @param query Location, time, rescaled fluxes and ten ap60 values.
   * @return A sample in SI units or an error for invalid inputs or numerical failure.
   */
  [[nodiscard]] std::expected<Sample, Error> evaluate(const ResearchQuery& query) const;

  /**
   * @brief Evaluate research states in input order with independent activity histories.
   * @param[in] queries Research states, possibly empty.
   * @param[out] output Caller-owned storage for at least one sample per query.
   * @return Success after writing one sample per query, or a BatchError identifying
   *         the first unwritten row. A short buffer fails before any write.
   * @note The failing row and all subsequent entries, including spare capacity, remain unchanged.
   */
  [[nodiscard]] std::expected<void, BatchError>
  evaluate_batch(std::span<const ResearchQuery> queries, std::span<Sample> output) const;

  /**
   * @brief Prepare a sweep with fixed location, time, fluxes and ap60 history.
   * @param query Complete initial research state, including a valid altitude.
   * @return An independent profile or the error from evaluating the initial state.
   */
  [[nodiscard]] std::expected<Profile, Error> prepare_profile(const ResearchQuery& query) const;

private:
  /**
   * @brief Wrap a successfully loaded research evaluator.
   * @param model Immutable evaluator shared by copies of this handle.
   */
  explicit ResearchModel(std::shared_ptr<const Dtm2020Research> model) : model_(std::move(model)) {}
  std::shared_ptr<const Dtm2020Research> model_; ///< Research coefficients shared by model copies.
};
#endif

} // namespace dtm2020
