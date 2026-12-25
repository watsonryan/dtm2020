/**
 * @file result.hpp
 * @brief Value-or-error container retained for the original DTM2020 API.
 * @author Watson
 */
#pragma once

#include <cassert>
#include <utility>
#include <variant>

namespace dtm2020 {

/**
 * @brief Legacy result container that stores either a value or an error.
 * @tparam T Success payload type.
 * @tparam E Error payload type.
 */
template <typename T, typename E>
class Result {
 public:
  /**
   * @brief Construct a successful result.
   * @param value Success value.
   * @return A result containing the moved value.
   */
  static Result Ok(T value) { return Result(std::move(value)); }

  /**
   * @brief Construct an error result.
   * @param error Error payload.
   * @return A result containing the moved error.
   */
  static Result Err(E error) { return Result(std::move(error)); }

  /**
   * @brief Check whether this result contains a success value.
   * @return True when the active alternative holds T.
   */
  [[nodiscard]] bool has_value() const { return std::holds_alternative<T>(state_); }

  /**
   * @brief Boolean conversion equivalent to has_value().
   * @return True on success and false on failure.
   */
  [[nodiscard]] explicit operator bool() const { return has_value(); }

  /**
   * @brief Access the success value.
   * @pre has_value() is true.
   * @return A read-only reference to the stored success value.
   */
  [[nodiscard]] const T& value() const {
    assert(has_value());
    return std::get<T>(state_);
  }

  /**
   * @brief Access the mutable success value.
   * @pre has_value() is true.
   * @return A mutable reference to the stored success value.
   */
  [[nodiscard]] T& value() {
    assert(has_value());
    return std::get<T>(state_);
  }

  /**
   * @brief Access the error payload.
   * @pre has_value() is false.
   * @return A read-only reference to the stored error payload.
   */
  [[nodiscard]] const E& error() const {
    assert(!has_value());
    return std::get<E>(state_);
  }

  /**
   * @brief Access the mutable error payload.
   * @pre has_value() is false.
   * @return A mutable reference to the stored error payload.
   */
  [[nodiscard]] E& error() {
    assert(!has_value());
    return std::get<E>(state_);
  }

 private:
  /**
   * @brief Initialize the success alternative.
   * @param value Value to store.
   */
  explicit Result(T value) : state_(std::move(value)) {}

  /**
   * @brief Initialize the failure alternative.
   * @param error Error to store.
   */
  explicit Result(E error) : state_(std::move(error)) {}

  std::variant<T, E> state_; ///< Active success or failure payload.
};

}  // namespace dtm2020
