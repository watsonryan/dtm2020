/**
 * @file coefficient_reader.hpp
 * @brief Shared reader for operational and research DTM2020 coefficient tables.
 * @author Watson
 */
#pragma once

#include "dtm2020/error.hpp"
#include "dtm2020/result.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <locale>
#include <sstream>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

namespace dtm2020::detail {

/** @brief Table order for exospheric temperature, six species, boundary temperature and slope. */
inline constexpr std::array<std::string_view, 9> kColumnNames{"TT", "H", "HE", "O", "N2",
                                                              "O2", "N", "T0", "TP"};
/** @brief Coefficients at one series index, in the order given by kColumnNames. */
using Row = std::array<double, kColumnNames.size()>;

/**
 * @brief Read a complete numeric field using a locale-independent decimal point.
 * @tparam T Integer index or floating-point coefficient type.
 * @param text Field with optional surrounding whitespace.
 * @param[out] value Parsed number, valid only on success.
 * @return True for a finite number with no trailing text or underflow to zero.
 */
template <typename T> bool ParseNumber(const std::string& text, T& value) {
  std::istringstream field(text);
  field.imbue(std::locale::classic());
  if (!(field >> value) || !std::isfinite(value) || !(field >> std::ws).eof())
    return false;
  if constexpr (std::is_floating_point_v<T>) {
    // Some standard libraries silently round a nonzero underflow to zero.
    if (value == 0 && text.find_first_of("123456789") < text.find_first_of("eE"))
      return false;
  }
  return true;
}

/**
 * @brief Read the row count and check any declared width and column names.
 * @param line Header line immediately following the model title.
 * @param[out] count Declared row count, checked against table capacity by the caller.
 * @return True for a count alone or a count followed by a compatible layout.
 */
inline bool ParseHeader(const std::string& line, int& count) {
  std::istringstream fields(line);
  fields.imbue(std::locale::classic());
  std::string token;
  if (!(fields >> token) || !ParseNumber(token, count))
    return false;
  if (!(fields >> token))
    return fields.eof();
  int width;
  if (!ParseNumber(token, width) || width != static_cast<int>(kColumnNames.size()))
    return false;
  if ((fields >> std::ws).eof())
    return true;
  for (const auto name : kColumnNames) {
    if (!(fields >> token) || token != name)
      return false;
  }
  return (fields >> std::ws).eof();
}

/**
 * @brief Match both the DTM2020 title and DTM_2020 filename conventions used by SWAMI.
 * @param text Model title or identifier.
 * @return Uppercase text with underscores removed.
 */
inline std::string NormalizeModelTag(std::string text) {
  std::erase(text, '_');
  for (auto& c : text)
    c = std::toupper(c, std::locale::classic());
  return text;
}

/**
 * @brief Parse a Fortran record whose adjacent signed fields may touch.
 * @param text Four-character index followed by nine pairs of 13- and 9-character fields.
 * @param[out] index One-based coefficient index on success.
 * @param[out] row Coefficients on success. Uncertainties are validated and discarded.
 * @return True if all fields are complete and only whitespace follows the record.
 */
inline bool ParseFixed(const std::string& text, int& index, Row& row) {
  constexpr auto width = 4 + 22 * kColumnNames.size();
  if (text.size() < width || text.find_first_not_of(" \t\r", width) != std::string::npos ||
      !ParseNumber(text.substr(0, 4), index))
    return false;
  for (std::size_t i = 0; i < row.size(); ++i) {
    double uncertainty;
    const auto pos = 4 + 22 * i;
    if (!ParseNumber(text.substr(pos, 13), row[i]) ||
        !ParseNumber(text.substr(pos + 13, 9), uncertainty))
      return false;
  }
  return true;
}

/**
 * @brief Normalize Fortran D exponents and read a fixed-width or whitespace-separated row.
 * @param text One nonblank data line.
 * @param[out] index One-based coefficient index on success.
 * @param[out] row Nine coefficients in table order on success.
 * @return True if the index and all coefficient and uncertainty pairs parse.
 */
inline bool ParseRow(std::string text, int& index, Row& row) {
  std::replace(text.begin(), text.end(), 'D', 'E');
  std::replace(text.begin(), text.end(), 'd', 'e');
  if (ParseFixed(text, index, row))
    return true;
  std::istringstream fields(text);
  fields.imbue(std::locale::classic());
  std::string token;
  if (!(fields >> token) || !ParseNumber(token, index))
    return false;
  for (double& value : row) {
    double uncertainty;
    if (!(fields >> token) || !ParseNumber(token, value) || !(fields >> token) ||
        !ParseNumber(token, uncertainty))
      return false;
  }
  return (fields >> std::ws).eof();
}

/**
 * @brief Load consecutive one-based rows into the series consumed by the numerical kernels.
 * @tparam Table Operational or research coefficient storage with capacity Table::kNlatm.
 * @param path Coefficient file to open.
 * @param incompatible_tag Identifier of the other model to reject in the title.
 * @param location Loader name to record in diagnostics.
 * @return A table with unused entries zeroed, or a file-open or parse error with the path.
 */
template <typename Table>
Result<Table, Error> ReadCoefficients(const std::filesystem::path& path,
                                      std::string_view incompatible_tag, const char* location) {
  using Read = Result<Table, Error>;
  // The Windows CRT may invoke its invalid parameter handler on an empty path.
  std::ifstream file;
  if (!path.empty())
    file.open(path);
  file.imbue(std::locale::classic());
  if (!file.is_open()) {
    return Read::Err(
        MakeError(ErrorCode::kFileOpenFailed, "Cannot open coefficients", path.string(), location));
  }
  const auto fail = [&](std::string reason) {
    return Read::Err(
        MakeError(ErrorCode::kFileParseFailed, std::move(reason), path.string(), location));
  };
  std::string title, line;
  if (!std::getline(file, title) || title.find_first_not_of(" \t\r") == std::string::npos ||
      !std::getline(file, line))
    return fail("Incomplete coefficient header");
  if (NormalizeModelTag(title).contains(NormalizeModelTag(std::string(incompatible_tag)))) {
    return fail("Wrong coefficient model");
  }
  int count;
  if (!ParseHeader(line, count) || count < 1 || count > Table::kNlatm) {
    return fail("Invalid coefficient row count or column declaration");
  }
  Table table{};
  for (int i = 1; i <= count; ++i) {
    do {
      if (!std::getline(file, line))
        return fail("Cannot read coefficient row " + std::to_string(i));
    } while (line.find_first_not_of(" \t\r") == std::string::npos);
    int index;
    Row row{};
    if (!ParseRow(line, index, row))
      return fail("Invalid coefficient row " + std::to_string(i));
    if (index != i) {
      return fail("Expected coefficient row " + std::to_string(i) + ", got " +
                  std::to_string(index));
    }
    table.tt[i] = row[0];
    table.h[i] = row[1];
    table.he[i] = row[2];
    table.o[i] = row[3];
    table.az2[i] = row[4];
    table.o2[i] = row[5];
    table.az[i] = row[6];
    table.t0[i] = row[7];
    table.tp[i] = row[8];
  }
  if (!(file >> std::ws).eof() || file.bad())
    return fail("Unexpected data after coefficient table");
  return Read::Ok(std::move(table));
}
} // namespace dtm2020::detail
