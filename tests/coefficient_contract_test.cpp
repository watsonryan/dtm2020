/**
 * @file coefficient_contract_test.cpp
 * @brief Exercise both coefficient loaders with valid and damaged tables.
 * @author Watson
 */
#include "dtm2020/dtm2020_operational.hpp"
#ifdef DTM2020_ENABLE_RESEARCH
#include "dtm2020/dtm2020_research.hpp"
#endif

#include <array>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
#include <sstream>
#include <string>
#include <string_view>

/// @brief Construct valid and malformed coefficient records for both parsers.
namespace {

/// @brief Supply a comma decimal separator without requiring an installed locale.
struct DecimalComma : std::numpunct<char> {
  /// @brief Override the decimal point used by locale-aware streams.
  /// @return The comma character.
  char do_decimal_point() const override { return ','; }
};

/// @brief Format one fixed-width row with zero uncertainty for every coefficient.
/// @param index One-based row number.
/// @param values Nine coefficients in table column order.
/// @return Row text without a line terminator.
std::string FixedRow(int index, const std::array<double, 9>& values) {
  std::ostringstream row;
  row.imbue(std::locale::classic());
  row << std::setw(4) << index << std::scientific;
  for (const double x : values) {
    row << std::setw(13) << std::setprecision(6) << x << std::setw(9) << std::setprecision(2)
        << 0.0;
  }
  return row.str();
}

/// @brief Compare equivalent table formats and check diagnostics for malformed input.
/// @tparam Model Legacy model whose coefficient reader is under test.
/// @tparam Inputs Query type accepted by the selected model.
/// @param tag Model name used in diagnostics and the temporary table filename.
/// @param wrong_title Recognizable title from the other model, which the loader must reject.
/// @param query Valid point used to compare the loaded tables.
/// @return True if both parsing and evaluation satisfy the tested contracts.
template <typename Model, typename Inputs>
bool Check(const std::string& tag, const std::string& wrong_title, const Inputs& query) {
  const auto path = std::filesystem::current_path() / (tag + "_contract.dat");
  const auto load = [&](const std::string& contents) {
    std::ofstream file(path, std::ios::binary);
    file << contents;
    file.close();
    if (!file) {
      std::cerr << "Cannot write " << path << '\n';
      std::exit(EXIT_FAILURE);
    }
    return Model::LoadFromFile(path);
  };
  const std::string row = "1 1D3 0 2 0 3 0 4 0 5 0 6 0 0 0 500 0 1d+2 0";
  const std::string header = "custom\n1\n";
  const auto valid = load(header + row);
  if (!valid || !valid.value().Evaluate(query)) {
    std::cerr << tag << " failed to evaluate a single-row table\n";
    return false;
  }

  // A change smaller than one binary32 unit in the constant temperature
  // coefficient should survive both parsing and the harmonic evaluation.
  auto precise_row = row;
  precise_row.replace(precise_row.find("1D3"), 3, "1000.000001");
  const auto precise = load(header + precise_row);
  if (!precise)
    return false;
  const auto result = precise.value().Evaluate(query);
  if (!result || result.value().exospheric_temp_k != 1000.000001) {
    std::cerr << tag << " lost the temperature coefficient's low digits\n";
    return false;
  }

  // The negative values touch both the index and the preceding uncertainty field.
  const std::string fixed_header = "custom\r\n  2  9 TT H HE O N2 O2 N T0 TP\r\n";
  const auto first = FixedRow(1, {1000, 2, 3, 4, 5, 6, 0, 500, 100});
  const auto last = FixedRow(2, {-0.125, 0, 0, -0.25, 0, 0, 0, 0, 0});
  const auto fixed = load(fixed_header + first + "\r\n\t\r\n" + last + "\r\n ");
  const auto tokenized =
      load("custom\n2 9\n" + row + "\n2 -0.125 0 0 0 0 0 -0.25 0 0 0 0 0 0 0 0 0 0 0");
  if (!fixed || !tokenized) {
    std::cerr << tag << " failed to parse a valid fixed-width or tokenized table\n";
    return false;
  }
  const auto a = fixed.value().Evaluate(query);
  const auto b = tokenized.value().Evaluate(query);
  if (!a || !b || a.value().temperature_k != b.value().temperature_k ||
      a.value().density_g_cm3 != b.value().density_g_cm3) {
    std::cerr << tag << " fixed-width and tokenized evaluations differ\n";
    return false;
  }

  bool ok = true;
  const auto expect_error = [&](std::string_view label, const std::string& text) {
    const auto model = load(text);
    if (model || model.error().code != dtm2020::ErrorCode::kFileParseFailed ||
        model.error().detail != path.string() || model.error().location.empty()) {
      std::cerr << tag << " failed to report a parse error for " << label << '\n';
      ok = false;
    }
  };
  expect_error("missing header", "");
  expect_error("empty title", "  \n1\n" + row);
  expect_error("wrong model", wrong_title + "\n1\n" + row);
  expect_error("wrong model filename",
               (tag == "operational" ? "DTM_2020_F30_ap60.dat\n1\n" : "DTM_2020_F107_Kp.dat\n1\n") +
                   row);
  for (const auto* bad :
       {"", "0", "-1", "97", "1x", "1 8", "1 junk", "1 9 TT H", "1 9 TT H HE O O2 N2 N T0 TP"}) {
    expect_error("bad header", "custom\n" + std::string(bad) + "\n" + row);
  }
  for (const auto* bad : {"1junk", "nan", "inf", "1D", "1e400", "1e-400", "1,25"}) {
    auto text = row;
    text.replace(text.find("1D3"), 3, bad);
    expect_error(bad, header + text);
  }
  auto damaged = last;
  damaged[10] = 'X';
  expect_error("bad fixed field", fixed_header + first + "\n" + damaged);
  expect_error("bad fixed uncertainty",
               fixed_header + first + "\n" + last.substr(0, last.size() - 1) + "X");
  expect_error("bad row index", header + "2" + row.substr(1));
  expect_error("repeated row index", "custom\n2\n" + row + "\n" + row);
  expect_error("missing uncertainty", header + row.substr(0, row.size() - 1));
  expect_error("malformed uncertainty", header + row + "bad");
  expect_error("extra column", header + row + " 0");
  expect_error("extra row", header + row + "\n" + last);
  expect_error("truncated table", "custom\n2\n" + row + "\n\n");
  const auto empty = load(header + "1 1000 0 0 0 0 0 0 0 0 0 0 0 0 0 500 0 100 0\n");
  if (empty && empty.value().Evaluate(query)) {
    std::cerr << tag << " succeeded with zero total density\n";
    ok = false;
  }
  std::filesystem::remove(path);
  return ok;
}
} // namespace

/// @brief Run the requested parser checks under a locale that uses a decimal comma.
/// @param argc Argument count including the program name.
/// @param argv Program name followed by the name of an enabled model.
/// @return Zero on success, 1 on a failed check or 2 for invalid arguments.
int main(int argc, char** argv) {
  if (argc != 2)
    return 2;
  std::locale::global(std::locale(std::locale::classic(), new DecimalComma));
  if (std::string_view(argv[1]) == "operational") {
    return !Check<dtm2020::Dtm2020Operational>(
        "operational", "sol_DTM2020_F30_ap60_iter2",
        dtm2020::OperationalInputs{400, 45, -75, 12, 100, 120, 115, 3, 2});
  }
#ifdef DTM2020_ENABLE_RESEARCH
  if (std::string_view(argv[1]) == "research") {
    dtm2020::ResearchInputs in{300, 0, 0, 12, 180, 120, 120};
    in.ap60.fill(15);
    return !Check<dtm2020::Dtm2020Research>("research", "sol_DTM2020_F107_Kp_iterT", in);
  }
#endif
  return 2;
}
