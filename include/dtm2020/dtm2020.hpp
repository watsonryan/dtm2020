/**
 * @file dtm2020.hpp
 * @brief Public entry point for C++23 model loading, evaluation and altitude profiles.
 * @author Watson
 */
#pragma once

#include "dtm2020/model.hpp"

/**
 * @namespace dtm2020
 * @brief DTM2020 thermospheric temperature, density, composition and uncertainty.
 *
 * Use OperationalModel for F10.7 and Kp or ResearchModel for rescaled F30 and ap60.
 * Both models return Sample values in SI units. For the original CGS interface,
 * include dtm2020_operational.hpp or dtm2020_research.hpp directly.
 */
