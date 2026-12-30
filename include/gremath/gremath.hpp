/**
 * @file gremath.hpp
 * @brief Удобный заголовок, который подключает всю библиотеку сразу.
 *
 * gremath: лёгкая математическая библиотека на C++ без внешних зависимостей.
 * Copyright (c) 2026 Greg
 * SPDX-License-Identifier: MIT
 *
 * Подключение:
 * @code
 * #include <gremath/gremath.hpp>
 * @endcode
 * Если нужна только часть, подключайте отдельные файлы: core.hpp, vec.hpp,
 * mat.hpp, quat.hpp, transform.hpp, geometry.hpp. Каждый из них
 * самодостаточен и приносит свои зависимости.
 */

#pragma once

#include "core.hpp"
#include "vec.hpp"
#include "mat.hpp"
#include "quat.hpp"
#include "transform.hpp"
#include "geometry.hpp"
