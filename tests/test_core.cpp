// gremath: тесты библиотеки.
// Copyright (c) 2026 Greg
// SPDX-License-Identifier: MIT
//
// Проверки модуля core.hpp: константы, перевод углов, ограничение диапазона,
// интерполяция, сглаживание и сравнение с допуском.

#include "test_framework.hpp"

#include <gremath/core.hpp>

using namespace gremath;

namespace {

constexpr float eps = 1e-6f;

} // namespace

GREMMATH_TEST(core_constants) {
    // Константы кратны друг другу по построению, это можно проверить
    // ещё на этапе компиляции.
    static_assert(tau == 2.0f * pi);
    static_assert(half_pi == 0.5f * pi);
    static_assert(tau_d == 2.0 * pi_d);
    static_assert(half_pi_d == 0.5 * pi_d);
    static_assert(tau > 6.28f && tau < 6.29f);
    static_assert(pi_d > 3.14159265358979 && pi_d < 3.14159265358980);
    static_assert(epsilon > 0.0f && epsilon < 1e-6f);
    static_assert(epsilon_d > 0.0 && epsilon_d < 1e-15);

    CHECK_NEAR(pi, 3.14159265f, 1e-7f);
    CHECK_NEAR(tau, 6.28318531f, 1e-6f);
    CHECK_NEAR(half_pi, 1.57079633f, 1e-6f);
    CHECK_NEAR(pi_d, 3.141592653589793, 1e-14);
}

GREMMATH_TEST(core_angles) {
    // Перевод работает в constexpr: угол 90 градусов равен pi / 2.
    constexpr float quarter = radians(90.0f);
    static_assert(quarter > 1.5707f && quarter < 1.5709f);
    constexpr double half_turn = radians(180.0);
    static_assert(half_turn > 3.14159 && half_turn < 3.14160);

    CHECK_NEAR(radians(180.0f), pi, eps);
    CHECK_NEAR(radians(360.0f), tau, 1e-5f);
    CHECK_NEAR(degrees(pi), 180.0f, 1e-5f);
    CHECK_NEAR(degrees(half_pi), 90.0f, 1e-5f);

    // Обратный перевод возвращает исходное значение.
    CHECK_NEAR(degrees(radians(123.5f)), 123.5f, 1e-4f);
    CHECK_NEAR(radians(degrees(1.234f)), 1.234f, 1e-6f);
    CHECK_NEAR(radians(0.0f), 0.0f, 0.0f);
}

GREMMATH_TEST(core_clamp_and_lerp) {
    // Проверки на этапе компиляции заодно доказывают, что функции constexpr.
    static_assert(clamp(5, 0, 3) == 3);
    static_assert(clamp(-1, 0, 3) == 0);
    static_assert(clamp(2, 0, 3) == 2);
    static_assert(clamp(2.0f, 0.0f, 3.0f) == 2.0f);

    CHECK(clamp(1.5f, 0.0f, 1.0f) == 1.0f);
    CHECK(clamp(-0.5f, 0.0f, 1.0f) == 0.0f);
    CHECK(clamp(0.25f, 0.0f, 1.0f) == 0.25f);

    static_assert(lerp(0.0f, 10.0f, 0.25f) == 2.5f);
    CHECK_NEAR(lerp(0.0f, 10.0f, 0.0f), 0.0f, 0.0f);
    CHECK_NEAR(lerp(0.0f, 10.0f, 1.0f), 10.0f, 0.0f);
    CHECK_NEAR(lerp(2.0, 8.0, 0.5), 5.0, 1e-12);

    // t вне [0, 1] даёт экстраполяцию, а не обрезается.
    CHECK_NEAR(lerp(0.0f, 10.0f, -0.5f), -5.0f, eps);
    CHECK_NEAR(lerp(0.0f, 10.0f, 1.5f), 15.0f, eps);
}

GREMMATH_TEST(core_smoothstep) {
    // На границах функция равна нулю и единице, в середине половине.
    CHECK_NEAR(smoothstep(0.0f, 1.0f, 0.0f), 0.0f, 0.0f);
    CHECK_NEAR(smoothstep(0.0f, 1.0f, 1.0f), 1.0f, 0.0f);
    CHECK_NEAR(smoothstep(0.0f, 1.0f, 0.5f), 0.5f, eps);

    // t = 0.25: t^2 * (3 - 2t) = 0.0625 * 2.5 = 0.15625.
    CHECK_NEAR(smoothstep(0.0f, 1.0f, 0.25f), 0.15625f, eps);
    // t = 0.75 симметрично: 1 - 0.15625 = 0.84375.
    CHECK_NEAR(smoothstep(0.0f, 1.0f, 0.75f), 0.84375f, eps);

    // За пределами отрезка значение прижимается к концам.
    CHECK_NEAR(smoothstep(0.0f, 1.0f, -2.0f), 0.0f, 0.0f);
    CHECK_NEAR(smoothstep(0.0f, 1.0f, 2.0f), 1.0f, 0.0f);

    // Равные границы дают ступеньку без деления на ноль.
    CHECK_NEAR(smoothstep(0.0f, 0.0f, -1.0f), 0.0f, 0.0f);
    CHECK_NEAR(smoothstep(0.0f, 0.0f, 1.0f), 1.0f, 0.0f);

    // Работа с ненулевым началом отрезка.
    CHECK_NEAR(smoothstep(10.0f, 20.0f, 15.0f), 0.5f, eps);
    CHECK(smoothstep(10.0f, 20.0f, 12.0f) < 0.5f);
    CHECK(smoothstep(10.0f, 20.0f, 18.0f) > 0.5f);
}

GREMMATH_TEST(core_is_near) {
    CHECK(is_near(1.0f, 1.0f));
    CHECK(is_near(1.0f, 1.0f + 1e-7f, 1e-6f));
    CHECK(!is_near(1.0f, 1.01f, 1e-3f));
    CHECK(is_near(0.0f, 0.0f, 0.0f));

    // Для double допуск по умолчанию заметно меньше, чем для float.
    CHECK(is_near(1.0, 1.0 + 1e-16, 1e-15));
    CHECK(!is_near(1.0, 1.0 + 1e-6, 1e-9));

    // Отрицательные числа сравниваются по модулю разности.
    CHECK(is_near(-2.0f, -2.000001f, 1e-5f));
    CHECK(is_near(-2.0f, 2.0f, 4.0f));
    CHECK(!is_near(-2.0f, 2.0f, 3.9f));

    // Целочисленный вариант с нулевым допуском проверяет точное равенство.
    static_assert(is_near(7, 7));
    static_assert(!is_near(7, 8));
}
