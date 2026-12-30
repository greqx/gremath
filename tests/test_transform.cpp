// gremath: тесты библиотеки.
// Copyright (c) 2026 Greg
// SPDX-License-Identifier: MIT
//
// Проверки модуля transform.hpp: сборка матрицы из переноса, поворота
// и масштаба (TRS), порядок применения преобразований, разложение матрицы
// обратно на составляющие, отрицательный масштаб, Structured Bindings,
// constexpr и double-вариант.

#include "test_framework.hpp"

#include <gremath/transform.hpp>

#include <cmath>

using namespace gremath;

namespace {

constexpr float eps = 1e-5f;

// Два кватерниона задают один и тот же поворот, если отличаются не более
// чем знаком.
bool same_rotation(const quat& a, const quat& b, float tolerance) {
    return is_near(a.to_matrix3(), b.to_matrix3(), tolerance);
}

} // namespace

GREMMATH_TEST(transform_trs_identity) {
    // Единичные составляющие дают единичную матрицу.
    const mat4 m = trs(vec3{0.0f, 0.0f, 0.0f}, quat::identity(),
                       vec3{1.0f, 1.0f, 1.0f});
    CHECK(m == mat4::identity());

    // Нулевой масштаб сжимает всё в точку переноса.
    const mat4 collapsed = trs(vec3{3.0f, 4.0f, 5.0f}, quat::identity(),
                               vec3{0.0f, 0.0f, 0.0f});
    CHECK(is_near(transform_point(collapsed, vec3{1.0f, 2.0f, 3.0f}),
                  vec3{3.0f, 4.0f, 5.0f}, eps));

    // Последняя строка матрицы всегда (0, 0, 0, 1).
    const mat4 any = trs(vec3{1.0f, -2.0f, 3.0f},
                         quat::from_axis_angle(vec3{1.0f, 2.0f, 3.0f}, 0.7f),
                         vec3{2.0f, 0.5f, 4.0f});
    CHECK(any[0][3] == 0.0f);
    CHECK(any[1][3] == 0.0f);
    CHECK(any[2][3] == 0.0f);
    CHECK(any[3][3] == 1.0f);
}

GREMMATH_TEST(transform_trs_equals_matrix_product) {
    const vec3 pos{1.0f, -2.0f, 3.0f};
    const vec3 scale{2.0f, 0.5f, 4.0f};
    const quat rot = quat::from_axis_angle(vec3{1.0f, 2.0f, 3.0f}, 0.9f);

    // trs(p, q, s) = T * R * S.
    const mat4 m = trs(pos, rot, scale);
    const mat4 expected = mat4::translation(pos) * rot.to_matrix4() *
                          mat4::scaling(scale);
    CHECK(is_near(m, expected, 1e-4f));

    // Столбцы линейной части это столбцы поворота, умноженные на масштабы.
    const mat3 r = rot.to_matrix3();
    for (int row = 0; row < 3; ++row) {
        CHECK_NEAR(m[0][row], r[0][row] * scale.x, 1e-5f);
        CHECK_NEAR(m[1][row], r[1][row] * scale.y, 1e-5f);
        CHECK_NEAR(m[2][row], r[2][row] * scale.z, 1e-5f);
        CHECK_NEAR(m[3][row], pos[row], 1e-6f);
    }
}

GREMMATH_TEST(transform_trs_application_order) {
    // Масштаб, затем поворот, затем перенос.
    // Локальная точка (1, 0, 0):
    //   масштаб (2, 3, 4) даёт (2, 0, 0),
    //   поворот на 90 градусов вокруг Z даёт (0, 2, 0),
    //   перенос (10, 20, 30) даёт (10, 22, 30).
    const vec3 scale{2.0f, 3.0f, 4.0f};
    const quat rot = quat::from_axis_angle(vec3{0.0f, 0.0f, 1.0f}, half_pi);
    const vec3 pos{10.0f, 20.0f, 30.0f};

    const mat4 m = trs(pos, rot, scale);
    const vec3 p{1.0f, 0.0f, 0.0f};
    const vec3 result = transform_point(m, p);
    CHECK(is_near(result, vec3{10.0f, 22.0f, 30.0f}, 1e-4f));

    // Тот же результат по шагам.
    const vec3 step1 = p * scale;
    const vec3 step2 = rot * step1;
    const vec3 step3 = step2 + pos;
    CHECK(is_near(step2, vec3{0.0f, 2.0f, 0.0f}, 1e-4f));
    CHECK(is_near(result, step3, 1e-4f));

    // Точка совпадает с переносом при нулевой локальной точке независимо
    // от масштаба и поворота.
    CHECK(is_near(transform_point(m, vec3{0.0f, 0.0f, 0.0f}), pos, 1e-5f));

    // Направление не зависит от переноса, но зависит от поворота и масштаба.
    CHECK(is_near(transform_direction(m, p), vec3{0.0f, 2.0f, 0.0f}, 1e-4f));

    // Другой порядок (сначала перенос, потом поворот) даёт другое.
    const mat4 rot_then_pos = mat4::rotation_z(half_pi) * mat4::translation(pos);
    CHECK(!is_near(transform_point(rot_then_pos, p), result, 1e-2f));
}

GREMMATH_TEST(transform_decompose_roundtrip) {
    const vec3 positions[] = {
        vec3{0.0f, 0.0f, 0.0f},
        vec3{1.0f, -2.0f, 3.5f},
        vec3{-7.0f, 0.25f, 100.0f},
    };
    const vec3 scales[] = {
        vec3{1.0f, 1.0f, 1.0f},
        vec3{2.0f, 3.0f, 4.0f},
        vec3{0.5f, 1.5f, 0.25f},
        vec3{1.0f, 1.0f, 3.0f},
    };
    const vec3 axes[] = {
        vec3{1.0f, 0.0f, 0.0f},
        vec3{0.0f, 1.0f, 0.0f},
        vec3{0.0f, 0.0f, 1.0f},
        vec3{1.0f, 2.0f, 3.0f},
    };
    const float angles[] = {0.0f, 0.3f, 1.1f, -0.8f};

    for (const vec3& pos : positions) {
        for (const vec3& scale : scales) {
            for (const vec3& axis : axes) {
                for (const float angle : angles) {
                    const quat rot = quat::from_axis_angle(axis, angle);
                    const mat4 m = trs(pos, rot, scale);
                    const trs_parts<float> parts = decompose_trs(m);

                    // Перенос и положительный масштаб восстанавливаются
                    // однозначно, поворот с точностью до знака кватерниона.
                    CHECK(is_near(parts.position, pos, 1e-4f));
                    CHECK(is_near(parts.scale, scale, 1e-4f));
                    CHECK(same_rotation(parts.rotation, rot, 1e-4f));

                    // Сборка обратно даёт ту же матрицу.
                    const mat4 rebuilt =
                        trs(parts.position, parts.rotation, parts.scale);
                    CHECK(is_near(rebuilt, m, 1e-4f));
                }
            }
        }
    }
}

GREMMATH_TEST(transform_decompose_simple_cases) {
    // Чистый перенос: поворот единичный, масштаб единичный.
    const trs_parts<float> t =
        decompose_trs(mat4::translation(vec3{1.0f, 2.0f, 3.0f}));
    CHECK(is_near(t.position, vec3{1.0f, 2.0f, 3.0f}, 1e-6f));
    CHECK(same_rotation(t.rotation, quat::identity(), 1e-6f));
    CHECK(is_near(t.scale, vec3{1.0f, 1.0f, 1.0f}, 1e-6f));

    // Чистый масштаб: диагональные элементы становятся масштабами.
    const trs_parts<float> s =
        decompose_trs(mat4::scaling(vec3{2.0f, 3.0f, 4.0f}));
    CHECK(is_near(s.position, vec3{0.0f, 0.0f, 0.0f}, 1e-6f));
    CHECK(same_rotation(s.rotation, quat::identity(), 1e-6f));
    CHECK(is_near(s.scale, vec3{2.0f, 3.0f, 4.0f}, 1e-6f));

    // Чистый поворот: масштаб единичный, перенос нулевой.
    const quat rot = quat::from_axis_angle(vec3{0.0f, 0.0f, 1.0f}, 0.9f);
    const trs_parts<float> r = decompose_trs(rot.to_matrix4());
    CHECK(is_near(r.position, vec3{0.0f, 0.0f, 0.0f}, 1e-6f));
    CHECK(same_rotation(r.rotation, rot, 1e-5f));
    CHECK(is_near(r.scale, vec3{1.0f, 1.0f, 1.0f}, 1e-6f));

    // Единичная матрица.
    const trs_parts<float> id = decompose_trs(mat4::identity());
    CHECK(is_near(id.position, vec3{0.0f, 0.0f, 0.0f}, 0.0f));
    CHECK(same_rotation(id.rotation, quat::identity(), 0.0f));
    CHECK(is_near(id.scale, vec3{1.0f, 1.0f, 1.0f}, 0.0f));

    // Structured Bindings: порядок полей перенос, поворот, масштаб.
    const mat4 m = trs(vec3{4.0f, 5.0f, 6.0f},
                       quat::from_axis_angle(vec3{1.0f, 0.0f, 0.0f}, 0.4f),
                       vec3{2.0f, 2.0f, 2.0f});
    const auto [p, q, sc] = decompose_trs(m);
    CHECK(is_near(p, vec3{4.0f, 5.0f, 6.0f}, 1e-5f));
    CHECK_NEAR(norm(q), 1.0f, 1e-5f);
    CHECK(is_near(sc, vec3{2.0f, 2.0f, 2.0f}, 1e-5f));
}

GREMMATH_TEST(transform_decompose_negative_scale) {
    const vec3 pos{1.0f, -2.0f, 3.0f};
    const quat rot = quat::from_axis_angle(vec3{1.0f, 2.0f, 3.0f}, 0.7f);

    // Отрицательный масштаб по X восстанавливается как есть.
    const vec3 scale_x{-2.0f, 3.0f, 4.0f};
    const mat4 m_x = trs(pos, rot, scale_x);
    const trs_parts<float> parts_x = decompose_trs(m_x);
    CHECK(is_near(parts_x.position, pos, 1e-4f));
    CHECK(is_near(parts_x.scale, scale_x, 1e-4f));
    CHECK(same_rotation(parts_x.rotation, rot, 1e-4f));
    CHECK(is_near(trs(parts_x.position, parts_x.rotation, parts_x.scale), m_x,
                  1e-4f));

    // Отражение только по Y: разложение относит минус к оси X и меняет
    // поворот, но собранная обратно матрица совпадает с исходной.
    const vec3 scale_y{2.0f, -3.0f, 4.0f};
    const mat4 m_y = trs(pos, rot, scale_y);
    CHECK_NEAR(determinant(m_y), -24.0f, 1e-3f);
    const trs_parts<float> parts_y = decompose_trs(m_y);
    CHECK(same_rotation(parts_y.rotation, rot, 1e-4f) == false);
    CHECK(is_near(parts_y.position, pos, 1e-4f));
    CHECK_NEAR(parts_y.scale.x, -2.0f, 1e-4f);
    CHECK_NEAR(parts_y.scale.y, 3.0f, 1e-4f);
    CHECK_NEAR(parts_y.scale.z, 4.0f, 1e-4f);
    // Матрица поворота после разложения всё ещё собственный поворот.
    CHECK_NEAR(determinant(parts_y.rotation.to_matrix3()), 1.0f, 1e-4f);
    CHECK(is_near(trs(parts_y.position, parts_y.rotation, parts_y.scale), m_y,
                  1e-4f));

    // Отражение по Z ведёт себя так же: минус уходит в X.
    const vec3 scale_z{2.0f, 3.0f, -4.0f};
    const mat4 m_z = trs(pos, rot, scale_z);
    const trs_parts<float> parts_z = decompose_trs(m_z);
    CHECK(is_near(trs(parts_z.position, parts_z.rotation, parts_z.scale), m_z,
                  1e-4f));

    // Все три оси отрицательные: определитель снова отрицательный, минус
    // остаётся один, и произведение всё равно восстанавливает матрицу.
    const vec3 scale_all{-2.0f, -3.0f, -4.0f};
    const mat4 m_all = trs(pos, rot, scale_all);
    const trs_parts<float> parts_all = decompose_trs(m_all);
    CHECK(is_near(trs(parts_all.position, parts_all.rotation, parts_all.scale),
                  m_all, 1e-4f));

    // Два отражения дают положительный определитель. Длины столбцов всегда
    // положительны, поэтому масштаб получается (2, 3, 4), а оба минуса
    // переходят в поворот (это поворот на 180 градусов вокруг Z).
    const vec3 scale_two{-2.0f, -3.0f, 4.0f};
    const mat4 m_two = trs(pos, rot, scale_two);
    CHECK_NEAR(determinant(m_two), 24.0f, 1e-3f);
    const trs_parts<float> parts_two = decompose_trs(m_two);
    CHECK(is_near(parts_two.scale, vec3{2.0f, 3.0f, 4.0f}, 1e-4f));
    CHECK_NEAR(determinant(parts_two.rotation.to_matrix3()), 1.0f, 1e-4f);
    CHECK(is_near(trs(parts_two.position, parts_two.rotation, parts_two.scale),
                  m_two, 1e-4f));
}

GREMMATH_TEST(transform_constexpr) {
    // trs и decompose_trs работают на этапе компиляции.
    constexpr mat4 m = trs(vec3{1.0f, 2.0f, 3.0f}, quat::identity(),
                           vec3{2.0f, 3.0f, 4.0f});
    static_assert(m[0][0] == 2.0f);
    static_assert(m[1][1] == 3.0f);
    static_assert(m[2][2] == 4.0f);
    static_assert(m[3][0] == 1.0f);
    static_assert(m[3][1] == 2.0f);
    static_assert(m[3][2] == 3.0f);
    static_assert(m[3][3] == 1.0f);

    constexpr trs_parts<float> parts =
        decompose_trs(trs(vec3{1.0f, 2.0f, 3.0f}, quat::identity(),
                          vec3{2.0f, 3.0f, 4.0f}));
    static_assert(parts.position.x == 1.0f);
    static_assert(parts.position.y == 2.0f);
    static_assert(parts.position.z == 3.0f);
    static_assert(parts.scale.x == 2.0f);
    static_assert(parts.scale.y == 3.0f);
    static_assert(parts.scale.z == 4.0f);
    static_assert(parts.rotation.w == 1.0f);
    static_assert(parts.rotation.x == 0.0f);

    // Constexpr-значение можно разложить и через Structured Bindings уже
    // в обычном коде: сами Structured Bindings в C++20 не могут быть
    // constexpr, но исходный объект constexpr.
    constexpr trs_parts<float> identity_parts =
        decompose_trs(mat4::identity());
    const auto [p, r, s] = identity_parts;
    CHECK(p.x == 0.0f && r.w == 1.0f && s.z == 1.0f);
}

GREMMATH_TEST(transform_double) {
    const dvec3 pos{1.5, -2.25, 3.125};
    const dvec3 scale{2.0, 0.5, 4.0};
    const dquat rot = dquat::from_axis_angle(dvec3{1.0, 2.0, 3.0}, 0.9);

    const dmat4 m = trs(pos, rot, scale);
    const dmat4 expected =
        dmat4::translation(pos) * rot.to_matrix4() * dmat4::scaling(scale);
    CHECK(is_near(m, expected, 1e-12));

    const trs_parts<double> parts = decompose_trs(m);
    CHECK(is_near(parts.position, pos, 1e-12));
    CHECK(is_near(parts.scale, scale, 1e-12));
    CHECK(is_near(parts.rotation.to_matrix3(), rot.to_matrix3(), 1e-12));
    CHECK(is_near(trs(parts.position, parts.rotation, parts.scale), m, 1e-12));

    // Точка на оси X: масштаб, поворот, перенос в double.
    const dvec3 p{1.0, 0.0, 0.0};
    const dvec3 expected_p = rot * (p * scale) + pos;
    CHECK(is_near(transform_point(m, p), expected_p, 1e-12));
}
