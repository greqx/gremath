// gremath: тесты библиотеки.
// Copyright (c) 2026 Greg
// SPDX-License-Identifier: MIT
//
// Проверки модуля vec.hpp: устройство векторов, арифметика, скалярное
// и векторное произведения, длина, нормализация, интерполяция,
// покомпонентные операции, отражение, преломление и проекция.

#include "test_framework.hpp"

#include <gremath/vec.hpp>

using namespace gremath;

namespace {

constexpr float eps = 1e-5f;

} // namespace

GREMMATH_TEST(vec_basics) {
    // Вектор по умолчанию заполнен нулями.
    const vec3 zero{};
    CHECK(zero.x == 0.0f);
    CHECK(zero.y == 0.0f);
    CHECK(zero.z == 0.0f);

    vec3 v{1.0f, 2.0f, 3.0f};
    CHECK(v.x == 1.0f && v.y == 2.0f && v.z == 3.0f);

    // Доступ по индексу работает на чтение и на запись.
    CHECK(v[0] == 1.0f);
    CHECK(v[1] == 2.0f);
    CHECK(v[2] == 3.0f);
    v[1] = 20.0f;
    CHECK(v.y == 20.0f);

    const vec3 cv{4.0f, 5.0f, 6.0f};
    CHECK(cv[0] == 4.0f);
    CHECK(cv[2] == 6.0f);

    // Размерность доступна как статическая функция.
    static_assert(vec2::size() == 2);
    static_assert(vec3::size() == 3);
    static_assert(vec4::size() == 4);

    // Четвёртая компонента и инициализация через круглые скобки.
    vec4 h{1.0f, 2.0f, 3.0f, 4.0f};
    CHECK(h.x == 1.0f && h.y == 2.0f && h.z == 3.0f && h.w == 4.0f);
    CHECK(h[3] == 4.0f);
    const vec2 p(3.0f, 4.0f);
    CHECK(p.x == 3.0f && p.y == 4.0f);

    // double-версия хранит double, а не float.
    const dvec3 d{1.0, 2.0, 3.0};
    static_assert(sizeof(d) == 3 * sizeof(double));
    CHECK_NEAR(length(d), 3.7416573867739413, 1e-12);
}

GREMMATH_TEST(vec_arithmetic) {
    const vec3 a{1.0f, 2.0f, 3.0f};
    const vec3 b{4.0f, -5.0f, 6.0f};

    CHECK(is_near(a + b, vec3{5.0f, -3.0f, 9.0f}, eps));
    CHECK(is_near(a - b, vec3{-3.0f, 7.0f, -3.0f}, eps));
    CHECK(is_near(-a, vec3{-1.0f, -2.0f, -3.0f}, eps));

    // Умножение на скаляр слева и справа даёт одинаковый результат.
    CHECK(is_near(a * 2.0f, vec3{2.0f, 4.0f, 6.0f}, eps));
    CHECK(is_near(2.0f * a, vec3{2.0f, 4.0f, 6.0f}, eps));
    CHECK(is_near(a / 2.0f, vec3{0.5f, 1.0f, 1.5f}, eps));

    // Умножение векторов покомпонентное, а не скалярное.
    CHECK(is_near(a * b, vec3{4.0f, -10.0f, 18.0f}, eps));
    CHECK(is_near(a / b, vec3{0.25f, -0.4f, 0.5f}, eps));

    // Составные операторы.
    vec3 c = a;
    c += b;
    CHECK(c == a + b);
    c -= b;
    CHECK(c == a);
    c *= 2.0f;
    CHECK(is_near(c, a * 2.0f, eps));
    c /= 2.0f;
    CHECK(is_near(c, a, eps));
    c *= b;
    CHECK(is_near(c, a * b, eps));
    c /= b;
    CHECK(is_near(c, a, eps));

    // Сравнение.
    CHECK(a == vec3{1.0f, 2.0f, 3.0f});
    CHECK(!(a == b));
    CHECK(a != b);

    // Шаблон работает и с целыми числами.
    const vec<int, 2> i1{3, 4};
    const vec<int, 2> i2{1, 1};
    CHECK((i1 + i2) == (vec<int, 2>{4, 5}));
    CHECK(dot(i1, i1) == 25);
}

GREMMATH_TEST(vec_dot_and_cross) {
    constexpr vec3 a{1.0f, 2.0f, 3.0f};
    constexpr vec3 b{4.0f, 5.0f, 6.0f};

    // 1*4 + 2*5 + 3*6 = 32, вычисляется на этапе компиляции.
    static_assert(dot(a, b) == 32.0f);
    static_assert(dot(a, a) == 14.0f);
    CHECK(dot(a, b) == 32.0f);

    // Перпендикулярные векторы дают ноль.
    CHECK(dot(vec3{1.0f, 0.0f, 0.0f}, vec3{0.0f, 1.0f, 0.0f}) == 0.0f);
    CHECK(dot(vec3{1.0f, 2.0f, 3.0f}, vec3{2.0f, -1.0f, 0.0f}) == 0.0f);

    // Симметрия скалярного произведения.
    CHECK_NEAR(dot(a, b), dot(b, a), 0.0f);

    // Векторное произведение единичных осей по правилу правой руки.
    const vec3 x{1.0f, 0.0f, 0.0f};
    const vec3 y{0.0f, 1.0f, 0.0f};
    const vec3 z{0.0f, 0.0f, 1.0f};
    CHECK(cross(x, y) == z);
    CHECK(cross(y, z) == x);
    CHECK(cross(z, x) == y);
    CHECK(cross(y, x) == -z);
    CHECK(cross(x, x) == vec3{0.0f, 0.0f, 0.0f});

    // Антикоммутативность и перпендикулярность результата обоим аргументам.
    const vec3 c = cross(a, b);
    CHECK(is_near(c, -cross(b, a), eps));
    CHECK_NEAR(dot(c, a), 0.0f, eps);
    CHECK_NEAR(dot(c, b), 0.0f, eps);
    // (1,2,3) x (4,5,6): (2*6 - 3*5, 3*4 - 1*6, 1*5 - 2*4) = (-3, 6, -3).
    CHECK(is_near(c, vec3{-3.0f, 6.0f, -3.0f}, eps));

    // Двумерное псевдоскалярное произведение: знак показывает направление
    // поворота от первого вектора ко второму.
    CHECK(cross(vec2{1.0f, 0.0f}, vec2{0.0f, 1.0f}) == 1.0f);
    CHECK(cross(vec2{0.0f, 1.0f}, vec2{1.0f, 0.0f}) == -1.0f);
    CHECK(cross(vec2{2.0f, 0.0f}, vec2{4.0f, 0.0f}) == 0.0f);
    CHECK(cross(vec2{2.0f, 0.0f}, vec2{0.0f, 3.0f}) == 6.0f);
}

GREMMATH_TEST(vec_length_and_normalize) {
    // Тройка 3, 4, 0 даёт классический треугольник с гипотенузой 5.
    constexpr vec3 v{3.0f, 4.0f, 0.0f};
    static_assert(length_sq(v) == 25.0f);

    // length работает в constexpr: проверяем корень, вычисленный во время
    // компиляции, с небольшим запасом на округление.
    constexpr float len = length(v);
    static_assert(len > 4.999f && len < 5.001f);
    CHECK_NEAR(len, 5.0f, eps);
    CHECK_NEAR(length(vec3{1.0f, 2.0f, 2.0f}), 3.0f, eps);

    // Расстояние между точками.
    CHECK_NEAR(distance(vec3{1.0f, 1.0f, 0.0f}, vec3{4.0f, 5.0f, 0.0f}), 5.0f,
               eps);
    CHECK_NEAR(distance(vec2{1.0f, 2.0f}, vec2{1.0f, 2.0f}), 0.0f, 0.0f);

    // Нормализация сохраняет направление и даёт единичную длину.
    const vec3 n = normalize(v);
    CHECK_NEAR(length(n), 1.0f, eps);
    CHECK(is_near(n, vec3{0.6f, 0.8f, 0.0f}, eps));
    CHECK_NEAR(dot(n, v), 5.0f, eps);

    const dvec2 nd = normalize(dvec2{3.0, 4.0});
    CHECK_NEAR(length(nd), 1.0, 1e-12);
    CHECK_NEAR(nd.x, 0.6, 1e-12);
    CHECK_NEAR(nd.y, 0.8, 1e-12);

    // Нулевой вектор нормализовать нельзя: получается NaN. Проверяем,
    // что длина нулевого вектора хотя бы считается корректно.
    CHECK(length(vec3{}) == 0.0f);
    CHECK_NEAR(length_sq(vec3{}), 0.0f, 0.0f);
}

GREMMATH_TEST(vec_lerp_and_componentwise) {
    const vec2 a{0.0f, 10.0f};
    const vec2 b{10.0f, 20.0f};
    CHECK(is_near(lerp(a, b, 0.0f), a, eps));
    CHECK(is_near(lerp(a, b, 1.0f), b, eps));
    CHECK(is_near(lerp(a, b, 0.25f), vec2{2.5f, 12.5f}, eps));
    CHECK(is_near(lerp(a, b, 2.0f), vec2{20.0f, 30.0f}, eps));

    const vec3 p{1.0f, 5.0f, -3.0f};
    const vec3 q{4.0f, 2.0f, 0.0f};
    CHECK(min(p, q) == vec3{1.0f, 2.0f, -3.0f});
    CHECK(max(p, q) == vec3{4.0f, 5.0f, 0.0f});
    CHECK(abs(vec3{-1.0f, 2.0f, -3.0f}) == vec3{1.0f, 2.0f, 3.0f});
    CHECK(abs(vec3{0.0f, -0.0f, 5.0f}) == vec3{0.0f, 0.0f, 5.0f});

    // Ограничение общим отрезком и отдельными границами по компонентам.
    CHECK(clamp(vec3{-1.0f, 0.5f, 2.0f}, 0.0f, 1.0f) ==
          vec3{0.0f, 0.5f, 1.0f});
    CHECK(clamp(vec3{-1.0f, 0.5f, 2.0f}, vec3{0.0f, 0.0f, 0.0f},
                vec3{1.0f, 1.0f, 1.0f}) == vec3{0.0f, 0.5f, 1.0f});
    CHECK(clamp(vec2{5.0f, -5.0f}, vec2{0.0f, 1.0f}, vec2{2.0f, 3.0f}) ==
          vec2{2.0f, 1.0f});

    // Векторная проверка близости.
    CHECK(is_near(vec3{1.0f, 2.0f, 3.0f}, vec3{1.000001f, 2.0f, 3.0f}, 1e-5f));
    CHECK(!is_near(vec3{1.0f, 2.0f, 3.0f}, vec3{1.0f, 2.1f, 3.0f}, 1e-5f));
    CHECK(is_near(vec4{1.0f, 2.0f, 3.0f, 4.0f},
                  vec4{1.0f, 2.0f, 3.0f, 4.0f}, 0.0f));
}

GREMMATH_TEST(vec_reflect_refract_project) {
    // Отражение вектора (1, -1, 0) от горизонтальной плоскости даёт (1, 1, 0).
    const vec3 reflected = reflect(vec3{1.0f, -1.0f, 0.0f}, vec3{0.0f, 1.0f, 0.0f});
    CHECK(is_near(reflected, vec3{1.0f, 1.0f, 0.0f}, eps));

    // Длина сохраняется, нормальная компонента меняет знак.
    const vec3 v{2.0f, -3.0f, 1.0f};
    const vec3 n = normalize(vec3{1.0f, 2.0f, -1.0f});
    const vec3 r = reflect(v, n);
    CHECK_NEAR(length(r), length(v), eps);
    CHECK_NEAR(dot(r, n), -dot(v, n), eps);

    // Нормальное падение на границу сред не меняет направление.
    const vec3 straight = refract(vec3{0.0f, -1.0f, 0.0f}, vec3{0.0f, 1.0f, 0.0f}, 0.5f);
    CHECK(is_near(straight, vec3{0.0f, -1.0f, 0.0f}, eps));

    // Наклонное падение: длина остаётся единичной, поперечная компонента
    // убывает пропорционально eta. Для 45 градусов и eta = 0.5 получаем
    // x = 0.5 * sqrt(2) / 2 = 0.3535534.
    const vec3 oblique = normalize(vec3{1.0f, -1.0f, 0.0f});
    const vec3 refracted = refract(oblique, vec3{0.0f, 1.0f, 0.0f}, 0.5f);
    CHECK_NEAR(length(refracted), 1.0f, eps);
    CHECK_NEAR(refracted.x, 0.3535534f, eps);
    CHECK(refracted.y < 0.0f);

    // Полное внутреннее отражение: при большом eta подкоренное выражение
    // отрицательно, функция возвращает нулевой вектор.
    const vec3 tir = refract(vec3{1.0f, -0.2f, 0.0f}, vec3{0.0f, 1.0f, 0.0f}, 2.0f);
    CHECK(tir == vec3{0.0f, 0.0f, 0.0f});

    // Проекция и ортогональная составляющая.
    const vec3 p{3.0f, 4.0f, 0.0f};
    CHECK(is_near(project(p, vec3{1.0f, 0.0f, 0.0f}), vec3{3.0f, 0.0f, 0.0f}, eps));
    CHECK(is_near(reject(p, vec3{1.0f, 0.0f, 0.0f}), vec3{0.0f, 4.0f, 0.0f}, eps));

    // Ненулевой вектор, на который проецируем, не обязан быть единичным.
    const vec3 along{2.0f, 0.0f, 0.0f};
    CHECK(is_near(project(p, along), vec3{3.0f, 0.0f, 0.0f}, eps));
    CHECK(is_near(reject(p, along), vec3{0.0f, 4.0f, 0.0f}, eps));

    // Сумма проекции и ортогональной части равна исходному вектору,
    // а их скалярное произведение равно нулю.
    const vec3 onto{1.0f, 2.0f, 2.0f};
    const vec3 pr = project(p, onto);
    const vec3 rj = reject(p, onto);
    CHECK(is_near(pr + rj, p, eps));
    CHECK_NEAR(dot(pr, rj), 0.0f, eps);
    CHECK_NEAR(dot(rj, onto), 0.0f, eps);
}
