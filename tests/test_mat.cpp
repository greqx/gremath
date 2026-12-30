// gremath: тесты библиотеки.
// Copyright (c) 2026 Greg
// SPDX-License-Identifier: MIT
//
// Проверки модуля mat.hpp: хранение по столбцам, арифметика, умножение
// матриц и векторов, определитель, обратная матрица, матрицы переноса,
// масштаба и поворота, камера look_at, перспективная и ортографическая
// проекции.

#include "test_framework.hpp"

#include <gremath/mat.hpp>

#include <cmath>

using namespace gremath;

namespace {

constexpr float eps = 1e-5f;

// Проверка, что матрица близка к единичной с допуском tolerance.
template <typename M>
bool near_identity(const M& m, float tolerance) {
    const int n = M::size();
    for (int c = 0; c < n; ++c) {
        for (int r = 0; r < n; ++r) {
            const float expected = (c == r) ? 1.0f : 0.0f;
            if (!is_near(static_cast<float>(m[c][r]), expected, tolerance)) {
                return false;
            }
        }
    }
    return true;
}

// Верхний левый блок 3x3 матрицы 4x4: линейная часть преобразования
// без переноса.
mat3 upper3(const mat4& m) {
    mat3 r{};
    for (int c = 0; c < 3; ++c) {
        for (int row = 0; row < 3; ++row) {
            r[c][row] = m[c][row];
        }
    }
    return r;
}

} // namespace

GREMMATH_TEST(mat_basics_and_arithmetic) {
    // Матрица по умолчанию нулевая.
    const mat4 zero{};
    CHECK(zero == mat4::zero());
    for (int c = 0; c < 4; ++c) {
        for (int r = 0; r < 4; ++r) {
            CHECK(zero[c][r] == 0.0f);
        }
    }

    // Единичная матрица: единицы на диагонали, нули вне неё.
    const mat3 id = mat3::identity();
    for (int c = 0; c < 3; ++c) {
        for (int r = 0; r < 3; ++r) {
            CHECK(id[c][r] == (c == r ? 1.0f : 0.0f));
        }
    }
    static_assert(mat2::size() == 2);
    static_assert(mat3::size() == 3);
    static_assert(mat4::size() == 4);

    // Агрегатная инициализация перечисляет столбцы по порядку.
    const mat2 a{vec2{1.0f, 2.0f}, vec2{3.0f, 4.0f}};
    CHECK(a[0][0] == 1.0f);
    CHECK(a[0][1] == 2.0f);
    CHECK(a[1][0] == 3.0f);
    CHECK(a[1][1] == 4.0f);

    // Копия независима от оригинала.
    mat2 copy = a;
    copy[1][0] = 30.0f;
    CHECK(copy[1][0] == 30.0f);
    CHECK(a[1][0] == 3.0f);

    const mat2 b{vec2{5.0f, 6.0f}, vec2{7.0f, 8.0f}};
    CHECK((a + b) == (mat2{vec2{6.0f, 8.0f}, vec2{10.0f, 12.0f}}));
    CHECK((a - b) == (mat2{vec2{-4.0f, -4.0f}, vec2{-4.0f, -4.0f}}));
    CHECK((-a) == (mat2{vec2{-1.0f, -2.0f}, vec2{-3.0f, -4.0f}}));
    CHECK((a * 2.0f) == (mat2{vec2{2.0f, 4.0f}, vec2{6.0f, 8.0f}}));
    CHECK((2.0f * a) == (a * 2.0f));
    CHECK((a / 2.0f) == (mat2{vec2{0.5f, 1.0f}, vec2{1.5f, 2.0f}}));

    mat2 c = a;
    c += b;
    CHECK(c == a + b);
    c -= b;
    CHECK(c == a);
    c *= 2.0f;
    CHECK(c == a * 2.0f);
    c /= 2.0f;
    CHECK(c == a);

    // Умножение матриц: a = [[1,3],[2,4]], b = [[5,7],[6,8]],
    // a*b = [[23,31],[34,46]]. В хранении по столбцам это (23,34) и (31,46).
    const mat2 ab = a * b;
    CHECK(ab == (mat2{vec2{23.0f, 34.0f}, vec2{31.0f, 46.0f}}));
    CHECK((a * mat2::identity()) == a);
    CHECK((mat2::identity() * a) == a);
    // Порядок важен: b*a даёт другой результат.
    CHECK(!((b * a) == ab));
    // Ассоциативность на конкретном примере с единичной матрицей.
    CHECK(((a * b) * mat2::identity()) == (a * (b * mat2::identity())));
}

GREMMATH_TEST(mat_products_with_vectors) {
    // Столбцы a: (1,2,3), (4,5,6), (7,8,9).
    // a * (1,2,3) = (1,2,3) + (8,10,12) + (21,24,27) = (30,36,42).
    const mat3 a{vec3{1.0f, 2.0f, 3.0f}, vec3{4.0f, 5.0f, 6.0f},
                 vec3{7.0f, 8.0f, 9.0f}};
    const vec3 v{1.0f, 2.0f, 3.0f};
    CHECK(a * v == vec3{30.0f, 36.0f, 42.0f});

    // Единичная матрица не меняет вектор.
    CHECK(mat3::identity() * v == v);

    // Композиция: (A * B) * v равно A * (B * v).
    const mat4 t = mat4::translation(vec3{1.0f, 2.0f, 3.0f});
    const mat4 s = mat4::scaling(vec3{2.0f, 2.0f, 2.0f});
    const vec3 p{1.0f, 1.0f, 1.0f};

    // Сначала масштаб, потом перенос: 2p + t = (3, 4, 5).
    const vec3 scaled_then_moved = transform_point(t * s, p);
    CHECK(is_near(scaled_then_moved, vec3{3.0f, 4.0f, 5.0f}, eps));
    CHECK(is_near(scaled_then_moved, transform_point(t, transform_point(s, p)), eps));

    // Обратный порядок: сначала перенос, потом масштаб: 2(p + t) = (4, 6, 8).
    const vec3 moved_then_scaled = transform_point(s * t, p);
    CHECK(is_near(moved_then_scaled, vec3{4.0f, 6.0f, 8.0f}, eps));
    CHECK(!is_near(scaled_then_moved, moved_then_scaled, eps));

    // Умножение на матрицу 4x4 в однородных координатах.
    const vec4 hp = t * vec4{1.0f, 1.0f, 1.0f, 1.0f};
    CHECK(is_near(hp, vec4{2.0f, 3.0f, 4.0f, 1.0f}, eps));
}

GREMMATH_TEST(mat_determinant_and_inverse_2x2) {
    // a = [[1,3],[2,4]], определитель 1*4 - 3*2 = -2.
    const mat2 a{vec2{1.0f, 2.0f}, vec2{3.0f, 4.0f}};
    CHECK_NEAR(determinant(a), -2.0f, eps);

    // Проверки на этапе компиляции: определитель и обратная матрица 2x2
    // работают в constexpr.
    constexpr mat2 ca{vec2{1.0f, 2.0f}, vec2{3.0f, 4.0f}};
    static_assert(determinant(ca) == -2.0f);
    constexpr mat2 cinv = inverse(ca);
    static_assert(is_near(ca * cinv, mat2::identity(), 1e-5f));
    static_assert(is_near(cinv * ca, mat2::identity(), 1e-5f));

    // Транспонирование меняет столбцы и строки местами.
    const mat2 at = transpose(a);
    CHECK(at == (mat2{vec2{1.0f, 3.0f}, vec2{2.0f, 4.0f}}));
    CHECK(transpose(at) == a);
    CHECK_NEAR(determinant(at), determinant(a), eps);
    CHECK_NEAR(determinant(transpose(a)), determinant(a), eps);

    // Обратная матрица: 1/det * [[4, -3], [-2, 1]].
    const mat2 inv = inverse(a);
    CHECK(is_near(inv, mat2{vec2{-2.0f, 1.0f}, vec2{1.5f, -0.5f}}, eps));
    CHECK(is_near(a * inv, mat2::identity(), eps));
    CHECK(is_near(inv * a, mat2::identity(), eps));
    CHECK(is_near(transpose(a) * inv, mat2::identity(), eps) == false);

    // Определитель единичной матрицы равен единице, обратная к ней она сама.
    CHECK_NEAR(determinant(mat2::identity()), 1.0f, 0.0f);
    CHECK(inverse(mat2::identity()) == mat2::identity());

    // Обратная к диагональной матрице делит элементы на диагональ.
    const mat3 diag{vec3{2.0f, 0.0f, 0.0f}, vec3{0.0f, 4.0f, 0.0f},
                    vec3{0.0f, 0.0f, 5.0f}};
    CHECK_NEAR(determinant(diag), 40.0f, eps);
    const mat3 diag_inv = inverse(diag);
    CHECK(is_near(diag_inv, mat3{vec3{0.5f, 0.0f, 0.0f},
                                 vec3{0.0f, 0.25f, 0.0f},
                                 vec3{0.0f, 0.0f, 0.2f}},
                  eps));
}

GREMMATH_TEST(mat_inverse_3x3_and_4x4) {
    // Несимметричная матрица 3x3 с определителем 1:
    // строки [[1,2,3],[0,1,4],[5,6,0]], столбцы (1,0,5), (2,1,6), (3,4,0).
    const mat3 a{vec3{1.0f, 0.0f, 5.0f}, vec3{2.0f, 1.0f, 6.0f},
                 vec3{3.0f, 4.0f, 0.0f}};
    CHECK_NEAR(determinant(a), 1.0f, eps);
    const mat3 a_inv = inverse(a);
    CHECK(near_identity(a * a_inv, 1e-4f));
    CHECK(near_identity(a_inv * a, 1e-4f));

    // Матрица поворота: определитель 1, транспонирование совпадает с обратной.
    const mat3 r = mat3::rotation_z(0.7f) * mat3::rotation_x(-0.4f);
    CHECK_NEAR(determinant(r), 1.0f, eps);
    CHECK(is_near(transpose(r), inverse(r), 1e-4f));
    CHECK(near_identity(r * transpose(r), 1e-4f));

    // Поворот с масштабом: определитель равен произведению масштабов.
    const mat3 rs = mat3::rotation_z(0.7f) * mat3::scaling(vec3{2.0f, 3.0f, 4.0f}) *
                    mat3::rotation_x(-0.4f);
    CHECK_NEAR(determinant(rs), 24.0f, 1e-3f);
    const mat3 rs_inv = inverse(rs);
    CHECK(near_identity(rs * rs_inv, 1e-4f));
    CHECK(near_identity(rs_inv * rs, 1e-4f));

    // Аффинная матрица 4x4: перенос, поворот, неравномерный масштаб.
    const vec3 pos{1.0f, -2.0f, 3.0f};
    const vec3 scl{2.0f, 0.5f, 4.0f};
    const mat4 aff = mat4::translation(pos) *
                     mat4::rotation(vec3{1.0f, 2.0f, 3.0f}, 0.9f) *
                     mat4::scaling(scl);
    // Перенос не меняет определитель, поворот даёт 1, масштаб даёт 2*0.5*4 = 4.
    CHECK_NEAR(determinant(aff), 4.0f, 1e-3f);
    const mat4 aff_inv = inverse(aff);
    CHECK(near_identity(aff * aff_inv, 1e-4f));
    CHECK(near_identity(aff_inv * aff, 1e-4f));

    // Обратная матрица возвращает точку на место.
    const vec3 p{0.25f, -1.5f, 7.0f};
    CHECK(is_near(transform_point(aff_inv, transform_point(aff, p)), p, 1e-3f));

    // Общая несимметричная матрица 4x4: проверяем формулы алгебраических
    // дополнений без опоры на геометрический смысл.
    // Столбцы: (1,2,3,4), (0,1,4,2), (5,2,1,0), (1,0,2,1).
    const mat4 g{vec4{1.0f, 2.0f, 3.0f, 4.0f}, vec4{0.0f, 1.0f, 4.0f, 2.0f},
                 vec4{5.0f, 2.0f, 1.0f, 0.0f}, vec4{1.0f, 0.0f, 2.0f, 1.0f}};
    CHECK(std::fabs(determinant(g)) > 1e-3f);
    const mat4 g_inv = inverse(g);
    CHECK(near_identity(g * g_inv, 1e-4f));
    CHECK(near_identity(g_inv * g, 1e-4f));

    // Определитель произведения равен произведению определителей.
    CHECK_NEAR(determinant(a * rs), determinant(a) * determinant(rs), 1e-3f);
}

GREMMATH_TEST(mat_scaling_and_rotation) {
    // Перенос 4x4: последний столбец содержит вектор переноса.
    const mat4 t = mat4::translation(vec3{1.0f, 2.0f, 3.0f});
    CHECK(t == (mat4{vec4{1.0f, 0.0f, 0.0f, 0.0f},
                     vec4{0.0f, 1.0f, 0.0f, 0.0f},
                     vec4{0.0f, 0.0f, 1.0f, 0.0f},
                     vec4{1.0f, 2.0f, 3.0f, 1.0f}}));
    CHECK(is_near(transform_point(t, vec3{4.0f, 5.0f, 6.0f}),
                  vec3{5.0f, 7.0f, 9.0f}, eps));
    CHECK(is_near(transform_direction(t, vec3{4.0f, 5.0f, 6.0f}),
                  vec3{4.0f, 5.0f, 6.0f}, eps));

    // Масштаб 4x4 не меняет w.
    const mat4 s = mat4::scaling(vec3{2.0f, 3.0f, 4.0f});
    CHECK(s == (mat4{vec4{2.0f, 0.0f, 0.0f, 0.0f},
                     vec4{0.0f, 3.0f, 0.0f, 0.0f},
                     vec4{0.0f, 0.0f, 4.0f, 0.0f},
                     vec4{0.0f, 0.0f, 0.0f, 1.0f}}));
    CHECK(is_near(transform_point(s, vec3{1.0f, 1.0f, 1.0f}),
                  vec3{2.0f, 3.0f, 4.0f}, eps));

    // Масштаб 2x2 и 3x3.
    const mat2 s2 = mat2::scaling(vec2{2.0f, 3.0f});
    CHECK(s2 * vec2{4.0f, 5.0f} == vec2{8.0f, 15.0f});
    const mat3 s3 = mat3::scaling(vec3{2.0f, 3.0f, 4.0f});
    CHECK(s3 * vec3{1.0f, 1.0f, 1.0f} == vec3{2.0f, 3.0f, 4.0f});

    // Повороты на 90 градусов вокруг осей: проверяем, куда переходят
    // базисные векторы. Косинус 90 градусов во float равен небольшому
    // числу, поэтому сравнение с допуском.
    const float h = half_pi;

    const mat4 rx = mat4::rotation_x(h);
    CHECK(is_near(transform_direction(rx, vec3{1.0f, 0.0f, 0.0f}),
                  vec3{1.0f, 0.0f, 0.0f}, eps));
    CHECK(is_near(transform_direction(rx, vec3{0.0f, 1.0f, 0.0f}),
                  vec3{0.0f, 0.0f, 1.0f}, eps));
    CHECK(is_near(transform_direction(rx, vec3{0.0f, 0.0f, 1.0f}),
                  vec3{0.0f, -1.0f, 0.0f}, eps));

    const mat3 ry = mat3::rotation_y(h);
    CHECK(is_near(ry * vec3{1.0f, 0.0f, 0.0f}, vec3{0.0f, 0.0f, -1.0f}, eps));
    CHECK(is_near(ry * vec3{0.0f, 1.0f, 0.0f}, vec3{0.0f, 1.0f, 0.0f}, eps));
    CHECK(is_near(ry * vec3{0.0f, 0.0f, 1.0f}, vec3{1.0f, 0.0f, 0.0f}, eps));

    const mat4 rz = mat4::rotation_z(h);
    CHECK(is_near(transform_direction(rz, vec3{1.0f, 0.0f, 0.0f}),
                  vec3{0.0f, 1.0f, 0.0f}, eps));
    CHECK(is_near(transform_direction(rz, vec3{0.0f, 1.0f, 0.0f}),
                  vec3{-1.0f, 0.0f, 0.0f}, eps));
    CHECK(is_near(transform_direction(rz, vec3{0.0f, 0.0f, 1.0f}),
                  vec3{0.0f, 0.0f, 1.0f}, eps));

    // Двумерный поворот против часовой стрелки.
    const mat2 r2 = mat2::rotation(h);
    CHECK(is_near(r2 * vec2{1.0f, 0.0f}, vec2{0.0f, 1.0f}, eps));
    CHECK(is_near(r2 * vec2{0.0f, 1.0f}, vec2{-1.0f, 0.0f}, eps));

    // Поворот на 120 градусов вокруг диагональной оси (1, 1, 1) циклически
    // переставляет оси: X переходит в Y, Y в Z, Z в X.
    const mat3 diag = mat3::rotation(vec3{1.0f, 1.0f, 1.0f}, tau / 3.0f);
    CHECK(is_near(diag * vec3{1.0f, 0.0f, 0.0f}, vec3{0.0f, 1.0f, 0.0f}, eps));
    CHECK(is_near(diag * vec3{0.0f, 1.0f, 0.0f}, vec3{0.0f, 0.0f, 1.0f}, eps));
    CHECK(is_near(diag * vec3{0.0f, 0.0f, 1.0f}, vec3{1.0f, 0.0f, 0.0f}, eps));

    // Ось не обязана быть единичной, функция нормализует её сама.
    const mat3 scaled_axis = mat3::rotation(vec3{0.0f, 5.0f, 0.0f}, 0.3f);
    CHECK(is_near(scaled_axis, mat3::rotation_y(0.3f), eps));
    // Нулевая ось даёт единичную матрицу.
    CHECK(mat3::rotation(vec3{0.0f, 0.0f, 0.0f}, 1.234f) == mat3::identity());

    // Матрицы поворотов ортогональны: R^T * R = I, определитель равен 1.
    const mat3 r = mat3::rotation(vec3{1.0f, 2.0f, 3.0f}, 0.913f);
    CHECK(near_identity(transpose(r) * r, eps));
    CHECK_NEAR(determinant(r), 1.0f, eps);
}

GREMMATH_TEST(mat_look_at) {
    // Камера в начале координат смотрит вдоль -Z: матрица вида единичная.
    const mat4 identity_view =
        mat4::look_at(vec3{0.0f, 0.0f, 0.0f}, vec3{0.0f, 0.0f, -1.0f},
                      vec3{0.0f, 1.0f, 0.0f});
    CHECK(is_near(identity_view, mat4::identity(), 1e-6f));

    const vec3 eye{0.0f, 2.0f, 5.0f};
    const vec3 target{0.0f, 0.0f, 0.0f};
    const vec3 up{0.0f, 1.0f, 0.0f};
    const mat4 view = mat4::look_at(eye, target, up);

    // Камера переходит в начало координат.
    CHECK(is_near(transform_point(view, eye), vec3{0.0f, 0.0f, 0.0f}, eps));
    // Цель оказывается на оси -Z на расстоянии до неё.
    const vec3 target_in_view = transform_point(view, target);
    CHECK_NEAR(target_in_view.x, 0.0f, eps);
    CHECK_NEAR(target_in_view.y, 0.0f, eps);
    CHECK_NEAR(target_in_view.z, -distance(eye, target), 1e-4f);
    // Направление взгляда в пространстве вида смотрит вдоль -Z.
    const vec3 forward = normalize(target - eye);
    CHECK(is_near(transform_direction(view, forward), vec3{0.0f, 0.0f, -1.0f},
                  eps));

    // Для этой симметричной расстановки мировая ось X совпадает с правой
    // осью камеры: точка правее цели остаётся правее и в пространстве вида.
    const vec3 right_point = transform_point(view, target + vec3{1.0f, 0.0f, 0.0f});
    CHECK(right_point.x > 0.0f);
    CHECK_NEAR(right_point.y, 0.0f, eps);

    // Линейная часть матрицы вида это поворот: ортогональна и с единичным
    // определителем.
    const mat3 rot = upper3(view);
    CHECK(near_identity(transpose(rot) * rot, eps));
    CHECK_NEAR(determinant(rot), 1.0f, eps);

    // Последняя строка матрицы вида остаётся (0, 0, 0, 1).
    CHECK(view[0][3] == 0.0f);
    CHECK(view[1][3] == 0.0f);
    CHECK(view[2][3] == 0.0f);
    CHECK(view[3][3] == 1.0f);
}

GREMMATH_TEST(mat_perspective_projection) {
    const float fovy = radians(60.0f);
    const float aspect = 16.0f / 9.0f;
    const float near_plane = 0.5f;
    const float far_plane = 50.0f;

    // Диапазон [0, 1]: ближняя плоскость даёт 0, дальняя 1.
    const mat4 p = mat4::perspective(fovy, aspect, near_plane, far_plane);
    CHECK_NEAR(project_point(p, vec3{0.0f, 0.0f, -near_plane}).z, 0.0f, eps);
    CHECK_NEAR(project_point(p, vec3{0.0f, 0.0f, -far_plane}).z, 1.0f, eps);

    // Точка на ближней плоскости ровно на краю пирамиды по вертикали
    // и горизонтали попадает в (1, 1) нормализованных координат.
    const float y_edge = near_plane * std::tan(fovy / 2.0f);
    const float x_edge = y_edge * aspect;
    const vec3 corner = project_point(p, vec3{x_edge, y_edge, -near_plane});
    CHECK(is_near(corner, vec3{1.0f, 1.0f, 0.0f}, 1e-4f));

    // Центр кадра остаётся в (0, 0) на любой глубине.
    const vec3 mid = project_point(p, vec3{0.0f, 0.0f, -10.0f});
    CHECK_NEAR(mid.x, 0.0f, eps);
    CHECK_NEAR(mid.y, 0.0f, eps);
    // Глубина перспективной проекции нелинейна: после деления на w = -z
    // получаем far * (d - near) / (d * (far - near)), где d = -z = 10.
    const float d = 10.0f;
    CHECK_NEAR(mid.z,
               (far_plane * (d - near_plane)) / (d * (far_plane - near_plane)),
               1e-5f);
    CHECK_NEAR(mid.z, 475.0f / 495.0f, 1e-5f);
    // Глубина растёт монотонно: более далёкая точка имеет большую z.
    CHECK(project_point(p, vec3{0.0f, 0.0f, -2.0f}).z <
          project_point(p, vec3{0.0f, 0.0f, -20.0f}).z);

    // Вариант для OpenGL: глубина в [-1, 1].
    const mat4 pg = mat4::perspective_gl(fovy, aspect, near_plane, far_plane);
    CHECK_NEAR(project_point(pg, vec3{0.0f, 0.0f, -near_plane}).z, -1.0f, eps);
    CHECK_NEAR(project_point(pg, vec3{0.0f, 0.0f, -far_plane}).z, 1.0f, eps);
    const vec3 gl_corner = project_point(pg, vec3{x_edge, y_edge, -near_plane});
    CHECK(is_near(gl_corner, vec3{1.0f, 1.0f, -1.0f}, 1e-4f));

    // Боковые компоненты у обоих вариантов одинаковые.
    const vec3 p_side = project_point(p, vec3{1.0f, 0.0f, -5.0f});
    const vec3 pg_side = project_point(pg, vec3{1.0f, 0.0f, -5.0f});
    CHECK_NEAR(p_side.x, pg_side.x, eps);
    CHECK_NEAR(p_side.y, pg_side.y, eps);
}

GREMMATH_TEST(mat_ortho_projection) {
    const float left = -2.0f;
    const float right = 3.0f;
    const float bottom = -1.0f;
    const float top = 4.0f;
    const float near_plane = 0.5f;
    const float far_plane = 10.0f;

    // Диапазон [0, 1].
    const mat4 o = mat4::ortho(left, right, bottom, top, near_plane, far_plane);
    CHECK(is_near(project_point(o, vec3{left, bottom, -near_plane}),
                  vec3{-1.0f, -1.0f, 0.0f}, eps));
    CHECK(is_near(project_point(o, vec3{right, top, -far_plane}),
                  vec3{1.0f, 1.0f, 1.0f}, eps));

    // Середина области даёт (0, 0, 0.5).
    const vec3 center = project_point(o, vec3{0.5f, 1.5f, -5.25f});
    CHECK(is_near(center, vec3{0.0f, 0.0f, 0.5f}, eps));

    // Ортографическая проекция линейна: середина отрезка переходит
    // в середину отрезка между образами концов.
    const vec3 a = project_point(o, vec3{left, bottom, -near_plane});
    const vec3 b = project_point(o, vec3{right, top, -far_plane});
    CHECK(is_near(center, (a + b) * 0.5f, eps));

    // Диапазон [-1, 1] для OpenGL.
    const mat4 og =
        mat4::ortho_gl(left, right, bottom, top, near_plane, far_plane);
    CHECK(is_near(project_point(og, vec3{left, bottom, -near_plane}),
                  vec3{-1.0f, -1.0f, -1.0f}, eps));
    CHECK(is_near(project_point(og, vec3{right, top, -far_plane}),
                  vec3{1.0f, 1.0f, 1.0f}, eps));
    CHECK(is_near(project_point(og, vec3{0.5f, 1.5f, -5.25f}),
                  vec3{0.0f, 0.0f, 0.0f}, eps));

    // Боковые координаты у обоих вариантов совпадают.
    const vec3 a_gl = project_point(og, vec3{left, bottom, -near_plane});
    CHECK_NEAR(a.x, a_gl.x, eps);
    CHECK_NEAR(a.y, a_gl.y, eps);
}

GREMMATH_TEST(mat_point_and_direction_helpers) {
    // Матрица: сдвиг на (10, 0, 0), затем поворот на 90 градусов вокруг Z.
    // Точка (1, 0, 0) сначала сдвигается в (11, 0, 0), затем поворачивается
    // в (0, 11, 0). Направление (1, 0, 0) только поворачивается: (0, 1, 0).
    const mat4 m = mat4::rotation_z(half_pi) * mat4::translation(vec3{10.0f, 0.0f, 0.0f});
    CHECK(is_near(transform_point(m, vec3{1.0f, 0.0f, 0.0f}),
                  vec3{0.0f, 11.0f, 0.0f}, 1e-4f));
    CHECK(is_near(transform_direction(m, vec3{1.0f, 0.0f, 0.0f}),
                  vec3{0.0f, 1.0f, 0.0f}, 1e-4f));

    // project_point делит на w. Для обычной аффинной матрицы w = 1,
    // поэтому результат совпадает с transform_point.
    const mat4 aff = mat4::translation(vec3{1.0f, 2.0f, 3.0f}) *
                     mat4::rotation_y(0.4f) * mat4::scaling(vec3{2.0f, 3.0f, 4.0f});
    const vec3 p{0.5f, -2.0f, 1.5f};
    CHECK(is_near(project_point(aff, p), transform_point(aff, p), eps));

    // Для перспективной матрицы w не равна единице, и project_point
    // выполняет деление. Точка на оси взгляда остаётся в центре кадра.
    const mat4 proj = mat4::perspective(radians(70.0f), 1.5f, 0.1f, 100.0f);
    const vec3 ndc = project_point(proj, vec3{0.0f, 0.0f, -5.0f});
    CHECK_NEAR(ndc.x, 0.0f, eps);
    CHECK_NEAR(ndc.y, 0.0f, eps);
    CHECK(ndc.z > 0.0f && ndc.z < 1.0f);

    // Проверка is_near для матриц: одинаковые матрицы близки, отличие
    // в одном элементе ловится.
    CHECK(is_near(aff, aff, 0.0f));
    mat4 changed = aff;
    changed[1][2] += 0.01f;
    CHECK(!is_near(aff, changed, 1e-4f));
    CHECK(is_near(aff, changed, 0.02f));
}
