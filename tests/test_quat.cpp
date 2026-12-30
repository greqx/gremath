// gremath: тесты библиотеки.
// Copyright (c) 2026 Greg
// SPDX-License-Identifier: MIT
//
// Проверки модуля quat.hpp: единичный кватернион, поворот вокруг оси, углы
// Эйлера, связь с матрицами, вращение векторов, умножение, норма, обратный
// кватернион, интерполяция nlerp и slerp, look_rotation и double-вариант.

#include "test_framework.hpp"

#include <gremath/quat.hpp>

#include <cmath>

using namespace gremath;

namespace {

constexpr float eps = 1e-5f;

// Два кватерниона задают один поворот, если q1 = q2 или q1 = -q2.
// Сравниваем матрицы поворота: так проверка не зависит от знака.
bool same_rotation(const quat& a, const quat& b, float tolerance) {
    return is_near(a.to_matrix3(), b.to_matrix3(), tolerance);
}

// Угол поворота кватерниона в радианах, в пределах [0, pi].
float rotation_angle(const quat& q) {
    const float w = clamp(q.w, -1.0f, 1.0f);
    return 2.0f * std::acos(w);
}

} // namespace

GREMMATH_TEST(quat_basics) {
    // По умолчанию кватернион единичный.
    const quat q{};
    CHECK(q.x == 0.0f);
    CHECK(q.y == 0.0f);
    CHECK(q.z == 0.0f);
    CHECK(q.w == 1.0f);
    CHECK(q == quat::identity());
    CHECK(q == quat_t<float>{});

    // Доступ по индексу: 0 это x, 1 это y, 2 это z, 3 это w.
    quat p{1.0f, 2.0f, 3.0f, 4.0f};
    CHECK(p[0] == 1.0f);
    CHECK(p[1] == 2.0f);
    CHECK(p[2] == 3.0f);
    CHECK(p[3] == 4.0f);
    p[2] = 30.0f;
    CHECK(p.z == 30.0f);
    const quat cp = p;
    CHECK(cp[2] == 30.0f);
    static_assert(quat::size() == 4);

    // Агрегатная инициализация с четырьмя компонентами.
    CHECK(p.x == 1.0f && p.y == 2.0f && p.z == 30.0f && p.w == 4.0f);

    // double-вариант.
    static_assert(sizeof(dquat) == 4 * sizeof(double));
    const dquat dq{};
    CHECK(dq.w == 1.0);
    const dquat dq2{0.0, 0.0, 0.0, 1.0};
    CHECK(dq == dq2);
}

GREMMATH_TEST(quat_arithmetic) {
    const quat a{1.0f, 2.0f, 3.0f, 4.0f};
    const quat b{-1.0f, 0.5f, 2.0f, -3.0f};

    CHECK((a + b) == quat{0.0f, 2.5f, 5.0f, 1.0f});
    CHECK((a - b) == quat{2.0f, 1.5f, 1.0f, 7.0f});
    CHECK((-a) == quat{-1.0f, -2.0f, -3.0f, -4.0f});
    CHECK((a * 2.0f) == quat{2.0f, 4.0f, 6.0f, 8.0f});
    CHECK((2.0f * a) == (a * 2.0f));
    CHECK((a / 2.0f) == quat{0.5f, 1.0f, 1.5f, 2.0f});

    quat c = a;
    c += b;
    CHECK(c == a + b);
    c -= b;
    CHECK(c == a);
    c *= 2.0f;
    CHECK(c == a * 2.0f);

    // Умножение кватернионов. Проверяем таблицу базисных единиц:
    // i*i = j*j = k*k = ijk = -1, i*j = k, j*k = i, k*i = j.
    const quat qi{1.0f, 0.0f, 0.0f, 0.0f};
    const quat qj{0.0f, 1.0f, 0.0f, 0.0f};
    const quat qk{0.0f, 0.0f, 1.0f, 0.0f};
    const quat one = quat::identity();
    const quat neg_one{-0.0f, -0.0f, -0.0f, -1.0f};
    CHECK((qi * qi) == neg_one);
    CHECK((qj * qj) == neg_one);
    CHECK((qk * qk) == neg_one);
    CHECK((qi * qj) == qk);
    CHECK((qj * qk) == qi);
    CHECK((qk * qi) == qj);
    CHECK((qj * qi) == -qk);
    CHECK(((qi * qj) * qk) == neg_one);

    // Единица нейтральна, умножение ассоциативно на конкретном примере.
    CHECK((a * one) == a);
    CHECK((one * a) == a);
    CHECK((a * b) * qi == a * (b * qi));
    // Произведение некоммутативно.
    CHECK(!((a * b) == (b * a)));
}

GREMMATH_TEST(quat_axis_angle) {
    const vec3 x{1.0f, 0.0f, 0.0f};
    const vec3 y{0.0f, 1.0f, 0.0f};
    const vec3 z{0.0f, 0.0f, 1.0f};

    // Поворот на 90 градусов вокруг Z переводит X в Y.
    const quat qz = quat::from_axis_angle(z, half_pi);
    CHECK_NEAR(qz.z, std::sin(half_pi / 2.0f), eps);
    CHECK_NEAR(qz.w, std::cos(half_pi / 2.0f), eps);
    CHECK(is_near(qz * x, y, eps));
    CHECK(is_near(qz * y, -x, eps));
    CHECK(is_near(qz * z, z, eps));

    // Вокруг Y: Z переходит в X, X в -Z.
    const quat qy = quat::from_axis_angle(y, half_pi);
    CHECK(is_near(qy * z, x, eps));
    CHECK(is_near(qy * x, -z, eps));
    CHECK(is_near(qy * y, y, eps));

    // Вокруг X: Y переходит в Z, Z в -Y.
    const quat qx = quat::from_axis_angle(x, half_pi);
    CHECK(is_near(qx * y, z, eps));
    CHECK(is_near(qx * z, -y, eps));
    CHECK(is_near(qx * x, x, eps));

    // Нулевой угол даёт единичный кватернион, полный оборот тоже (с точностью
    // до знака кватерниона).
    CHECK(is_near(quat::from_axis_angle(z, 0.0f), quat::identity(), eps));
    CHECK(same_rotation(quat::from_axis_angle(z, tau), quat::identity(), 1e-4f));

    // Ось не обязана быть единичной: направление то же, результат тот же.
    const quat scaled = quat::from_axis_angle(vec3{0.0f, 0.0f, 5.0f}, half_pi);
    CHECK(is_near(scaled, qz, eps));

    // Нулевая ось не задаёт поворот, возвращается единичный кватернион.
    CHECK(quat::from_axis_angle(vec3{0.0f, 0.0f, 0.0f}, 1.0f) == quat::identity());

    // Нормированный результат: длина кватерниона равна единице.
    CHECK_NEAR(norm(quat::from_axis_angle(vec3{1.0f, 2.0f, 3.0f}, 0.9f)), 1.0f, eps);

    // Вращение через функцию rotate совпадает с оператором q * v.
    const quat q = quat::from_axis_angle(vec3{1.0f, 2.0f, 3.0f}, 0.9f);
    const vec3 v{0.5f, -1.5f, 2.0f};
    CHECK(rotate(q, v) == q * v);
    // Длина вектора при повороте сохраняется.
    CHECK_NEAR(length(q * v), length(v), eps);

    // Поворот на 180 градусов вокруг оси Z: (1, 0, 0) переходит в (-1, 0, 0).
    const quat half_turn = quat::from_axis_angle(z, pi);
    CHECK(is_near(half_turn * x, -x, eps));
    CHECK(is_near(half_turn * y, -y, eps));
}

GREMMATH_TEST(quat_matrix_consistency) {
    // Поворот вокруг оси и тот же поворот матрицей дают одинаковый результат.
    const vec3 axis{1.0f, 2.0f, 3.0f};
    const float angle = 0.9f;
    const quat q = quat::from_axis_angle(axis, angle);
    const mat3 r = mat3::rotation(axis, angle);
    CHECK(is_near(q.to_matrix3(), r, eps));

    // to_matrix4 содержит to_matrix3 в левом верхнем углу, остальное как
    // у единичной матрицы.
    const mat4 r4 = q.to_matrix4();
    const mat3 r3 = q.to_matrix3();
    for (int c = 0; c < 3; ++c) {
        for (int row = 0; row < 3; ++row) {
            CHECK_NEAR(r4[c][row], r3[c][row], 0.0f);
        }
    }
    CHECK(r4[0][3] == 0.0f && r4[1][3] == 0.0f && r4[2][3] == 0.0f);
    CHECK(r4[3][0] == 0.0f && r4[3][1] == 0.0f && r4[3][2] == 0.0f);
    CHECK(r4[3][3] == 1.0f);

    // Матрица поворота ортогональна и имеет определитель 1.
    CHECK(is_near(transpose(r3) * r3, mat3::identity(), eps));
    CHECK_NEAR(determinant(r3), 1.0f, eps);

    // Вращение вектора кватернионом совпадает с умножением на матрицу.
    const vec3 v{0.5f, -1.25f, 2.0f};
    CHECK(is_near(q * v, r * v, eps));
    CHECK(is_near(q * v, transform_point(q.to_matrix4(), v), eps));

    // Единичный кватернион даёт единичную матрицу.
    CHECK(quat::identity().to_matrix3() == mat3::identity());
    CHECK(quat::identity().to_matrix4() == mat4::identity());

    // Поворот на 90 градусов вокруг Z матрицей совпадает с матрицей
    // из кватерниона.
    const quat qz = quat::from_axis_angle(vec3{0.0f, 0.0f, 1.0f}, half_pi);
    CHECK(is_near(qz.to_matrix3(), mat3::rotation_z(half_pi), eps));
}

GREMMATH_TEST(quat_from_matrix_roundtrip) {
    // Прямой и обратный переход для разных углов, включая 0, 90 и 180
    // градусов: при 180 градусах след матрицы отрицателен, и срабатывают
    // остальные ветви выбора компоненты.
    const vec3 axes[] = {
        vec3{1.0f, 0.0f, 0.0f},
        vec3{0.0f, 1.0f, 0.0f},
        vec3{0.0f, 0.0f, 1.0f},
        vec3{1.0f, 1.0f, 1.0f},
        vec3{1.0f, 2.0f, 3.0f},
        vec3{-1.0f, 3.0f, 0.5f},
    };
    const float angles[] = {
        0.0f,       0.3f,       radians(90.0f), radians(120.0f),
        pi,         -half_pi,   radians(179.0f), -0.9f,
    };

    for (const vec3& axis : axes) {
        for (const float angle : angles) {
            const mat3 r = mat3::rotation(axis, angle);
            const quat q = quat::from_matrix(r);
            // Кватернион единичный.
            CHECK_NEAR(norm(q), 1.0f, eps);
            // Матрица, собранная обратно, совпадает с исходной.
            CHECK(is_near(q.to_matrix3(), r, 1e-4f));
            // И наоборот: from_matrix от to_matrix3 даёт тот же поворот.
            const quat q2 = quat::from_matrix(q.to_matrix3());
            CHECK(same_rotation(q, q2, 1e-4f));
        }
    }

    // Отдельно 180 градусов вокруг каждой оси: след равен -1, и ветви
    // x, y, z дают чистые повороты без ошибок знака.
    const mat3 rx = mat3::rotation_x(pi);
    const mat3 ry = mat3::rotation_y(pi);
    const mat3 rz = mat3::rotation_z(pi);
    CHECK(is_near(quat::from_matrix(rx).to_matrix3(), rx, 1e-4f));
    CHECK(is_near(quat::from_matrix(ry).to_matrix3(), ry, 1e-4f));
    CHECK(is_near(quat::from_matrix(rz).to_matrix3(), rz, 1e-4f));

    // Единичная матрица даёт единичный кватернион.
    const quat qi = quat::from_matrix(mat3::identity());
    CHECK(is_near(qi, quat::identity(), eps));

    // from_matrix и to_matrix3 работают в constexpr: проверяем на этапе
    // компиляции, что roundtrip сохраняет матрицу поворота на 90 градусов
    // вокруг Z (заданную явными числами, без тригонометрии).
    constexpr mat3 rz90{vec3{0.0f, 1.0f, 0.0f}, vec3{-1.0f, 0.0f, 0.0f},
                        vec3{0.0f, 0.0f, 1.0f}};
    constexpr quat cq = quat::from_matrix(rz90);
    static_assert(is_near(cq.to_matrix3(), rz90, 1e-5f));
    static_assert(is_near(cq.z, 0.70710678f, 1e-5f));
    static_assert(is_near(cq.w, 0.70710678f, 1e-5f));
}

GREMMATH_TEST(quat_euler) {
    const float yaw = 0.7f;
    const float pitch = -0.4f;
    const float roll = 1.1f;

    // Соглашение: R = R_y(yaw) * R_x(pitch) * R_z(roll).
    const quat q = quat::from_euler(yaw, pitch, roll);
    const mat3 expected =
        mat3::rotation_y(yaw) * mat3::rotation_x(pitch) * mat3::rotation_z(roll);
    CHECK(is_near(q.to_matrix3(), expected, eps));

    // Один только yaw поворачивает вокруг Y, pitch вокруг X, roll вокруг Z.
    CHECK(is_near(quat::from_euler(yaw, 0.0f, 0.0f).to_matrix3(),
                  mat3::rotation_y(yaw), eps));
    CHECK(is_near(quat::from_euler(0.0f, pitch, 0.0f).to_matrix3(),
                  mat3::rotation_x(pitch), eps));
    CHECK(is_near(quat::from_euler(0.0f, 0.0f, roll).to_matrix3(),
                  mat3::rotation_z(roll), eps));

    // Нулевые углы дают единичный поворот.
    CHECK(same_rotation(quat::from_euler(0.0f, 0.0f, 0.0f), quat::identity(), eps));

    // Порядок применения: к вектору сначала применяется roll, затем pitch,
    // затем yaw. Проверяем на конкретном векторе для yaw = 90 градусов.
    const quat qyaw = quat::from_euler(half_pi, 0.0f, 0.0f);
    CHECK(is_near(qyaw * vec3{0.0f, 0.0f, 1.0f}, vec3{1.0f, 0.0f, 0.0f}, eps));

    // Один и тот же поворот, заданный кватернионом и матрицей, переводит
    // вектор одинаково.
    const vec3 v{1.0f, 2.0f, 3.0f};
    CHECK(is_near(q * v, expected * v, eps));
}

GREMMATH_TEST(quat_norm_and_inverse) {
    const quat q{1.0f, 2.0f, 3.0f, 4.0f};
    // Норма в квадрате: 1 + 4 + 9 + 16 = 30.
    CHECK_NEAR(norm_sq(q), 30.0f, 0.0f);
    CHECK_NEAR(norm(q), std::sqrt(30.0f), eps);

    // Скалярное произведение и длина в constexpr.
    constexpr quat cq{0.0f, 0.0f, 0.0f, 1.0f};
    static_assert(norm_sq(cq) == 1.0f);
    static_assert(dot(cq, cq) == 1.0f);
    constexpr float clen = norm(quat{3.0f, 4.0f, 0.0f, 0.0f});
    static_assert(clen > 4.999f && clen < 5.001f);

    // Нормализация даёт единичную норму и то же направление, что и
    // нормализованный поворот.
    const quat n = normalize(q);
    CHECK_NEAR(norm(n), 1.0f, eps);
    CHECK(is_near(n, quat{1.0f / std::sqrt(30.0f), 2.0f / std::sqrt(30.0f),
                          3.0f / std::sqrt(30.0f), 4.0f / std::sqrt(30.0f)},
                  eps));

    // Сопряжение меняет знак мнимой части и оставляет вещественную.
    CHECK(conjugate(q) == quat{-1.0f, -2.0f, -3.0f, 4.0f});
    CHECK(conjugate(conjugate(q)) == q);

    // Обратный кватернион: q * inverse(q) = единица.
    const quat inv = inverse(q);
    CHECK(is_near(q * inv, quat::identity(), eps));
    CHECK(is_near(inv * q, quat::identity(), eps));
    CHECK(is_near(inv, conjugate(q) / 30.0f, eps));

    // Для единичного кватерниона обратный совпадает с сопряжённым.
    const quat u = normalize(q);
    CHECK(is_near(inverse(u), conjugate(u), eps));

    // Для произведения: (a * b)^-1 = b^-1 * a^-1.
    const quat a = quat::from_axis_angle(vec3{1.0f, 0.0f, 0.0f}, 0.3f);
    const quat b = quat::from_axis_angle(vec3{0.0f, 1.0f, 0.0f}, 0.8f);
    CHECK(is_near(inverse(a * b), inverse(b) * inverse(a), eps));

    // Сопряжение единичного кватерниона задаёт обратный поворот.
    const vec3 v{1.0f, 2.0f, 3.0f};
    CHECK(is_near(conjugate(a) * (a * v), v, eps));

    // Вращение неединичным кватернионом даёт тот же результат, что и
    // нормализованным: деление на норму сокращается в формуле, длина
    // вектора сохраняется.
    CHECK(is_near(q * v, n * v, eps));
    CHECK_NEAR(length(q * v), length(v), eps);
}

GREMMATH_TEST(quat_nlerp_and_slerp) {
    const quat a = quat::identity();
    const quat b = quat::from_axis_angle(vec3{0.0f, 0.0f, 1.0f}, half_pi);

    // Концы интервала: при t = 0 и t = 1 результат совпадает с концами.
    CHECK(same_rotation(nlerp(a, b, 0.0f), a, eps));
    CHECK(same_rotation(nlerp(a, b, 1.0f), b, eps));
    CHECK(same_rotation(slerp(a, b, 0.0f), a, eps));
    CHECK(same_rotation(slerp(a, b, 1.0f), b, eps));

    // Середина для slerp: ровно половина угла, то есть 45 градусов.
    const quat mid = slerp(a, b, 0.5f);
    CHECK(is_near(mid, quat::from_axis_angle(vec3{0.0f, 0.0f, 1.0f}, half_pi / 2.0f),
                  eps));
    CHECK_NEAR(norm(mid), 1.0f, eps);
    CHECK_NEAR(rotation_angle(mid), half_pi / 2.0f, eps);

    // nlerp в середине тоже даёт поворот на 45 градусов вокруг Z, но
    // с нормировкой: результат лежит на той же оси.
    const quat nmid = nlerp(a, b, 0.5f);
    CHECK_NEAR(norm(nmid), 1.0f, eps);
    CHECK_NEAR(rotation_angle(nmid), half_pi / 2.0f, eps);
    CHECK_NEAR(nmid.x, 0.0f, eps);
    CHECK_NEAR(nmid.y, 0.0f, eps);

    // slerp идёт с постоянной угловой скоростью: угол между a и slerp(t)
    // растёт линейно по t.
    const quat big = quat::from_axis_angle(vec3{0.0f, 1.0f, 0.0f}, 1.2f);
    const float full_angle = rotation_angle(big);
    for (int i = 0; i <= 4; ++i) {
        const float t = static_cast<float>(i) / 4.0f;
        const quat q = slerp(a, big, t);
        CHECK_NEAR(rotation_angle(q), t * full_angle, 1e-4f);
        CHECK_NEAR(norm(q), 1.0f, eps);
    }

    // Для близких поворотов slerp переключается на линейную интерполяцию
    // и всё равно возвращает единичный кватернион.
    const quat near_b = quat::from_axis_angle(vec3{1.0f, 0.0f, 0.0f}, 1e-6f);
    const quat near_mid = slerp(a, near_b, 0.5f);
    CHECK_NEAR(norm(near_mid), 1.0f, eps);
    CHECK(same_rotation(near_mid, a, 1e-5f));

    // Короткая дуга: q и -q задают один поворот. Интерполяция должна
    // идти по короткому пути даже если второй кватернион перевёрнут.
    const quat b_neg = -b;
    CHECK(same_rotation(nlerp(a, b_neg, 0.5f), mid, eps));
    CHECK(same_rotation(slerp(a, b_neg, 0.5f), mid, eps));
    CHECK(same_rotation(slerp(a, b_neg, 0.25f), slerp(a, b, 0.25f), eps));
    CHECK(same_rotation(slerp(b, a, 0.5f), slerp(a, b, 0.5f), eps));
    CHECK(same_rotation(nlerp(b, a, 0.5f), nlerp(a, b, 0.5f), eps));

    // Интерполяция в constexpr для nlerp.
    constexpr quat ca = quat::identity();
    constexpr quat cb{0.0f, 0.0f, 0.70710678f, 0.70710678f};
    constexpr quat cmid = nlerp(ca, cb, 0.5f);
    static_assert(is_near(norm(cmid), 1.0f, 1e-5f));
    static_assert(is_near(cmid.z, 0.38268343f, 1e-4f));
}

GREMMATH_TEST(quat_look_rotation) {
    const vec3 forward0{0.0f, 0.0f, -1.0f};
    const vec3 up0{0.0f, 1.0f, 0.0f};

    // Взгляд вдоль -Z с верхом +Y это единичный поворот.
    const quat q_id = quat::look_rotation(forward0, up0);
    CHECK(is_near(q_id, quat::identity(), eps));

    // Взгляд вдоль +Z с верхом +Y: поворот на 180 градусов вокруг Y.
    const quat q_back = quat::look_rotation(vec3{0.0f, 0.0f, 1.0f}, up0);
    CHECK(is_near(q_back.to_matrix3(), mat3::rotation_y(pi), eps));
    CHECK(is_near(q_back * forward0, vec3{0.0f, 0.0f, 1.0f}, eps));
    CHECK(is_near(q_back * up0, up0, eps));

    // Произвольное направление: локальная -Z смотрит вдоль forward,
    // локальный +Y совпадает с проекцией up на плоскость, перпендикулярную
    // forward; локальный +X смотрит вправо.
    const vec3 forward = normalize(vec3{1.0f, 1.0f, -1.0f});
    const vec3 up{0.0f, 1.0f, 0.0f};
    const quat q = quat::look_rotation(forward * 3.0f, up);
    CHECK_NEAR(norm(q), 1.0f, eps);
    CHECK(is_near(q * forward0, forward, eps));

    const vec3 right = normalize(cross(forward, up));
    const vec3 expected_up = cross(right, forward);
    CHECK(is_near(q * vec3{1.0f, 0.0f, 0.0f}, right, eps));
    CHECK(is_near(q * vec3{0.0f, 1.0f, 0.0f}, expected_up, eps));
    CHECK(is_near(q * vec3{0.0f, 0.0f, 1.0f}, -forward, eps));

    // Согласованность с камерой: look_rotation(f, up) даёт матрицу,
    // транспонированную к повороту из look_at.
    const vec3 eye{1.0f, 2.0f, 3.0f};
    const vec3 target{5.0f, 1.0f, -2.0f};
    const vec3 f = normalize(target - eye);
    const quat q_cam = quat::look_rotation(f, up0);
    const mat4 view = mat4::look_at(eye, target, up0);
    mat3 view_rot{};
    for (int c = 0; c < 3; ++c) {
        for (int row = 0; row < 3; ++row) {
            view_rot[c][row] = view[c][row];
        }
    }
    CHECK(is_near(q_cam.to_matrix3(), transpose(view_rot), 1e-4f));
    // Камера смотрит вдоль -Z: взгляд в пространстве вида это (0, 0, -1).
    CHECK(is_near(transform_direction(view, f), vec3{0.0f, 0.0f, -1.0f}, eps));

    // look_rotation работает в constexpr на явных числах.
    constexpr quat cq =
        quat::look_rotation(vec3{0.0f, 0.0f, -1.0f}, vec3{0.0f, 1.0f, 0.0f});
    static_assert(is_near(cq.w, 1.0f, 1e-6f));
}

GREMMATH_TEST(quat_double_and_is_near) {
    const dquat q = dquat::from_axis_angle(dvec3{0.0, 0.0, 1.0}, half_pi_d);
    CHECK(is_near(q.w, std::cos(half_pi_d / 2.0), 1e-12));
    CHECK(is_near(q.z, std::sin(half_pi_d / 2.0), 1e-12));
    const dvec3 v = q * dvec3{1.0, 0.0, 0.0};
    CHECK(is_near(v.x, 0.0, 1e-12));
    CHECK(is_near(v.y, 1.0, 1e-12));
    CHECK(is_near(norm(q), 1.0, 1e-12));

    const dmat3 r = q.to_matrix3();
    CHECK(is_near(q, dquat::from_matrix(r), 1e-12));

    // is_near сравнивает компоненты без учёта знака кватерниона целиком.
    const quat a = quat::from_axis_angle(vec3{1.0f, 0.0f, 0.0f}, 0.5f);
    const quat a_plus{0.0f, 0.0f, 0.0f, 0.0f};
    CHECK(!is_near(a, a_plus, 1e-3f));
    CHECK(is_near(a, a, 0.0f));
    const quat a2{std::sin(0.25f), 0.0f, 0.0f, std::cos(0.25f)};
    CHECK(is_near(a, a2, eps));
    CHECK(a == a2);
}
