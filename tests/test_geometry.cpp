// gremath: тесты библиотеки.
// Copyright (c) 2026 Greg
// SPDX-License-Identifier: MIT
//
// Проверки модуля geometry.hpp: плоскости, параллелепипед, сфера, луч
// и отрезок, пересечения луча с плоскостью, сферой, боксом и треугольником,
// перекрытия объёмов, извлечение пирамиды видимости из матрицы проекции
// для обоих диапазонов глубины и double-варианты.

#include "test_framework.hpp"

#include <gremath/geometry.hpp>

#include <cmath>

using namespace gremath;

namespace {

constexpr float eps = 1e-5f;

} // namespace

GREMMATH_TEST(geometry_plane) {
    // Плоскость через точку с заданной нормалью.
    const plane pl = plane::from_point_normal(vec3{0.0f, 0.0f, -5.0f},
                                              vec3{0.0f, 0.0f, 2.0f});
    // Нормаль нормализуется, свободный член подбирается так, чтобы точка
    // лежала на плоскости.
    CHECK(is_near(pl.normal, vec3{0.0f, 0.0f, 1.0f}, eps));
    CHECK_NEAR(pl.d, 5.0f, eps);
    CHECK_NEAR(pl.signed_distance(vec3{0.0f, 0.0f, -5.0f}), 0.0f, eps);
    CHECK_NEAR(pl.signed_distance(vec3{1.0f, 2.0f, -5.0f}), 0.0f, eps);
    // Положительная сторона это сторона нормали: начало координат лежит
    // выше плоскости z = -5 и даёт +5.
    CHECK_NEAR(pl.signed_distance(vec3{0.0f, 0.0f, -3.0f}), 2.0f, eps);
    CHECK_NEAR(pl.signed_distance(vec3{0.0f, 0.0f, -7.0f}), -2.0f, eps);
    CHECK_NEAR(pl.signed_distance(vec3{0.0f, 0.0f, 0.0f}), 5.0f, eps);

    // Плоскость через три точки: нормаль по правилу правой руки.
    const plane xy = plane::from_points(vec3{0.0f, 0.0f, 0.0f},
                                        vec3{1.0f, 0.0f, 0.0f},
                                        vec3{0.0f, 1.0f, 0.0f});
    CHECK(is_near(xy.normal, vec3{0.0f, 0.0f, 1.0f}, eps));
    CHECK_NEAR(xy.signed_distance(vec3{0.0f, 0.0f, 2.0f}), 2.0f, eps);
    CHECK_NEAR(xy.signed_distance(vec3{0.0f, 0.0f, -3.0f}), -3.0f, eps);

    // Перестановка вершин меняет знак нормали.
    const plane yx = plane::from_points(vec3{0.0f, 0.0f, 0.0f},
                                        vec3{0.0f, 1.0f, 0.0f},
                                        vec3{1.0f, 0.0f, 0.0f});
    CHECK(is_near(yx.normal, vec3{0.0f, 0.0f, -1.0f}, eps));
    CHECK_NEAR(yx.signed_distance(vec3{0.0f, 0.0f, 2.0f}), -2.0f, eps);

    // Наклонная плоскость.
    const plane slant = plane::from_points(vec3{1.0f, 0.0f, 0.0f},
                                           vec3{0.0f, 1.0f, 0.0f},
                                           vec3{0.0f, 0.0f, 1.0f});
    CHECK_NEAR(length(slant.normal), 1.0f, eps);
    CHECK_NEAR(slant.signed_distance(vec3{1.0f, 0.0f, 0.0f}), 0.0f, eps);
    CHECK_NEAR(slant.signed_distance(vec3{0.0f, 1.0f, 0.0f}), 0.0f, eps);
    CHECK_NEAR(slant.signed_distance(vec3{0.0f, 0.0f, 1.0f}), 0.0f, eps);
    CHECK(slant.signed_distance(vec3{0.0f, 0.0f, 0.0f}) < 0.0f);
    CHECK(slant.signed_distance(vec3{1.0f, 1.0f, 1.0f}) > 0.0f);

    // signed_distance работает в constexpr.
    constexpr plane cpl = plane::from_point_normal(vec3{0.0f, 0.0f, 1.0f},
                                                   vec3{0.0f, 0.0f, 1.0f});
    static_assert(cpl.signed_distance(vec3{0.0f, 0.0f, 4.0f}) == 3.0f);

    // double-вариант.
    const dplane dpl = dplane::from_point_normal(dvec3{0.0, 0.0, -5.0},
                                                 dvec3{0.0, 0.0, 1.0});
    CHECK_NEAR(dpl.signed_distance(dvec3{0.0, 0.0, 0.0}), 5.0, 1e-12);
    CHECK_NEAR(dpl.signed_distance(dvec3{0.0, 0.0, -5.0}), 0.0, 1e-12);
}

GREMMATH_TEST(geometry_aabb_and_sphere) {
    // Построение по центру и половинам размеров.
    const aabb box = aabb::from_center_half_extents(vec3{1.0f, 2.0f, 3.0f},
                                                    vec3{0.5f, 1.0f, 2.0f});
    CHECK(is_near(box.min, vec3{0.5f, 1.0f, 1.0f}, eps));
    CHECK(is_near(box.max, vec3{1.5f, 3.0f, 5.0f}, eps));
    CHECK(is_near(box.center(), vec3{1.0f, 2.0f, 3.0f}, eps));
    CHECK(is_near(box.half_extents(), vec3{0.5f, 1.0f, 2.0f}, eps));

    // contains: внутри, на границе и на углу считаются внутри, снаружи нет.
    CHECK(box.contains(vec3{1.0f, 2.0f, 3.0f}));
    CHECK(box.contains(vec3{0.5f, 1.0f, 1.0f}));
    CHECK(box.contains(vec3{1.5f, 3.0f, 5.0f}));
    CHECK(box.contains(vec3{0.5f, 2.0f, 5.0f}));
    CHECK(!box.contains(vec3{0.49f, 2.0f, 3.0f}));
    CHECK(!box.contains(vec3{1.0f, 3.01f, 3.0f}));
    CHECK(!box.contains(vec3{1.0f, 2.0f, 5.01f}));

    // Центр и половины размеров в constexpr.
    constexpr aabb cbox{vec3{-2.0f, -1.0f, -0.5f}, vec3{2.0f, 1.0f, 0.5f}};
    static_assert(cbox.center().x == 0.0f);
    static_assert(cbox.half_extents().y == 1.0f);
    static_assert(cbox.contains(vec3{2.0f, 1.0f, 0.5f}));
    static_assert(!cbox.contains(vec3{2.1f, 0.0f, 0.0f}));

    // Куб по умолчанию это точка в начале координат.
    const aabb zero{};
    CHECK(zero.contains(vec3{0.0f, 0.0f, 0.0f}));
    CHECK(!zero.contains(vec3{0.001f, 0.0f, 0.0f}));

    // Сфера: внутри, на поверхности, снаружи.
    const sphere s{vec3{1.0f, 1.0f, 1.0f}, 2.0f};
    CHECK(s.contains(vec3{1.0f, 1.0f, 1.0f}));
    CHECK(s.contains(vec3{2.0f, 2.0f, 2.0f})); // расстояние sqrt(3) < 2
    CHECK(s.contains(vec3{3.0f, 1.0f, 1.0f})); // ровно на поверхности
    CHECK(s.contains(vec3{-1.0f, 1.0f, 1.0f}));
    CHECK(!s.contains(vec3{3.0f, 2.0f, 1.0f})); // sqrt(5) > 2
    CHECK(!s.contains(vec3{1.0f, 1.0f, 3.01f}));

    // Нулевой радиус: сфера вырождается в точку.
    const sphere point_sphere{vec3{2.0f, 0.0f, 0.0f}, 0.0f};
    CHECK(point_sphere.contains(vec3{2.0f, 0.0f, 0.0f}));
    CHECK(!point_sphere.contains(vec3{2.0f, 0.01f, 0.0f}));

    // double-варианты.
    const daabb dbox = daabb::from_center_half_extents(dvec3{0.0, 0.0, 0.0},
                                                       dvec3{1.0, 2.0, 3.0});
    CHECK(is_near(dbox.max, dvec3{1.0, 2.0, 3.0}, 1e-12));
    const dsphere ds{dvec3{0.0, 0.0, 0.0}, 1.0};
    CHECK(ds.contains(dvec3{1.0, 0.0, 0.0}));
    CHECK(!ds.contains(dvec3{1.0, 1.0, 0.0}));
}

GREMMATH_TEST(geometry_ray_and_segment) {
    const ray r{vec3{1.0f, 2.0f, 3.0f}, vec3{0.0f, 0.0f, -1.0f}};
    CHECK(is_near(point_at(r, 0.0f), vec3{1.0f, 2.0f, 3.0f}, 0.0f));
    CHECK(is_near(point_at(r, 4.0f), vec3{1.0f, 2.0f, -1.0f}, eps));
    // Отрицательный параметр уводит точку назад вдоль прямой.
    CHECK(is_near(point_at(r, -1.0f), vec3{1.0f, 2.0f, 4.0f}, eps));

    const segment s{vec3{0.0f, 0.0f, 0.0f}, vec3{3.0f, 4.0f, 0.0f}};
    CHECK(is_near(point_at(s, 0.0f), s.a, 0.0f));
    CHECK(is_near(point_at(s, 1.0f), s.b, 0.0f));
    CHECK(is_near(point_at(s, 0.5f), vec3{1.5f, 2.0f, 0.0f}, eps));
    CHECK_NEAR(length(s), 5.0f, eps);
    CHECK(is_near(midpoint(s), vec3{1.5f, 2.0f, 0.0f}, eps));

    // Вырожденный отрезок: длина ноль, середина совпадает с концами.
    const segment degenerate{vec3{1.0f, 1.0f, 1.0f}, vec3{1.0f, 1.0f, 1.0f}};
    CHECK_NEAR(length(degenerate), 0.0f, 0.0f);
    CHECK(is_near(midpoint(degenerate), degenerate.a, 0.0f));

    // constexpr для point_at, length и midpoint.
    constexpr segment cs{vec3{0.0f, 0.0f, 0.0f}, vec3{6.0f, 8.0f, 0.0f}};
    static_assert(is_near(point_at(cs, 0.5f), vec3{3.0f, 4.0f, 0.0f}, 1e-6f));
    static_assert(length(cs) > 9.999f && length(cs) < 10.001f);
    static_assert(is_near(midpoint(cs), vec3{3.0f, 4.0f, 0.0f}, 1e-6f));

    // double-вариант.
    const dray dr{dvec3{0.0, 0.0, 0.0}, dvec3{1.0, 0.0, 0.0}};
    CHECK(is_near(point_at(dr, 2.5), dvec3{2.5, 0.0, 0.0}, 1e-12));
    const dsegment ds{dvec3{0.0, 0.0, 0.0}, dvec3{0.0, 3.0, 4.0}};
    CHECK_NEAR(length(ds), 5.0, 1e-12);
}

GREMMATH_TEST(geometry_ray_plane) {
    // Луч из начала координат вдоль -Z, плоскость на z = -5.
    const plane pl = plane::from_point_normal(vec3{0.0f, 0.0f, -5.0f},
                                              vec3{0.0f, 0.0f, 1.0f});
    const ray r{vec3{0.0f, 0.0f, 0.0f}, vec3{0.0f, 0.0f, -1.0f}};
    const auto hit = intersect(r, pl);
    CHECK(hit.has_value());
    CHECK_NEAR(*hit, 5.0f, eps);
    CHECK(is_near(point_at(r, *hit), vec3{0.0f, 0.0f, -5.0f}, eps));

    // Ненормированное направление: параметр t меньше в два раза.
    const ray fast{vec3{0.0f, 0.0f, 0.0f}, vec3{0.0f, 0.0f, -2.0f}};
    const auto hit_fast = intersect(fast, pl);
    CHECK(hit_fast.has_value());
    CHECK_NEAR(*hit_fast, 2.5f, eps);
    CHECK(is_near(point_at(fast, *hit_fast), vec3{0.0f, 0.0f, -5.0f}, eps));

    // Луч, направленный от плоскости, не пересекает её впереди.
    const ray away{vec3{0.0f, 0.0f, 0.0f}, vec3{0.0f, 0.0f, 1.0f}};
    CHECK(!intersect(away, pl).has_value());

    // Луч, параллельный плоскости, пересечения не имеет.
    const ray parallel{vec3{0.0f, 0.0f, -5.0f}, vec3{1.0f, 0.0f, 0.0f}};
    CHECK(!intersect(parallel, pl).has_value());
    const ray parallel_off{vec3{0.0f, 0.0f, 0.0f}, vec3{1.0f, 0.0f, 0.0f}};
    CHECK(!intersect(parallel_off, pl).has_value());

    // Почти параллельный луч: знаменатель мал, пересечение не считается.
    const ray grazing{vec3{0.0f, 0.0f, 1.0f}, vec3{1.0f, 0.0f, -1e-9f}};
    CHECK(!intersect(grazing, pl).has_value());

    // Луч стартует на плоскости: пересечение при t = 0.
    const ray on_plane{vec3{0.0f, 0.0f, -5.0f}, vec3{0.0f, 0.0f, 1.0f}};
    const auto hit_zero = intersect(on_plane, pl);
    CHECK(hit_zero.has_value());
    CHECK_NEAR(*hit_zero, 0.0f, 0.0f);

    // Луч из положительной стороны вниз к плоскости z = 0.
    const plane ground = plane::from_point_normal(vec3{0.0f, 0.0f, 0.0f},
                                                  vec3{0.0f, 0.0f, 1.0f});
    const ray down{vec3{1.0f, 2.0f, 5.0f}, vec3{0.0f, 0.0f, -1.0f}};
    const auto hit_down = intersect(down, ground);
    CHECK(hit_down.has_value());
    CHECK_NEAR(*hit_down, 5.0f, eps);
    CHECK(is_near(point_at(down, *hit_down), vec3{1.0f, 2.0f, 0.0f}, eps));

    // Неединичная нормаль: плоскость та же, ответ тот же.
    const plane scaled_pl{vec3{0.0f, 0.0f, 2.0f}, 10.0f}; // 2z + 10 = 0, z = -5
    const auto hit_scaled = intersect(r, scaled_pl);
    CHECK(hit_scaled.has_value());
    CHECK_NEAR(*hit_scaled, 5.0f, eps);

    // Наклонная плоскость x + z = 0 и луч из (1, 0, 1) вдоль (-1, 0, -1):
    // подставляем (1 - t) + (1 - t) = 0, откуда t = 1.
    const plane diagonal{normalize(vec3{1.0f, 0.0f, 1.0f}), 0.0f};
    const ray diag_ray{vec3{1.0f, 0.0f, 1.0f}, vec3{-1.0f, 0.0f, -1.0f}};
    const auto hit_diag = intersect(diag_ray, diagonal);
    CHECK(hit_diag.has_value());
    CHECK_NEAR(*hit_diag, 1.0f, eps);

    // constexpr-проверка пересечения луча с плоскостью.
    constexpr plane cpl = plane::from_point_normal(vec3{0.0f, 0.0f, -5.0f},
                                                   vec3{0.0f, 0.0f, 1.0f});
    constexpr ray cr{vec3{0.0f, 0.0f, 0.0f}, vec3{0.0f, 0.0f, -1.0f}};
    constexpr auto chit = intersect(cr, cpl);
    static_assert(chit.has_value());
    static_assert(*chit == 5.0f);

    // double-вариант.
    const dplane dpl = dplane::from_point_normal(dvec3{0.0, 0.0, -5.0},
                                                 dvec3{0.0, 0.0, 1.0});
    const dray dr{dvec3{0.0, 0.0, 0.0}, dvec3{0.0, 0.0, -1.0}};
    const auto dhit = intersect(dr, dpl);
    CHECK(dhit.has_value());
    CHECK_NEAR(*dhit, 5.0, 1e-12);
}

GREMMATH_TEST(geometry_ray_sphere) {
    const sphere s{vec3{0.0f, 0.0f, -5.0f}, 1.0f};
    const ray r{vec3{0.0f, 0.0f, 0.0f}, vec3{0.0f, 0.0f, -1.0f}};

    // Вход в сферу на расстоянии 4, выход на 6. Возвращается вход.
    const auto hit = intersect(r, s);
    CHECK(hit.has_value());
    CHECK_NEAR(*hit, 4.0f, eps);
    CHECK_NEAR(distance(point_at(r, *hit), s.center), s.radius, eps);

    // Ненормированное направление: параметр в два раза меньше.
    const ray fast{vec3{0.0f, 0.0f, 0.0f}, vec3{0.0f, 0.0f, -2.0f}};
    const auto hit_fast = intersect(fast, s);
    CHECK(hit_fast.has_value());
    CHECK_NEAR(*hit_fast, 2.0f, eps);

    // Из центра сферы в любую сторону луч выходит через t = радиус.
    const ray from_center{s.center, vec3{1.0f, 0.0f, 0.0f}};
    const auto hit_out = intersect(from_center, s);
    CHECK(hit_out.has_value());
    CHECK_NEAR(*hit_out, 1.0f, eps);

    // Изнутри, но не из центра: (0, 0, -5.5), направление +Z, выход через 1.5
    // в точке (0, 0, -4), на поверхности сферы.
    const ray inside{vec3{0.0f, 0.0f, -5.5f}, vec3{0.0f, 0.0f, 1.0f}};
    const auto hit_inside = intersect(inside, s);
    CHECK(hit_inside.has_value());
    CHECK_NEAR(*hit_inside, 1.5f, eps);
    CHECK(is_near(point_at(inside, *hit_inside), vec3{0.0f, 0.0f, -4.0f}, eps));

    // Касание: луч на расстоянии радиуса от центра.
    const ray tangent{vec3{1.0f, 0.0f, 0.0f}, vec3{0.0f, 0.0f, -1.0f}};
    const auto hit_tangent = intersect(tangent, s);
    CHECK(hit_tangent.has_value());
    CHECK_NEAR(*hit_tangent, 5.0f, eps);

    // Промах: смещение в сторону больше радиуса.
    const ray miss{vec3{0.0f, 2.0f, 0.0f}, vec3{0.0f, 0.0f, -1.0f}};
    CHECK(!intersect(miss, s).has_value());
    const ray miss_side{vec3{1.01f, 0.0f, 0.0f}, vec3{0.0f, 0.0f, -1.0f}};
    CHECK(!intersect(miss_side, s).has_value());

    // Сфера позади луча.
    const ray away{vec3{0.0f, 0.0f, 0.0f}, vec3{0.0f, 0.0f, 1.0f}};
    CHECK(!intersect(away, s).has_value());
    // Луч уходит от сферы, стартуя перед ней.
    const ray retreat{vec3{0.0f, 0.0f, -2.0f}, vec3{0.0f, 0.0f, 1.0f}};
    CHECK(!intersect(retreat, s).has_value());

    // Нулевой радиус и луч, проходящий через центр: одно касание.
    const sphere point_s{vec3{0.0f, 0.0f, -3.0f}, 0.0f};
    const auto hit_point = intersect(r, point_s);
    CHECK(hit_point.has_value());
    CHECK_NEAR(*hit_point, 3.0f, eps);

    // Нулевое направление не задаёт луч.
    const ray still{vec3{0.0f, 0.0f, 0.0f}, vec3{0.0f, 0.0f, 0.0f}};
    CHECK(!intersect(still, s).has_value());

    // Наклонный луч мимо: из (3, 0, 0) вдоль (0, 0, -1) при сфере радиуса 1
    // в (0, 0, -5) промахивается.
    const ray side{vec3{3.0f, 0.0f, 0.0f}, vec3{0.0f, 0.0f, -1.0f}};
    CHECK(!intersect(side, s).has_value());

    // constexpr-проверка.
    constexpr sphere cs{vec3{0.0f, 0.0f, -5.0f}, 1.0f};
    constexpr ray cr{vec3{0.0f, 0.0f, 0.0f}, vec3{0.0f, 0.0f, -1.0f}};
    constexpr auto chit = intersect(cr, cs);
    static_assert(chit.has_value());
    static_assert(*chit > 3.999f && *chit < 4.001f);

    // double-вариант.
    const dsphere ds{dvec3{0.0, 0.0, -5.0}, 1.0};
    const dray dr{dvec3{0.0, 0.0, 0.0}, dvec3{0.0, 0.0, -1.0}};
    const auto dhit = intersect(dr, ds);
    CHECK(dhit.has_value());
    CHECK_NEAR(*dhit, 4.0, 1e-12);
}

GREMMATH_TEST(geometry_ray_aabb) {
    const aabb box{vec3{-1.0f, -1.0f, -1.0f}, vec3{1.0f, 1.0f, 1.0f}};

    // Снаружи вдоль оси: вход на t = 4, точка (-1, 0, 0).
    const ray r{vec3{-5.0f, 0.0f, 0.0f}, vec3{1.0f, 0.0f, 0.0f}};
    const auto hit = intersect(r, box);
    CHECK(hit.has_value());
    CHECK_NEAR(*hit, 4.0f, eps);
    CHECK(is_near(point_at(r, *hit), vec3{-1.0f, 0.0f, 0.0f}, eps));

    // Изнутри возвращается выход: из центра вдоль +X это t = 1.
    const ray inside{vec3{0.0f, 0.0f, 0.0f}, vec3{1.0f, 0.0f, 0.0f}};
    const auto hit_inside = intersect(inside, box);
    CHECK(hit_inside.has_value());
    CHECK_NEAR(*hit_inside, 1.0f, eps);

    // Только одна ненулевая компонента направления: по Y и Z луч лежит
    // в полосе, поэтому параллельные оси не мешают.
    const ray inside_y{vec3{0.0f, 0.0f, 0.0f}, vec3{0.0f, 1.0f, 0.0f}};
    const auto hit_y = intersect(inside_y, box);
    CHECK(hit_y.has_value());
    CHECK_NEAR(*hit_y, 1.0f, eps);

    // Параллельный оси луч вне полосы: мимо.
    const ray parallel_off{vec3{0.0f, 2.0f, 0.0f}, vec3{0.0f, 1.0f, 0.0f}};
    CHECK(!intersect(parallel_off, box).has_value());
    const ray parallel_z{vec3{0.0f, 0.0f, 3.0f}, vec3{0.0f, 0.0f, 1.0f}};
    CHECK(!intersect(parallel_z, box).has_value());

    // Луч направлен в сторону от бокса.
    const ray away{vec3{-5.0f, 0.0f, 0.0f}, vec3{-1.0f, 0.0f, 0.0f}};
    CHECK(!intersect(away, box).has_value());
    const ray away_side{vec3{-5.0f, 2.0f, 0.0f}, vec3{1.0f, 0.0f, 0.0f}};
    CHECK(!intersect(away_side, box).has_value());

    // Луч стартует на грани и смотрит наружу: пересечение при t = 0.
    const ray on_face{vec3{1.0f, 0.0f, 0.0f}, vec3{1.0f, 0.0f, 0.0f}};
    const auto hit_on = intersect(on_face, box);
    CHECK(hit_on.has_value());
    CHECK_NEAR(*hit_on, 0.0f, 0.0f);

    // Диагональный луч попадает точно в угол (-1, -1, 0).
    const ray corner{vec3{-2.0f, -2.0f, 0.0f}, vec3{1.0f, 1.0f, 0.0f}};
    const auto hit_corner = intersect(corner, box);
    CHECK(hit_corner.has_value());
    CHECK_NEAR(*hit_corner, 1.0f, eps);
    CHECK(is_near(point_at(corner, *hit_corner), vec3{-1.0f, -1.0f, 0.0f},
                  eps));

    // Ненормированное направление: параметр масштабируется.
    const ray fast{vec3{-5.0f, 0.0f, 0.0f}, vec3{2.0f, 0.0f, 0.0f}};
    const auto hit_fast = intersect(fast, box);
    CHECK(hit_fast.has_value());
    CHECK_NEAR(*hit_fast, 2.0f, eps);

    // Наклонный луч с ненулевыми всеми тремя компонентами.
    // Из (-3, 0, 0) вдоль (1, 0.5, -0.25): при x = -1 параметр t = 2,
    // тогда y = 1 (граница), z = -0.5 (внутри).
    const ray skew{vec3{-3.0f, 0.0f, 0.0f}, vec3{1.0f, 0.5f, -0.25f}};
    const auto hit_skew = intersect(skew, box);
    CHECK(hit_skew.has_value());
    CHECK_NEAR(*hit_skew, 2.0f, eps);
    CHECK(is_near(point_at(skew, *hit_skew), vec3{-1.0f, 1.0f, -0.5f}, eps));

    // Луч проходит мимо по диагонали: на входе в x-плиту y уже вне бокса.
    const ray skew_miss{vec3{-3.0f, 0.0f, 0.0f}, vec3{1.0f, 2.0f, 0.0f}};
    CHECK(!intersect(skew_miss, box).has_value());

    // Нулевое направление.
    const ray still{vec3{0.0f, 0.0f, 0.0f}, vec3{0.0f, 0.0f, 0.0f}};
    CHECK(!intersect(still, box).has_value());

    // Вырожденный бокс (плоский по Z) тоже пересекается.
    const aabb flat{vec3{-1.0f, -1.0f, 0.0f}, vec3{1.0f, 1.0f, 0.0f}};
    const ray through{vec3{0.0f, 0.0f, 2.0f}, vec3{0.0f, 0.0f, -1.0f}};
    const auto hit_flat = intersect(through, flat);
    CHECK(hit_flat.has_value());
    CHECK_NEAR(*hit_flat, 2.0f, eps);

    // constexpr-проверка.
    constexpr aabb cbox{vec3{-1.0f, -1.0f, -1.0f}, vec3{1.0f, 1.0f, 1.0f}};
    constexpr ray cr{vec3{-5.0f, 0.0f, 0.0f}, vec3{1.0f, 0.0f, 0.0f}};
    constexpr auto chit = intersect(cr, cbox);
    static_assert(chit.has_value());
    static_assert(*chit == 4.0f);

    // double-вариант.
    const daabb dbox{dvec3{-1.0, -1.0, -1.0}, dvec3{1.0, 1.0, 1.0}};
    const dray dr{dvec3{-5.0, 0.0, 0.0}, dvec3{1.0, 0.0, 0.0}};
    const auto dhit = intersect(dr, dbox);
    CHECK(dhit.has_value());
    CHECK_NEAR(*dhit, 4.0, 1e-12);
}

GREMMATH_TEST(geometry_ray_triangle) {
    const vec3 a{0.0f, 0.0f, 0.0f};
    const vec3 b{1.0f, 0.0f, 0.0f};
    const vec3 c{0.0f, 1.0f, 0.0f};

    // Прямое попадание в точку (0.25, 0.25, 0).
    const ray r{vec3{0.25f, 0.25f, 1.0f}, vec3{0.0f, 0.0f, -1.0f}};
    const auto hit = intersect(r, a, b, c);
    CHECK(hit.has_value());
    CHECK_NEAR(*hit, 1.0f, eps);
    CHECK(is_near(point_at(r, *hit), vec3{0.25f, 0.25f, 0.0f}, eps));

    // Обратная сторона: треугольник двусторонний.
    const ray from_below{vec3{0.25f, 0.25f, -1.0f}, vec3{0.0f, 0.0f, 1.0f}};
    const auto hit_below = intersect(from_below, a, b, c);
    CHECK(hit_below.has_value());
    CHECK_NEAR(*hit_below, 1.0f, eps);
    CHECK(is_near(point_at(from_below, *hit_below), vec3{0.25f, 0.25f, 0.0f},
                  eps));

    // Перестановка вершин (другая ориентация) не мешает попаданию.
    const auto hit_swapped = intersect(r, a, c, b);
    CHECK(hit_swapped.has_value());
    CHECK_NEAR(*hit_swapped, 1.0f, eps);

    // Точка на гипотенузе (u + v = 1) считается попаданием.
    const ray edge{vec3{0.5f, 0.5f, 2.0f}, vec3{0.0f, 0.0f, -1.0f}};
    const auto hit_edge = intersect(edge, a, b, c);
    CHECK(hit_edge.has_value());
    CHECK_NEAR(*hit_edge, 2.0f, eps);

    // Попадание точно в вершину.
    const ray vertex{vec3{0.0f, 0.0f, 3.0f}, vec3{0.0f, 0.0f, -1.0f}};
    const auto hit_vertex = intersect(vertex, a, b, c);
    CHECK(hit_vertex.has_value());
    CHECK_NEAR(*hit_vertex, 3.0f, eps);

    // Вне треугольника: за гипотенузой и за катетом.
    const ray outside_hyp{vec3{0.6f, 0.6f, 1.0f}, vec3{0.0f, 0.0f, -1.0f}};
    CHECK(!intersect(outside_hyp, a, b, c).has_value());
    const ray outside_x{vec3{-0.1f, 0.5f, 1.0f}, vec3{0.0f, 0.0f, -1.0f}};
    CHECK(!intersect(outside_x, a, b, c).has_value());
    const ray outside_y{vec3{0.5f, -0.1f, 1.0f}, vec3{0.0f, 0.0f, -1.0f}};
    CHECK(!intersect(outside_y, a, b, c).has_value());
    const ray outside_all{vec3{0.8f, 0.8f, 1.0f}, vec3{0.0f, 0.0f, -1.0f}};
    CHECK(!intersect(outside_all, a, b, c).has_value());

    // Треугольник позади луча.
    const ray away{vec3{0.25f, 0.25f, 1.0f}, vec3{0.0f, 0.0f, 1.0f}};
    CHECK(!intersect(away, a, b, c).has_value());
    const ray behind{vec3{0.25f, 0.25f, -1.0f}, vec3{0.0f, 0.0f, -1.0f}};
    CHECK(!intersect(behind, a, b, c).has_value());

    // Луч параллелен плоскости треугольника.
    const ray parallel{vec3{0.25f, 0.25f, 1.0f}, vec3{1.0f, 0.0f, 0.0f}};
    CHECK(!intersect(parallel, a, b, c).has_value());

    // Ненормированное направление: параметр вдвое меньше.
    const ray fast{vec3{0.25f, 0.25f, 2.0f}, vec3{0.0f, 0.0f, -2.0f}};
    const auto hit_fast = intersect(fast, a, b, c);
    CHECK(hit_fast.has_value());
    CHECK_NEAR(*hit_fast, 1.0f, eps);

    // Вырожденный треугольник (две вершины совпадают) не даёт пересечения.
    const ray through_degenerate{vec3{0.0f, 0.0f, 1.0f}, vec3{0.0f, 0.0f, -1.0f}};
    CHECK(!intersect(through_degenerate, a, a, c).has_value());

    // Треугольник в наклонной плоскости x + y + z = 1 с вершинами
    // (1, 0, 0), (0, 1, 0), (0, 0, 1). Луч из (0.2, 0.2, 0.2) вдоль (1, 1, 1)
    // попадает в центр (1/3, 1/3, 1/3) при t = 2/15.
    const vec3 ta{1.0f, 0.0f, 0.0f};
    const vec3 tb{0.0f, 1.0f, 0.0f};
    const vec3 tc{0.0f, 0.0f, 1.0f};
    const ray tr{vec3{0.2f, 0.2f, 0.2f}, vec3{1.0f, 1.0f, 1.0f}};
    const auto hit_slant = intersect(tr, ta, tb, tc);
    CHECK(hit_slant.has_value());
    CHECK_NEAR(*hit_slant, 2.0f / 15.0f, eps);
    CHECK(is_near(point_at(tr, *hit_slant),
                  vec3{1.0f / 3.0f, 1.0f / 3.0f, 1.0f / 3.0f}, 1e-4f));

    // constexpr-проверка.
    constexpr ray cr{vec3{0.25f, 0.25f, 1.0f}, vec3{0.0f, 0.0f, -1.0f}};
    constexpr auto chit = intersect(cr, vec3{0.0f, 0.0f, 0.0f},
                                    vec3{1.0f, 0.0f, 0.0f},
                                    vec3{0.0f, 1.0f, 0.0f});
    static_assert(chit.has_value());
    static_assert(*chit == 1.0f);

    // double-вариант.
    const dray dr{dvec3{0.25, 0.25, 1.0}, dvec3{0.0, 0.0, -1.0}};
    const auto dhit = intersect(dr, dvec3{0.0, 0.0, 0.0}, dvec3{1.0, 0.0, 0.0},
                                dvec3{0.0, 1.0, 0.0});
    CHECK(dhit.has_value());
    CHECK_NEAR(*dhit, 1.0, 1e-12);
}

GREMMATH_TEST(geometry_overlaps_volumes) {
    const aabb box{vec3{-1.0f, -1.0f, -1.0f}, vec3{1.0f, 1.0f, 1.0f}};

    // Два бокса: перекрытие, касание, разделение, вложение.
    CHECK(overlaps(box, aabb{vec3{0.0f, 0.0f, 0.0f}, vec3{2.0f, 2.0f, 2.0f}}));
    CHECK(overlaps(box, aabb{vec3{1.0f, 1.0f, 1.0f}, vec3{3.0f, 3.0f, 3.0f}}));
    CHECK(overlaps(box, aabb{vec3{1.0f, 0.0f, 0.0f}, vec3{2.0f, 2.0f, 2.0f}}));
    CHECK(overlaps(box, aabb{vec3{-0.5f, -0.5f, -0.5f}, vec3{0.5f, 0.5f, 0.5f}}));
    CHECK(!overlaps(box, aabb{vec3{1.01f, 0.0f, 0.0f}, vec3{2.0f, 2.0f, 2.0f}}));
    CHECK(!overlaps(box, aabb{vec3{0.0f, 0.0f, 1.01f}, vec3{2.0f, 2.0f, 3.0f}}));
    CHECK(!overlaps(box, aabb{vec3{2.0f, 2.0f, 2.0f}, vec3{3.0f, 3.0f, 3.0f}}));
    CHECK(overlaps(box, box));
    // Симметрия.
    const aabb far_box{vec3{0.5f, 0.5f, 0.5f}, vec3{2.0f, 2.0f, 2.0f}};
    CHECK(overlaps(box, far_box) == overlaps(far_box, box));

    // Две сферы: перекрытие, касание, разделение, вложение.
    const sphere s1{vec3{0.0f, 0.0f, 0.0f}, 1.0f};
    CHECK(overlaps(s1, sphere{vec3{1.5f, 0.0f, 0.0f}, 1.0f}));
    CHECK(overlaps(s1, sphere{vec3{2.0f, 0.0f, 0.0f}, 1.0f}));
    CHECK(overlaps(s1, sphere{vec3{3.0f, 0.0f, 0.0f}, 1.0f}) == false);
    CHECK(!overlaps(s1, sphere{vec3{2.01f, 0.0f, 0.0f}, 1.0f}));
    CHECK(overlaps(s1, sphere{vec3{0.0f, 0.0f, 0.0f}, 0.2f}));
    CHECK(overlaps(s1, s1));
    // Расстояние по диагонали: центр (1.5, 1.5, 0), расстояние sqrt(4.5)
    // больше 2 при радиусах 1 и 1, но меньше 2.5 при радиусе 1.5.
    CHECK(!overlaps(s1, sphere{vec3{1.5f, 1.5f, 0.0f}, 1.0f}));
    CHECK(overlaps(s1, sphere{vec3{1.5f, 1.5f, 0.0f}, 1.5f}));

    // Бокс и сфера.
    CHECK(overlaps(box, sphere{vec3{0.0f, 0.0f, 0.0f}, 0.1f}));
    CHECK(overlaps(sphere{vec3{0.0f, 0.0f, 0.0f}, 0.1f}, box));
    CHECK(overlaps(box, sphere{vec3{1.0f, 1.0f, 1.0f}, 0.0f})); // центр на углу
    CHECK(overlaps(box, sphere{vec3{1.5f, 0.0f, 0.0f}, 0.5f})); // касание грани
    CHECK(!overlaps(box, sphere{vec3{1.5f, 0.0f, 0.0f}, 0.49f}));
    CHECK(overlaps(box, sphere{vec3{2.0f, 2.0f, 2.0f}, 1.8f}));
    CHECK(!overlaps(box, sphere{vec3{2.0f, 2.0f, 2.0f}, 1.7f}));
    CHECK(!overlaps(box, sphere{vec3{0.0f, 3.0f, 0.0f}, 1.5f}));
    CHECK(overlaps(box, sphere{vec3{0.0f, 3.0f, 0.0f}, 2.5f}));

    // Перекрытия объёмов работают в constexpr.
    static_assert(overlaps(aabb{vec3{0.0f, 0.0f, 0.0f}, vec3{1.0f, 1.0f, 1.0f}},
                           aabb{vec3{1.0f, 0.0f, 0.0f}, vec3{2.0f, 1.0f, 1.0f}}));
    static_assert(!overlaps(aabb{vec3{0.0f, 0.0f, 0.0f}, vec3{1.0f, 1.0f, 1.0f}},
                            aabb{vec3{2.0f, 0.0f, 0.0f}, vec3{3.0f, 1.0f, 1.0f}}));
    static_assert(overlaps(sphere{vec3{0.0f, 0.0f, 0.0f}, 1.0f},
                           sphere{vec3{2.0f, 0.0f, 0.0f}, 1.0f}));
}

GREMMATH_TEST(geometry_frustum_from_perspective) {
    const float fovy = radians(60.0f);
    const float aspect = 1.0f;
    const float near_plane = 1.0f;
    const float far_plane = 10.0f;
    const float tan_half = std::tan(fovy / 2.0f); // ~0.57735

    // Диапазон [0, 1]: матрица perspective.
    const mat4 proj = mat4::perspective(fovy, aspect, near_plane, far_plane);
    const frustum f = frustum::from_view_projection(proj);

    // Все нормали единичные.
    for (int i = 0; i < 6; ++i) {
        CHECK_NEAR(length(f.planes[i].normal), 1.0f, 1e-5f);
    }

    // Точка перед камерой на оси взгляда лежит внутри: все расстояния >= 0.
    const vec3 inside_point{0.0f, 0.0f, -5.0f};
    for (int i = 0; i < 6; ++i) {
        CHECK(f.planes[i].signed_distance(inside_point) > 0.0f);
    }

    // Ближняя плоскость проходит через z = -1, дальняя через z = -10.
    // signed_distance на плоскости равно нулю.
    CHECK_NEAR(f.planes[4].signed_distance(vec3{0.0f, 0.0f, -near_plane}), 0.0f,
               1e-5f);
    CHECK_NEAR(f.planes[5].signed_distance(vec3{0.0f, 0.0f, -far_plane}), 0.0f,
               1e-5f);
    // Точка ближе ближней плоскости снаружи пирамиды.
    CHECK(f.planes[4].signed_distance(vec3{0.0f, 0.0f, -0.5f}) < 0.0f);
    // Точка дальше дальней плоскости снаружи.
    CHECK(f.planes[5].signed_distance(vec3{0.0f, 0.0f, -11.0f}) < 0.0f);

    // Боковые плоскости проходят через рёбра пирамиды на глубине z = -5.
    const float half_at_5 = 5.0f * tan_half * aspect;
    const float half_z_at_5 = 5.0f * tan_half;
    // левая: x = -half_at_5, правая: x = +half_at_5.
    CHECK_NEAR(f.planes[0].signed_distance(vec3{-half_at_5, 0.0f, -5.0f}), 0.0f,
               1e-4f);
    CHECK_NEAR(f.planes[1].signed_distance(vec3{half_at_5, 0.0f, -5.0f}), 0.0f,
               1e-4f);
    // нижняя: y = -half_z_at_5, верхняя: y = +half_z_at_5.
    CHECK_NEAR(f.planes[2].signed_distance(vec3{0.0f, -half_z_at_5, -5.0f}), 0.0f,
               1e-4f);
    CHECK_NEAR(f.planes[3].signed_distance(vec3{0.0f, half_z_at_5, -5.0f}), 0.0f,
               1e-4f);

    // Боксы: внутри, снаружи справа, снаружи сверху, сзади камеры,
    // перед ближней плоскостью.
    const aabb center_box =
        aabb::from_center_half_extents(vec3{0.0f, 0.0f, -5.0f},
                                       vec3{0.5f, 0.5f, 0.5f});
    CHECK(overlaps(f, center_box));
    const aabb right_box =
        aabb::from_center_half_extents(vec3{10.0f, 0.0f, -5.0f},
                                       vec3{0.5f, 0.5f, 0.5f});
    CHECK(!overlaps(f, right_box));
    const aabb top_box =
        aabb::from_center_half_extents(vec3{0.0f, 10.0f, -5.0f},
                                       vec3{0.5f, 0.5f, 0.5f});
    CHECK(!overlaps(f, top_box));
    const aabb behind_box =
        aabb::from_center_half_extents(vec3{0.0f, 0.0f, 5.0f},
                                       vec3{0.5f, 0.5f, 0.5f});
    CHECK(!overlaps(f, behind_box));
    const aabb before_near =
        aabb::from_center_half_extents(vec3{0.0f, 0.0f, -0.3f},
                                       vec3{0.5f, 0.5f, 0.5f});
    CHECK(!overlaps(f, before_near));
    const aabb beyond_far =
        aabb::from_center_half_extents(vec3{0.0f, 0.0f, -11.0f},
                                       vec3{0.5f, 0.5f, 0.5f});
    CHECK(!overlaps(f, beyond_far));
    // Бокс, пересекающий ближнюю плоскость, виден.
    const aabb crossing_near =
        aabb::from_center_half_extents(vec3{0.0f, 0.0f, -1.0f},
                                       vec3{0.5f, 0.5f, 0.5f});
    CHECK(overlaps(f, crossing_near));
    // Широкий бокс, частично входящий в пирамиду.
    const aabb wide_box =
        aabb::from_center_half_extents(vec3{5.0f, 0.0f, -5.0f},
                                       vec3{3.0f, 0.5f, 0.5f});
    CHECK(overlaps(f, wide_box));

    // Сферы.
    CHECK(overlaps(f, sphere{vec3{0.0f, 0.0f, -5.0f}, 0.5f}));
    CHECK(!overlaps(f, sphere{vec3{10.0f, 0.0f, -5.0f}, 1.0f}));
    CHECK(!overlaps(f, sphere{vec3{0.0f, 0.0f, 5.0f}, 1.0f}));
    // Сфера пересекает боковую плоскость: центр чуть правее границы.
    CHECK(overlaps(f, sphere{vec3{half_at_5 + 0.2f, 0.0f, -5.0f}, 0.5f}));
    // Сфера касается правой плоскости снаружи.
    CHECK(overlaps(f, sphere{vec3{half_at_5 + 0.5f, 0.0f, -5.0f}, 0.5f}));
    // Сфера целиком за правой плоскостью.
    CHECK(!overlaps(f, sphere{vec3{half_at_5 + 0.6f, 0.0f, -5.0f}, 0.5f}));
    // Сфера перед ближней плоскостью: целиком снаружи, если центр z = -0.2,
    // радиус 0.5: расстояние до ближней плоскости -0.8 меньше -0.5.
    CHECK(!overlaps(f, sphere{vec3{0.0f, 0.0f, -0.2f}, 0.5f}));
    // Сфера за дальней плоскостью.
    CHECK(!overlaps(f, sphere{vec3{0.0f, 0.0f, -10.6f}, 0.5f}));
    CHECK(overlaps(f, sphere{vec3{0.0f, 0.0f, -10.0f}, 0.5f}));

    // Диапазон [-1, 1]: матрица perspective_gl и явное указание диапазона.
    const mat4 proj_gl =
        mat4::perspective_gl(fovy, aspect, near_plane, far_plane);
    const frustum f_gl =
        frustum::from_view_projection(proj_gl, depth_range::negative_one_to_one);
    for (int i = 0; i < 6; ++i) {
        CHECK_NEAR(length(f_gl.planes[i].normal), 1.0f, 1e-5f);
        CHECK(is_near(f_gl.planes[i].normal, f.planes[i].normal, 1e-4f));
        CHECK_NEAR(f_gl.planes[i].d, f.planes[i].d, 1e-4f);
    }
    CHECK_NEAR(
        f_gl.planes[4].signed_distance(vec3{0.0f, 0.0f, -near_plane}), 0.0f,
        1e-5f);
    CHECK_NEAR(f_gl.planes[5].signed_distance(vec3{0.0f, 0.0f, -far_plane}), 0.0f,
               1e-5f);
    CHECK(overlaps(f_gl, center_box));
    CHECK(!overlaps(f_gl, right_box));
    CHECK(!overlaps(f_gl, behind_box));
    CHECK(overlaps(f_gl, sphere{vec3{0.0f, 0.0f, -5.0f}, 0.5f}));
    CHECK(!overlaps(f_gl, sphere{vec3{10.0f, 0.0f, -5.0f}, 1.0f}));

    // Явный диапазон по умолчанию совпадает с zero_to_one.
    const frustum f_default = frustum::from_view_projection(
        proj, depth_range::zero_to_one);
    for (int i = 0; i < 6; ++i) {
        CHECK_NEAR(f_default.planes[i].d, f.planes[i].d, 0.0f);
    }

    // Правильный диапазон важен: если к матрице perspective_gl применить
    // извлечение для [0, 1], ближняя плоскость окажется не на своём месте
    // (она не будет проходить через z = -1).
    const frustum wrong = frustum::from_view_projection(proj_gl);
    CHECK(std::fabs(wrong.planes[4].signed_distance(vec3{0.0f, 0.0f, -1.0f})) >
          0.1f);
}

GREMMATH_TEST(geometry_frustum_with_view_and_ortho) {
    // Камера стоит в (0, 0, 5) и смотрит в начало координат.
    const vec3 eye{0.0f, 0.0f, 5.0f};
    const vec3 target{0.0f, 0.0f, 0.0f};
    const vec3 up{0.0f, 1.0f, 0.0f};
    const mat4 view = mat4::look_at(eye, target, up);
    const mat4 proj = mat4::perspective(radians(60.0f), 1.0f, 0.5f, 20.0f);
    const mat4 vp = proj * view;
    const frustum f = frustum::from_view_projection(vp);

    // Бокс в начале координат виден, бокс далеко сбоку нет, бокс за
    // камерой нет.
    CHECK(overlaps(f, aabb{vec3{-0.5f, -0.5f, -0.5f}, vec3{0.5f, 0.5f, 0.5f}}));
    CHECK(!overlaps(f, aabb{vec3{10.0f, 0.0f, 0.0f}, vec3{11.0f, 1.0f, 1.0f}}));
    CHECK(!overlaps(f, aabb{vec3{-0.5f, -0.5f, 6.0f}, vec3{0.5f, 0.5f, 7.0f}}));
    CHECK(overlaps(f, sphere{vec3{0.0f, 0.0f, 0.0f}, 0.5f}));
    CHECK(!overlaps(f, sphere{vec3{10.0f, 0.0f, 0.0f}, 1.0f}));
    // Сфера позади камеры (камера в z = 5, смотрит в -Z).
    CHECK(!overlaps(f, sphere{vec3{0.0f, 0.0f, 6.0f}, 0.5f}));

    // Ортографическая проекция [0, 1] и [-1, 1].
    for (int variant = 0; variant < 2; ++variant) {
        const bool gl = variant == 1;
        const mat4 o = gl ? mat4::ortho_gl(-2.0f, 2.0f, -1.0f, 1.0f, 1.0f, 10.0f)
                          : mat4::ortho(-2.0f, 2.0f, -1.0f, 1.0f, 1.0f, 10.0f);
        const frustum fo = frustum::from_view_projection(
            o, gl ? depth_range::negative_one_to_one : depth_range::zero_to_one);

        // Внутренний бокс: x в [-2, 2], y в [-1, 1], z в [-10, -1].
        CHECK(overlaps(fo, aabb{vec3{-0.5f, -0.5f, -5.0f},
                                vec3{0.5f, 0.5f, -4.5f}}));
        CHECK(overlaps(fo, aabb{vec3{-2.0f, -1.0f, -10.0f},
                                vec3{2.0f, 1.0f, -1.0f}}));
        // Снаружи по X, по Y, ближе ближней плоскости, дальше дальней.
        CHECK(!overlaps(fo, aabb{vec3{3.0f, -0.5f, -5.0f},
                                 vec3{4.0f, 0.5f, -4.5f}}));
        CHECK(!overlaps(fo, aabb{vec3{-0.5f, 2.0f, -5.0f},
                                 vec3{0.5f, 3.0f, -4.5f}}));
        CHECK(!overlaps(fo, aabb{vec3{-0.5f, -0.5f, -0.5f},
                                 vec3{0.5f, 0.5f, 0.5f}}));
        CHECK(!overlaps(fo, aabb{vec3{-0.5f, -0.5f, -11.0f},
                                 vec3{0.5f, 0.5f, -10.5f}}));
        CHECK(overlaps(fo, sphere{vec3{0.0f, 0.0f, -5.0f}, 0.5f}));
        CHECK(!overlaps(fo, sphere{vec3{3.0f, 0.0f, -5.0f}, 0.5f}));
        // У ортографической пирамиды ближняя плоскость z = -1,
        // дальняя z = -10.
        CHECK_NEAR(fo.planes[4].signed_distance(vec3{0.0f, 0.0f, -1.0f}), 0.0f,
                   1e-5f);
        CHECK_NEAR(fo.planes[5].signed_distance(vec3{0.0f, 0.0f, -10.0f}), 0.0f,
                   1e-5f);
    }
}

GREMMATH_TEST(geometry_double_frustum) {
    const dmat4 proj =
        dmat4::perspective(radians(60.0), 1.0, 1.0, 10.0);
    const dfrustum f = dfrustum::from_view_projection(proj);
    const daabb box = daabb::from_center_half_extents(
        dvec3{0.0, 0.0, -5.0}, dvec3{0.5, 0.5, 0.5});
    CHECK(overlaps(f, box));
    const daabb outside = daabb::from_center_half_extents(
        dvec3{10.0, 0.0, -5.0}, dvec3{0.5, 0.5, 0.5});
    CHECK(!overlaps(f, outside));
    const dsphere ds{dvec3{0.0, 0.0, -5.0}, 0.5};
    CHECK(overlaps(f, ds));
    const dsphere ds_out{dvec3{10.0, 0.0, -5.0}, 1.0};
    CHECK(!overlaps(f, ds_out));
    for (int i = 0; i < 6; ++i) {
        CHECK(is_near(length(f.planes[i].normal), 1.0, 1e-12));
    }
}
