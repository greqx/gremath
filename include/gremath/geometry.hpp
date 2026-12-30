/**
 * @file geometry.hpp
 * @brief Простые трёхмерные геометрические объекты, пересечения и перекрытия.
 *
 * gremath: лёгкая математическая библиотека на C++ без внешних зависимостей.
 * Copyright (c) 2026 Greg
 * SPDX-License-Identifier: MIT
 *
 * Файл geometry.hpp описывает простые трёхмерные геометрические объекты
 * и операции над ними: луч, отрезок, плоскость, параллелепипед (AABB), сферу
 * и пирамиду видимости (frustum). Здесь же собраны пересечения луча с этими
 * объектами и проверки перекрытия объёмов.
 *
 * Все типы шаблонные по скаляру T, но рассчитаны на float и double: формулы
 * используют деление, корни и допуски. Готовые имена без суффикса (ray, plane,
 * aabb, sphere, frustum, segment) соответствуют float, имена с буквой d
 * в начале (dray, dplane, ...) соответствуют double.
 *
 * Объекты это обычные агрегаты, поэтому их можно создавать списком:
 * @code
 * ray r{{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f}};
 * aabb box{{-1.0f, -1.0f, -1.0f}, {1.0f, 1.0f, 1.0f}};
 * @endcode
 * Нулевые значения по умолчанию опасны только для direction и normal:
 * нулевое направление не задаёт луч, нулевая нормаль не задаёт плоскость.
 */

#pragma once

#include "mat.hpp"

#include <limits>
#include <optional>
#include <type_traits>

namespace gremath {

/**
 * @brief Диапазон глубины в нормализованных координатах устройства.
 *
 * От него зависит извлечение ближней и дальней плоскостей из матрицы вида
 * и проекции.
 */
enum class depth_range {
    zero_to_one,         ///< Vulkan, Direct3D: ближняя плоскость даёт 0, дальняя 1.
    negative_one_to_one, ///< OpenGL: ближняя плоскость даёт -1, дальняя 1.
};

// ---------------------------------------------------------------------------
// Луч и отрезок
// ---------------------------------------------------------------------------

/**
 * @brief Луч: начало origin и направление direction.
 *
 * Направление не обязано быть единичным, но от его длины зависит параметр t
 * в функциях пересечения: точка на луче равна origin + direction * t.
 * Единичное направление делает t расстоянием вдоль луча.
 *
 * @tparam T Тип скаляра, float или double.
 */
template <typename T>
struct ray_t {
    static_assert(std::is_floating_point_v<T>,
                  "gremath::ray_t требует float или double");

    vec<T, 3> origin{};    ///< Начало луча.
    vec<T, 3> direction{}; ///< Направление, не нулевое.
};

using ray = ray_t<float>;   ///< Луч float.
using dray = ray_t<double>; ///< Луч double.

/**
 * @brief Отрезок прямой между точками a и b.
 *
 * Параметр t в [0, 1] пробегает отрезок от a до b.
 *
 * @tparam T Тип скаляра, float или double.
 */
template <typename T>
struct segment_t {
    static_assert(std::is_floating_point_v<T>,
                  "gremath::segment_t требует float или double");

    vec<T, 3> a{}; ///< Начало отрезка.
    vec<T, 3> b{}; ///< Конец отрезка.
};

using segment = segment_t<float>;   ///< Отрезок float.
using dsegment = segment_t<double>; ///< Отрезок double.

// ---------------------------------------------------------------------------
// Плоскость
// ---------------------------------------------------------------------------

/**
 * @brief Плоскость, заданная уравнением dot(normal, p) + d = 0.
 *
 * Нормаль normal не обязана быть единичной для самих уравнений, но для
 * signed_distance геометрический смысл расстояния появляется только при
 * единичной нормали. Функции from_point_normal и from_points нормализуют её.
 * Положительная сторона это та, куда указывает normal.
 *
 * @tparam T Тип скаляра, float или double.
 */
template <typename T>
struct plane_t {
    static_assert(std::is_floating_point_v<T>,
                  "gremath::plane_t требует float или double");

    vec<T, 3> normal{}; ///< Нормаль к плоскости.
    T d{};              ///< Свободный член уравнения.

    /**
     * @brief Плоскость через точку point с заданной нормалью.
     *
     * Нормаль приводится к единичной длине. Нулевая нормаль не задаёт
     * плоскость, результат будет содержать NaN.
     *
     * @param point Точка на плоскости.
     * @param n_in Ненулевая нормаль.
     * @return Плоскость с единичной нормалью.
     */
    static constexpr plane_t from_point_normal(const vec<T, 3>& point,
                                               const vec<T, 3>& n_in) noexcept {
        const vec<T, 3> n = normalize(n_in);
        return plane_t{n, -dot(n, point)};
    }

    /**
     * @brief Плоскость через три точки a, b, c.
     *
     * Нормаль считается как normalize((b - a) cross (c - a)), то есть по
     * правилу правой руки: если смотреть на треугольник со стороны нормали,
     * вершины идут против часовой стрелки. Точки не должны лежать на одной
     * прямой.
     *
     * @param a Первая точка.
     * @param b Вторая точка.
     * @param c Третья точка.
     * @return Плоскость через три точки.
     */
    static constexpr plane_t from_points(const vec<T, 3>& a, const vec<T, 3>& b,
                                         const vec<T, 3>& c) noexcept {
        const vec<T, 3> n = normalize(cross(b - a, c - a));
        return plane_t{n, -dot(n, a)};
    }

    /**
     * @brief Знаковая дистанция от плоскости до точки: dot(normal, point) + d.
     *
     * Для единичной нормали она равна расстоянию со знаком: плюс со стороны
     * нормали, минус с противоположной стороны, ноль на плоскости.
     *
     * @param point Проверяемая точка.
     * @return Знаковая дистанция.
     */
    constexpr T signed_distance(const vec<T, 3>& point) const noexcept {
        return dot(normal, point) + d;
    }
};

using plane = plane_t<float>;   ///< Плоскость float.
using dplane = plane_t<double>; ///< Плоскость double.

// ---------------------------------------------------------------------------
// Параллелепипед и сфера
// ---------------------------------------------------------------------------

/**
 * @brief Параллелепипед, выровненный по осям (axis-aligned bounding box).
 *
 * Задаётся двумя противоположными углами min и max, причём ожидается
 * min[i] <= max[i] по каждой оси. Если компоненты перепутаны местами,
 * проверки пересечения будут работать неверно.
 *
 * @tparam T Тип скаляра, float или double.
 */
template <typename T>
struct aabb_t {
    static_assert(std::is_floating_point_v<T>,
                  "gremath::aabb_t требует float или double");

    vec<T, 3> min{}; ///< Угол с минимальными координатами.
    vec<T, 3> max{}; ///< Противоположный угол с максимальными координатами.

    /**
     * @brief Построение по центру и половинам размеров.
     *
     * half_extents это половина ширины, высоты и глубины: полный размер
     * равен 2 * half_extents.
     *
     * @param c Центр.
     * @param h Половины размеров по осям.
     * @return Параллелепипед.
     */
    static constexpr aabb_t from_center_half_extents(
        const vec<T, 3>& c, const vec<T, 3>& h) noexcept {
        return aabb_t{c - h, c + h};
    }

    /**
     * @brief Центр параллелепипеда, середина между min и max.
     * @return Центр.
     */
    constexpr vec<T, 3> center() const noexcept {
        return (min + max) * T{0.5};
    }

    /**
     * @brief Половины размеров по осям, то есть (max - min) / 2.
     * @return Половины размеров.
     */
    constexpr vec<T, 3> half_extents() const noexcept {
        return (max - min) * T{0.5};
    }

    /**
     * @brief Проверка, что точка лежит внутри или на границе параллелепипеда.
     * @param p Проверяемая точка.
     * @return true, если точка внутри или на границе.
     */
    constexpr bool contains(const vec<T, 3>& p) const noexcept {
        return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y &&
               p.z >= min.z && p.z <= max.z;
    }
};

using aabb = aabb_t<float>;   ///< Параллелепипед float.
using daabb = aabb_t<double>; ///< Параллелепипед double.

/**
 * @brief Сфера с центром center и радиусом radius.
 *
 * Отрицательный радиус не имеет геометрического смысла, ожидается
 * radius >= 0.
 *
 * @tparam T Тип скаляра, float или double.
 */
template <typename T>
struct sphere_t {
    static_assert(std::is_floating_point_v<T>,
                  "gremath::sphere_t требует float или double");

    vec<T, 3> center{}; ///< Центр сферы.
    T radius{};         ///< Радиус.

    /**
     * @brief Точка внутри сферы или на её поверхности.
     *
     * Корень не вычисляется: сравниваются квадраты расстояний.
     *
     * @param p Проверяемая точка.
     * @return true, если точка внутри или на поверхности.
     */
    constexpr bool contains(const vec<T, 3>& p) const noexcept {
        return length_sq(p - center) <= radius * radius;
    }
};

using sphere = sphere_t<float>;   ///< Сфера float.
using dsphere = sphere_t<double>; ///< Сфера double.

// ---------------------------------------------------------------------------
// Внутренние детали извлечения плоскостей
// ---------------------------------------------------------------------------

/**
 * @brief Внутренние детали библиотеки.
 * @internal
 */
namespace detail {

/**
 * @brief Строка row матрицы 4x4, собранная из элементов столбцов.
 * @internal
 *
 * В хранении по столбцам строка не лежит в памяти подряд, поэтому
 * приходится собирать её вручную.
 *
 * @param m Матрица.
 * @param row Номер строки.
 * @return Вектор из элементов строки.
 */
template <typename T>
constexpr vec<T, 4> row4(const mat<T, 4>& m, int row) noexcept {
    return vec<T, 4>{m[0][row], m[1][row], m[2][row], m[3][row]};
}

/**
 * @brief Плоскость из четырёх коэффициентов (a, b, c, d).
 * @internal
 *
 * Уравнение: a*x + b*y + c*z + d = 0. Все коэффициенты делятся на длину
 * вектора (a, b, c), чтобы нормаль стала единичной. Если нормаль нулевая,
 * возвращается нулевая плоскость: такая плоскость ничего не отсекает.
 *
 * @param v Коэффициенты (a, b, c, d).
 * @return Плоскость с единичной нормалью.
 */
template <typename T>
constexpr plane_t<T> normalized_plane(const vec<T, 4>& v) noexcept {
    const T len = detail::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    if (len == T{0}) {
        return plane_t<T>{};
    }
    const T inv = T{1} / len;
    return plane_t<T>{vec<T, 3>{v.x * inv, v.y * inv, v.z * inv}, v.w * inv};
}

} // namespace detail

// ---------------------------------------------------------------------------
// Пирамида видимости
// ---------------------------------------------------------------------------

/**
 * @brief Пирамида видимости (frustum) камеры: шесть плоскостей.
 *
 * Порядок плоскостей фиксирован:
 * 0 левая, 1 правая, 2 нижняя, 3 верхняя, 4 ближняя, 5 дальняя.
 * Нормали всех плоскостей единичные и направлены внутрь пирамиды, поэтому
 * точка внутри даёт неотрицательное signed_distance для каждой плоскости.
 *
 * @tparam T Тип скаляра, float или double.
 */
template <typename T>
struct frustum_t {
    static_assert(std::is_floating_point_v<T>,
                  "gremath::frustum_t требует float или double");

    plane_t<T> planes[6]{}; ///< Левая, правая, нижняя, верхняя, ближняя, дальняя.

    /**
     * @brief Построение пирамиды по матрице вида и проекции (view * projection).
     *
     * Метод Грибба и Хартманна: точка внутри пирамиды удовлетворяет четырём
     * условиям в координатах клипа:
     * @code
     * -w <= x <= w,  -w <= y <= w,  0 <= z <= w  (для диапазона [0, 1])
     * @endcode
     * либо -w <= z <= w для диапазона [-1, 1]. Каждое двойное неравенство
     * даёт две плоскости. Коэффициенты плоскостей получаются сложением
     * и вычитанием строк матрицы:
     * @code
     * левая:    строка 3 + строка 0
     * правая:   строка 3 - строка 0
     * нижняя:   строка 3 + строка 1
     * верхняя:  строка 3 - строка 1
     * ближняя:  строка 2               ([0, 1])
     *           или строка 3 + строка 2 ([-1, 1])
     * дальняя:  строка 3 - строка 2
     * @endcode
     * Здесь строка это строка матрицы 4x4, а не столбец: в памяти матрица
     * лежит по столбцам, поэтому строки собираются через detail::row4.
     *
     * Параметр range сообщает, какой диапазон глубины у матрицы проекции.
     * По умолчанию [0, 1], как у mat::perspective. Для матриц на основе
     * mat::perspective_gl нужно передать depth_range::negative_one_to_one.
     * Боковые плоскости от диапазона глубины не зависят.
     *
     * После получения коэффициентов каждая плоскость нормализуется, иначе
     * signed_distance возвращала бы расстояние, умноженное на длину нормали.
     *
     * @param vp Матрица вида и проекции (view * projection).
     * @param range Диапазон глубины матрицы проекции.
     * @return Пирамида видимости.
     */
    static constexpr frustum_t from_view_projection(
        const mat<T, 4>& vp,
        depth_range range = depth_range::zero_to_one) noexcept {
        const vec<T, 4> r0 = detail::row4(vp, 0);
        const vec<T, 4> r1 = detail::row4(vp, 1);
        const vec<T, 4> r2 = detail::row4(vp, 2);
        const vec<T, 4> r3 = detail::row4(vp, 3);

        frustum_t f{};
        f.planes[0] = detail::normalized_plane(r3 + r0); // левая
        f.planes[1] = detail::normalized_plane(r3 - r0); // правая
        f.planes[2] = detail::normalized_plane(r3 + r1); // нижняя
        f.planes[3] = detail::normalized_plane(r3 - r1); // верхняя
        if (range == depth_range::zero_to_one) {
            f.planes[4] = detail::normalized_plane(r2);      // ближняя
            f.planes[5] = detail::normalized_plane(r3 - r2); // дальняя
        } else {
            f.planes[4] = detail::normalized_plane(r3 + r2); // ближняя
            f.planes[5] = detail::normalized_plane(r3 - r2); // дальняя
        }
        return f;
    }
};

using frustum = frustum_t<float>;   ///< Пирамида видимости float.
using dfrustum = frustum_t<double>; ///< Пирамида видимости double.

// ---------------------------------------------------------------------------
// Точки на луче и отрезке
// ---------------------------------------------------------------------------

/**
 * @brief Точка на луче на расстоянии t вдоль направления: origin + direction * t.
 * @param r Луч.
 * @param t Параметр вдоль направления.
 * @return Точка на луче.
 */
template <typename T>
constexpr vec<T, 3> point_at(const ray_t<T>& r, T t) noexcept {
    return r.origin + r.direction * t;
}

/**
 * @brief Точка на отрезке при параметре t: a + (b - a) * t.
 *
 * При t = 0 это a, при t = 1 это b, промежуточные значения дают точки
 * внутри отрезка.
 *
 * @param s Отрезок.
 * @param t Параметр от 0 до 1.
 * @return Точка на отрезке.
 */
template <typename T>
constexpr vec<T, 3> point_at(const segment_t<T>& s, T t) noexcept {
    return s.a + (s.b - s.a) * t;
}

/**
 * @brief Длина отрезка, то есть расстояние между его концами.
 * @param s Отрезок.
 * @return Длина.
 */
template <typename T>
constexpr T length(const segment_t<T>& s) noexcept {
    return length(s.b - s.a);
}

/**
 * @brief Середина отрезка.
 * @param s Отрезок.
 * @return Середина.
 */
template <typename T>
constexpr vec<T, 3> midpoint(const segment_t<T>& s) noexcept {
    return (s.a + s.b) * T{0.5};
}

// ---------------------------------------------------------------------------
// Пересечение луча с объектами
// ---------------------------------------------------------------------------
//
// Все функции intersect возвращают std::optional<T>: значение есть, если луч
// встретил объект, и равно параметру t ближайшей точки пересечения вдоль луча
// (t >= 0). Если пересечения нет, возвращается std::nullopt.
// Для единичного направления t равно расстоянию. Касание считается
// пересечением. Точки позади начала луча (t < 0) не учитываются.

/**
 * @brief Пересечение луча с плоскостью.
 *
 * Подставляем точку луча p = origin + direction * t в уравнение плоскости
 * dot(normal, p) + d = 0 и получаем:
 * @code
 * t = -(dot(normal, origin) + d) / dot(normal, direction)
 * @endcode
 * Если направление почти параллельно плоскости, знаменатель близок к нулю,
 * и пересечения нет. Порог параллельности задаётся относительно длин нормали
 * и направления, поэтому функция работает и с неединичной нормалью. Случай,
 * когда луч лежит в плоскости, тоже даёт нулевой знаменатель; такая
 * неопределённость трактуется как отсутствие пересечения.
 *
 * @param r Луч.
 * @param pl Плоскость.
 * @return Параметр t пересечения или std::nullopt.
 */
template <typename T>
constexpr std::optional<T> intersect(const ray_t<T>& r,
                                     const plane_t<T>& pl) noexcept {
    const T denom = dot(pl.normal, r.direction);
    const T scale = length(pl.normal) * length(r.direction);
    const T eps = T{8} * std::numeric_limits<T>::epsilon();
    const T abs_denom = denom < T{0} ? -denom : denom;
    if (scale == T{0} || abs_denom <= eps * scale) {
        return std::nullopt;
    }
    const T t = -(dot(pl.normal, r.origin) + pl.d) / denom;
    if (t < T{0}) {
        return std::nullopt;
    }
    return t;
}

/**
 * @brief Пересечение луча со сферой.
 *
 * Квадратное уравнение получается из |origin + direction * t - center|^2 = r^2.
 * Обозначим oc = origin - center, тогда:
 * @code
 * a = dot(direction, direction)
 * b = 2 * dot(oc, direction)
 * c = dot(oc, oc) - radius^2
 * disc = b^2 - 4ac
 * @endcode
 * При disc < 0 пересечений нет. Иначе есть два корня t0 <= t1: t0 это вход
 * в сферу, t1 выход из неё. Возвращается ближайший неотрицательный корень.
 * Если начало луча внутри сферы, t0 отрицателен, и возвращается t1:
 * расстояние до выхода из сферы. Касание даёт disc = 0 и один корень.
 *
 * @param r Луч.
 * @param s Сфера.
 * @return Параметр t пересечения или std::nullopt.
 */
template <typename T>
constexpr std::optional<T> intersect(const ray_t<T>& r,
                                     const sphere_t<T>& s) noexcept {
    const vec<T, 3> oc = r.origin - s.center;
    const T a = dot(r.direction, r.direction);
    if (a == T{0}) {
        return std::nullopt;
    }
    const T b = T{2} * dot(oc, r.direction);
    const T c = dot(oc, oc) - s.radius * s.radius;
    const T disc = b * b - T{4} * a * c;
    if (disc < T{0}) {
        return std::nullopt;
    }
    const T root = detail::sqrt(disc);
    const T t0 = (-b - root) / (T{2} * a);
    const T t1 = (-b + root) / (T{2} * a);
    if (t0 >= T{0}) {
        return t0;
    }
    if (t1 >= T{0}) {
        return t1;
    }
    return std::nullopt;
}

/**
 * @brief Пересечение луча с параллелепипедом по методу плит (slab method).
 *
 * Для каждой оси отдельно рассматривается полоса между min[i] и max[i].
 * Луч входит в полосу при одном значении t и выходит при другом. Пересечение
 * всех трёх полос даёт отрезок [tmin, tmax], где луч находится внутри
 * параллелепипеда. Если tmin > tmax хотя бы для одной оси, пересечения нет.
 *
 * Если компонента направления равна нулю, луч не движется вдоль этой оси.
 * Тогда он либо уже лежит между min[i] и max[i], либо не попадёт в плиту
 * никогда. Деление на ноль в этом случае не выполняется.
 *
 * Возвращается ближайшая точка впереди начала луча: снаружи это вход (tmin),
 * изнутри выход (tmax). Если луч направлен от параллелепипеда, оба конца
 * имеют t < 0, и возвращается std::nullopt.
 *
 * @param r Луч.
 * @param box Параллелепипед.
 * @return Параметр t пересечения или std::nullopt.
 */
template <typename T>
constexpr std::optional<T> intersect(const ray_t<T>& r,
                                     const aabb_t<T>& box) noexcept {
    if (length_sq(r.direction) == T{0}) {
        return std::nullopt;
    }
    const T inf = std::numeric_limits<T>::infinity();
    T tmin = -inf;
    T tmax = inf;
    for (int i = 0; i < 3; ++i) {
        const T origin = r.origin[i];
        const T dir = r.direction[i];
        const T lo = box.min[i];
        const T hi = box.max[i];
        if (dir == T{0}) {
            if (origin < lo || origin > hi) {
                return std::nullopt;
            }
            continue;
        }
        T t1 = (lo - origin) / dir;
        T t2 = (hi - origin) / dir;
        if (t1 > t2) {
            const T tmp = t1;
            t1 = t2;
            t2 = tmp;
        }
        if (t1 > tmin) {
            tmin = t1;
        }
        if (t2 < tmax) {
            tmax = t2;
        }
        if (tmin > tmax) {
            return std::nullopt;
        }
    }
    if (tmax < T{0}) {
        return std::nullopt;
    }
    return tmin >= T{0} ? tmin : tmax;
}

/**
 * @brief Пересечение луча с треугольником по алгоритму Мёллера и Трумбора.
 *
 * Треугольник задан вершинами a, b, c. Алгоритм работает с обеих сторон:
 * задние грани не отсекаются, поэтому ориентация вершин на результат
 * не влияет. Находятся барицентрические координаты u и v точки пересечения:
 * точка внутри треугольника, если u >= 0, v >= 0 и u + v <= 1. Затем
 * вычисляется t вдоль луча.
 *
 * Вырожденный случай, когда луч параллелен плоскости треугольника или
 * треугольник вырожден в отрезок, определяется по определителю: он
 * сравнивается с допуском, пропорциональным длинам рёбер и направления.
 * Такой допуск не зависит от масштаба сцены.
 *
 * @param r Луч.
 * @param a Первая вершина треугольника.
 * @param b Вторая вершина треугольника.
 * @param c Третья вершина треугольника.
 * @return Параметр t пересечения или std::nullopt.
 */
template <typename T>
constexpr std::optional<T> intersect(const ray_t<T>& r, const vec<T, 3>& a,
                                     const vec<T, 3>& b,
                                     const vec<T, 3>& c) noexcept {
    const vec<T, 3> e1 = b - a;
    const vec<T, 3> e2 = c - a;
    const vec<T, 3> pvec = cross(r.direction, e2);
    const T det = dot(e1, pvec);

    const T scale = length(e1) * length(e2) * length(r.direction);
    const T eps = T{8} * std::numeric_limits<T>::epsilon();
    const T abs_det = det < T{0} ? -det : det;
    if (scale == T{0} || abs_det <= eps * scale) {
        return std::nullopt;
    }

    const T inv_det = T{1} / det;
    const vec<T, 3> tvec = r.origin - a;
    const T u = dot(tvec, pvec) * inv_det;
    if (u < T{0} || u > T{1}) {
        return std::nullopt;
    }

    const vec<T, 3> qvec = cross(tvec, e1);
    const T v = dot(r.direction, qvec) * inv_det;
    if (v < T{0} || u + v > T{1}) {
        return std::nullopt;
    }

    const T t = dot(e2, qvec) * inv_det;
    if (t < T{0}) {
        return std::nullopt;
    }
    return t;
}

// ---------------------------------------------------------------------------
// Перекрытие объёмов
// ---------------------------------------------------------------------------
//
// Функции overlaps отвечают на вопрос, пересекаются ли два объёма.
// Касание границ считается перекрытием.

/**
 * @brief Перекрытие двух параллелепипедов.
 *
 * Два AABB перекрываются, если их проекции на каждую из трёх осей
 * перекрываются. Достаточно проверить, что ни по одной оси один бокс
 * не лежит целиком левее другого.
 *
 * @param a Первый параллелепипед.
 * @param b Второй параллелепипед.
 * @return true, если боксы перекрываются или касаются.
 */
template <typename T>
constexpr bool overlaps(const aabb_t<T>& a, const aabb_t<T>& b) noexcept {
    for (int i = 0; i < 3; ++i) {
        if (a.max[i] < b.min[i] || b.max[i] < a.min[i]) {
            return false;
        }
    }
    return true;
}

/**
 * @brief Перекрытие двух сфер.
 *
 * Две сферы перекрываются, если расстояние между центрами не больше суммы
 * радиусов. Обе части возводятся в квадрат, корень не нужен.
 *
 * @param a Первая сфера.
 * @param b Вторая сфера.
 * @return true, если сферы перекрываются или касаются.
 */
template <typename T>
constexpr bool overlaps(const sphere_t<T>& a, const sphere_t<T>& b) noexcept {
    const T sum = a.radius + b.radius;
    return length_sq(a.center - b.center) <= sum * sum;
}

/**
 * @brief Перекрытие параллелепипеда и сферы.
 *
 * Сфера и параллелепипед перекрываются, если ближайшая к центру сферы точка
 * бокса находится от центра не дальше радиуса. Ближайшая точка получается
 * ограничением координат центра границами бокса: clamp(center, min, max).
 * Если центр внутри бокса, эта точка совпадает с центром и расстояние равно
 * нулю.
 *
 * @param box Параллелепипед.
 * @param s Сфера.
 * @return true, если объекты перекрываются или касаются.
 */
template <typename T>
constexpr bool overlaps(const aabb_t<T>& box, const sphere_t<T>& s) noexcept {
    const vec<T, 3> closest = clamp(s.center, box.min, box.max);
    return length_sq(s.center - closest) <= s.radius * s.radius;
}

/**
 * @brief Тот же тест, что overlaps(box, s), с обратным порядком аргументов.
 * @param s Сфера.
 * @param box Параллелепипед.
 * @return true, если объекты перекрываются или касаются.
 */
template <typename T>
constexpr bool overlaps(const sphere_t<T>& s, const aabb_t<T>& box) noexcept {
    return overlaps(box, s);
}

/**
 * @brief Перекрытие параллелепипеда и пирамиды видимости.
 *
 * Для каждой плоскости пирамиды берётся положительная вершина бокса: тот
 * угол, который дальше всех выдвинут в сторону внутренней нормали плоскости.
 * Если даже эта вершина лежит снаружи (signed_distance < 0), то и весь бокс
 * снаружи, перекрытия нет. Если для всех шести плоскостей положительная
 * вершина внутри, бокс может пересекать пирамиду, и функция возвращает true.
 *
 * Тест консервативный: для бокса, который находится снаружи рядом с ребром
 * или углом пирамиды, он может вернуть true. Ложных отрицаний нет, поэтому
 * для отсечения невидимого этого достаточно. Точный тест потребовал бы
 * проверять рёбра бокса против рёбер пирамиды.
 *
 * Ожидается, что плоскости получены из from_view_projection и их нормали
 * направлены внутрь.
 *
 * @param f Пирамида видимости.
 * @param box Параллелепипед.
 * @return true, если бокс может пересекать пирамиду.
 */
template <typename T>
constexpr bool overlaps(const frustum_t<T>& f, const aabb_t<T>& box) noexcept {
    for (int i = 0; i < 6; ++i) {
        const plane_t<T>& pl = f.planes[i];
        const vec<T, 3> positive_vertex{
            pl.normal.x >= T{0} ? box.max.x : box.min.x,
            pl.normal.y >= T{0} ? box.max.y : box.min.y,
            pl.normal.z >= T{0} ? box.max.z : box.min.z,
        };
        if (pl.signed_distance(positive_vertex) < T{0}) {
            return false;
        }
    }
    return true;
}

/**
 * @brief Перекрытие сферы и пирамиды видимости.
 *
 * Сфера снаружи плоскости, если расстояние от её центра до плоскости меньше
 * минус радиуса: тогда даже ближайшая к плоскости точка сферы остаётся
 * снаружи. Если хотя бы одна плоскость отсекает сферу целиком, перекрытия
 * нет. Тест консервативный: сфера может целиком лежать снаружи рядом
 * с ребром или углом пирамиды и при этом не быть снаружи ни одной отдельной
 * плоскости. Ложных отрицаний нет, поэтому для отсечения этого достаточно.
 *
 * @param f Пирамида видимости.
 * @param s Сфера.
 * @return true, если сфера может пересекать пирамиду.
 */
template <typename T>
constexpr bool overlaps(const frustum_t<T>& f, const sphere_t<T>& s) noexcept {
    for (int i = 0; i < 6; ++i) {
        if (f.planes[i].signed_distance(s.center) < -s.radius) {
            return false;
        }
    }
    return true;
}

} // namespace gremath
