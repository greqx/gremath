/**
 * @file mat.hpp
 * @brief Квадратные матрицы 2x2, 3x3 и 4x4, арифметика и матрицы
 * преобразований.
 *
 * gremath: лёгкая математическая библиотека на C++ без внешних зависимостей.
 * Copyright (c) 2026 Greg
 * SPDX-License-Identifier: MIT
 *
 * Файл mat.hpp описывает квадратные матрицы размеров 2x2, 3x3 и 4x4,
 * арифметику над ними, определитель, обратную матрицу, преобразования
 * точек и стандартные матрицы преобразований: перенос, масштаб, поворот,
 * камеру и проекции.
 *
 * Хранение данных: матрица лежит по столбцам (column-major), как в OpenGL.
 * Поле cols[c] это столбец c, а обращение m[c][r] даёт элемент в строке r
 * и столбце c. Такой порядок выбран не случайно: вектор-столбец умножается
 * на матрицу как линейная комбинация столбцов, а массив столбцов можно
 * передать в графическое API без перепаковки.
 *
 * Векторы считаются столбцами: преобразование записывается как m * v.
 * Композиция A * B означает, что сначала применяется B, затем A.
 * Например, model * view * projection умножает точку сначала на model.
 *
 * Система координат правая: ось X смотрит вправо, Y вверх, Z на наблюдателя.
 * Камера смотрит вдоль отрицательного направления оси Z, поэтому точки перед
 * камерой имеют отрицательную z-координату в пространстве вида.
 *
 * По умолчанию матрица нулевая. Единичная матрица создаётся явно:
 * mat4::identity(). Нулевая матрица по умолчанию выбрана для предсказуемости:
 * неинициализированная матрица не должна случайно оказываться единичной.
 */

#pragma once

#include "vec.hpp"

#include <cmath>
#include <limits>
#include <type_traits>

namespace gremath {

// ---------------------------------------------------------------------------
// Матрица
// ---------------------------------------------------------------------------

/**
 * @brief Квадратная матрица N x N.
 *
 * Допустимые размеры: 2, 3 и 4. Элементы доступны через m[столбец][строка].
 * Матрица хранится по столбцам, как в OpenGL и GLSL.
 *
 * @tparam T Арифметический тип элементов.
 * @tparam N Размер матрицы по каждой стороне.
 */
template <typename T, int N>
struct mat {
    static_assert(N >= 2 && N <= 4,
                  "gremath::mat поддерживает размеры 2x2, 3x3 и 4x4");
    static_assert(std::is_arithmetic_v<T>,
                  "gremath::mat требует арифметический тип T");

    vec<T, N> cols[N]{}; ///< Столбцы матрицы. Инициализация {} даёт нули.

    /**
     * @brief Доступ к столбцу по индексу.
     *
     * Проверки диапазона нет, ожидается индекс в пределах [0, N). Через
     * m[c][r] можно читать и записывать отдельный элемент.
     *
     * @param c Номер столбца.
     * @return Ссылка на столбец.
     */
    constexpr vec<T, N>& operator[](int c) noexcept { return cols[c]; }

    /**
     * @brief Доступ к столбцу по индексу для константной матрицы.
     * @param c Номер столбца.
     * @return Константная ссылка на столбец.
     */
    constexpr const vec<T, N>& operator[](int c) const noexcept {
        return cols[c];
    }

    /**
     * @brief Размер матрицы по каждой стороне.
     * @return N.
     */
    static constexpr int size() noexcept { return N; }

    /**
     * @brief Нулевая матрица.
     * @return Матрица из нулей, то же значение даёт mat{}.
     */
    static constexpr mat zero() noexcept { return mat{}; }

    /**
     * @brief Единичная матрица.
     *
     * На главной диагонали единицы, остальные элементы нулевые. Умножение
     * на неё не меняет ни вектор, ни матрицу.
     *
     * @return Единичная матрица размера N.
     */
    static constexpr mat identity() noexcept {
        mat m{};
        for (int i = 0; i < N; ++i) {
            m[i][i] = T{1};
        }
        return m;
    }

    // -----------------------------------------------------------------------
    // Матрицы преобразований
    // -----------------------------------------------------------------------

    /**
     * @brief Матрица переноса на вектор t в однородных координатах (4x4).
     *
     * Последний столбец получает компоненты t, остальные столбцы совпадают
     * с единичной матрицей. Точка (x, y, z, 1) переходит в (x + t.x, ...).
     *
     * @param t Вектор переноса.
     * @return Матрица переноса 4x4.
     */
    static constexpr mat translation(const vec<T, 3>& t) noexcept
        requires (N == 4) {
        mat m = identity();
        m[3][0] = t.x;
        m[3][1] = t.y;
        m[3][2] = t.z;
        return m;
    }

    /**
     * @brief Матрица масштабирования в двумерном пространстве (2x2).
     *
     * Диагональные элементы равны s.x и s.y, остальные нулю.
     *
     * @param s Масштабы по осям X и Y.
     * @return Матрица масштабирования 2x2.
     */
    static constexpr mat scaling(const vec<T, 2>& s) noexcept
        requires (N == 2) {
        mat m = identity();
        m[0][0] = s.x;
        m[1][1] = s.y;
        return m;
    }

    /**
     * @brief Матрица масштабирования в трёхмерном пространстве (3x3 или 4x4).
     *
     * Для 4x4 четвёртая диагональная компонента остаётся единицей, чтобы
     * однородная координата w не менялась.
     *
     * @param s Масштабы по осям X, Y и Z.
     * @return Матрица масштабирования 3x3 или 4x4.
     */
    static constexpr mat scaling(const vec<T, 3>& s) noexcept
        requires (N == 3 || N == 4) {
        mat m = identity();
        m[0][0] = s.x;
        m[1][1] = s.y;
        m[2][2] = s.z;
        return m;
    }

    /**
     * @brief Поворот в двумерной плоскости на угол angle (2x2).
     *
     * Поворот идёт против часовой стрелки, угол задаётся в радианах.
     * Матрица имеет вид:
     * @code
     * [ cos  -sin ]
     * [ sin   cos ]
     * @endcode
     * В хранении по столбцам первый столбец равен (cos, sin).
     *
     * @param angle Угол поворота в радианах.
     * @return Матрица поворота 2x2.
     */
    static mat rotation(T angle) noexcept requires (N == 2) {
        static_assert(std::is_floating_point_v<T>,
                      "gremath::mat::rotation требует float или double");
        const T c = std::cos(angle);
        const T s = std::sin(angle);
        mat m = identity();
        m[0][0] = c;
        m[0][1] = s;
        m[1][0] = -s;
        m[1][1] = c;
        return m;
    }

    /**
     * @brief Поворот вокруг оси X на угол angle (3x3 или 4x4).
     *
     * Положительный угол поворачивает ось Y к оси Z по правилу правой руки.
     * В матрице меняются только строки и столбцы, относящиеся к Y и Z.
     *
     * @param angle Угол поворота в радианах.
     * @return Матрица поворота вокруг X.
     */
    static mat rotation_x(T angle) noexcept requires (N == 3 || N == 4) {
        static_assert(std::is_floating_point_v<T>,
                      "gremath::mat::rotation_x требует float или double");
        const T c = std::cos(angle);
        const T s = std::sin(angle);
        mat m = identity();
        m[1][1] = c;
        m[1][2] = s;
        m[2][1] = -s;
        m[2][2] = c;
        return m;
    }

    /**
     * @brief Поворот вокруг оси Y на угол angle (3x3 или 4x4).
     *
     * Положительный угол поворачивает ось Z к оси X по правилу правой руки.
     *
     * @param angle Угол поворота в радианах.
     * @return Матрица поворота вокруг Y.
     */
    static mat rotation_y(T angle) noexcept requires (N == 3 || N == 4) {
        static_assert(std::is_floating_point_v<T>,
                      "gremath::mat::rotation_y требует float или double");
        const T c = std::cos(angle);
        const T s = std::sin(angle);
        mat m = identity();
        m[0][0] = c;
        m[0][2] = -s;
        m[2][0] = s;
        m[2][2] = c;
        return m;
    }

    /**
     * @brief Поворот вокруг оси Z на угол angle (3x3 или 4x4).
     *
     * Положительный угол поворачивает ось X к оси Y по правилу правой руки.
     *
     * @param angle Угол поворота в радианах.
     * @return Матрица поворота вокруг Z.
     */
    static mat rotation_z(T angle) noexcept requires (N == 3 || N == 4) {
        static_assert(std::is_floating_point_v<T>,
                      "gremath::mat::rotation_z требует float или double");
        const T c = std::cos(angle);
        const T s = std::sin(angle);
        mat m = identity();
        m[0][0] = c;
        m[0][1] = s;
        m[1][0] = -s;
        m[1][1] = c;
        return m;
    }

    /**
     * @brief Поворот вокруг произвольной оси axis на угол angle.
     *
     * Доступно для 3x3 и 4x4. Ось не обязана быть единичной: функция
     * нормализует её сама. Для нулевой оси поворот не определён, возвращается
     * единичная матрица.
     *
     * Используется формула Родрига:
     * @code
     * R = I + sin(угол) * K + (1 - cos(угол)) * K^2
     * @endcode
     * где K это матрица векторного произведения с единичной осью. В явном
     * виде элементы матрицы записаны ниже через x, y, z компоненты оси,
     * c = cos(угол), s = sin(угол), t = 1 - c.
     *
     * @param axis Ось вращения, не обязательно единичная.
     * @param angle Угол поворота в радианах.
     * @return Матрица поворота вокруг axis.
     */
    static mat rotation(const vec<T, 3>& axis, T angle) noexcept
        requires (N == 3 || N == 4) {
        static_assert(std::is_floating_point_v<T>,
                      "gremath::mat::rotation требует float или double");
        const T len_sq = length_sq(axis);
        if (len_sq == T{0}) {
            return identity();
        }
        const vec<T, 3> a = axis / detail::sqrt(len_sq);
        const T c = std::cos(angle);
        const T s = std::sin(angle);
        const T t = T{1} - c;
        const T x = a.x;
        const T y = a.y;
        const T z = a.z;

        mat m = identity();
        m[0][0] = t * x * x + c;
        m[0][1] = t * x * y + s * z;
        m[0][2] = t * x * z - s * y;

        m[1][0] = t * x * y - s * z;
        m[1][1] = t * y * y + c;
        m[1][2] = t * y * z + s * x;

        m[2][0] = t * x * z + s * y;
        m[2][1] = t * y * z - s * x;
        m[2][2] = t * z * z + c;
        return m;
    }

    /**
     * @brief Матрица камеры look_at (4x4).
     *
     * Переводит мировые координаты в пространство вида. eye это положение
     * камеры, target это точка, на которую она смотрит, up задаёт примерное
     * направление верха. Функция строит ортонормированный базис камеры:
     * ось Z смотрит назад (из target к eye), ось X вправо, ось Y вверх.
     * В пространстве вида камера находится в начале координат и смотрит
     * вдоль -Z, поэтому target переходит в точку (0, 0, -distance).
     *
     * Вектор up не должен быть коллинеарен направлению взгляда: иначе
     * векторное произведение даст ноль, и базис не построится.
     *
     * Столбцы матрицы: s, u, -f и последний столбец с переносом
     * (-dot(s, eye), -dot(u, eye), dot(f, eye)). Здесь f это единичный
     * вектор от eye к target, s = normalize(f cross up), u = s cross f.
     *
     * @param eye Положение камеры.
     * @param target Точка, на которую смотрит камера.
     * @param up Примерное направление верха.
     * @return Матрица вида 4x4.
     */
    static constexpr mat look_at(const vec<T, 3>& eye, const vec<T, 3>& target,
                                 const vec<T, 3>& up) noexcept
        requires (N == 4) {
        static_assert(std::is_floating_point_v<T>,
                      "gremath::mat::look_at требует float или double");
        const vec<T, 3> f = normalize(target - eye);
        const vec<T, 3> s = normalize(cross(f, up));
        const vec<T, 3> u = cross(s, f);

        mat m{};
        m[0][0] = s.x;
        m[1][0] = s.y;
        m[2][0] = s.z;
        m[3][0] = -dot(s, eye);

        m[0][1] = u.x;
        m[1][1] = u.y;
        m[2][1] = u.z;
        m[3][1] = -dot(u, eye);

        m[0][2] = -f.x;
        m[1][2] = -f.y;
        m[2][2] = -f.z;
        m[3][2] = dot(f, eye);

        m[3][3] = T{1};
        return m;
    }

    /**
     * @brief Перспективная проекция (4x4), глубина в диапазоне [0, 1].
     *
     * fovy это вертикальный угол обзора в радианах, aspect это отношение
     * ширины области вывода к высоте, near_plane и far_plane это расстояния
     * до ближней и дальней плоскостей отсечения вдоль оси -Z. Оба расстояния
     * положительны, near_plane < far_plane.
     *
     * Матрица переводит точку пространства вида (x, y, z, 1) в однородные
     * координаты клипа (x_clip, y_clip, z_clip, w_clip), где w_clip = -z.
     * После деления на w_clip ближняя плоскость имеет глубину 0, дальняя 1.
     * Диапазон [0, 1] используют Vulkan и Direct3D. У Vulkan ось Y в
     * нормализованных координатах устройства направлена вниз, поэтому для
     * него результат дополнительно умножают на матрицу с y -> -y.
     *
     * @param fovy Вертикальный угол обзора в радианах.
     * @param aspect Отношение ширины к высоте.
     * @param near_plane Расстояние до ближней плоскости, положительное.
     * @param far_plane Расстояние до дальней плоскости, больше near_plane.
     * @return Матрица перспективной проекции с глубиной [0, 1].
     *
     * @warning При w_clip <= 0 точка находится на камере или позади неё,
     * и перспективное деление даёт неверный знак. Отсечение по ближней
     * плоскости нужно делать до деления.
     */
    static mat perspective(T fovy, T aspect, T near_plane,
                           T far_plane) noexcept requires (N == 4) {
        static_assert(std::is_floating_point_v<T>,
                      "gremath::mat::perspective требует float или double");
        const T f = T{1} / std::tan(fovy / T{2});
        const T denom = near_plane - far_plane;
        mat m{};
        m[0][0] = f / aspect;
        m[1][1] = f;
        m[2][2] = far_plane / denom;
        m[2][3] = T{-1};
        m[3][2] = (far_plane * near_plane) / denom;
        return m;
    }

    /**
     * @brief Перспективная проекция для OpenGL (4x4), глубина в [-1, 1].
     *
     * Параметры те же, что у perspective. Отличие только в отображении
     * глубины: ближняя плоскость переходит в -1, дальняя в +1.
     *
     * @param fovy Вертикальный угол обзора в радианах.
     * @param aspect Отношение ширины к высоте.
     * @param near_plane Расстояние до ближней плоскости, положительное.
     * @param far_plane Расстояние до дальней плоскости, больше near_plane.
     * @return Матрица перспективной проекции с глубиной [-1, 1].
     */
    static mat perspective_gl(T fovy, T aspect, T near_plane,
                              T far_plane) noexcept requires (N == 4) {
        static_assert(std::is_floating_point_v<T>,
                      "gremath::mat::perspective_gl требует float или double");
        const T f = T{1} / std::tan(fovy / T{2});
        const T denom = near_plane - far_plane;
        mat m{};
        m[0][0] = f / aspect;
        m[1][1] = f;
        m[2][2] = (far_plane + near_plane) / denom;
        m[2][3] = T{-1};
        m[3][2] = (T{2} * far_plane * near_plane) / denom;
        return m;
    }

    /**
     * @brief Ортографическая проекция (4x4), глубина в диапазоне [0, 1].
     *
     * Прямоугольная область просмотра задаётся границами left, right,
     * bottom, top в пространстве вида и расстояниями near_plane, far_plane
     * до ближней и дальней плоскостей вдоль оси -Z. Ожидается
     * left < right, bottom < top, near_plane < far_plane, оба расстояния
     * положительны.
     *
     * Точка (left, bottom) переходит в (-1, -1), (right, top) в (1, 1),
     * z = -near_plane даёт глубину 0, z = -far_plane даёт глубину 1.
     *
     * @param left Левая граница.
     * @param right Правая граница.
     * @param bottom Нижняя граница.
     * @param top Верхняя граница.
     * @param near_plane Расстояние до ближней плоскости.
     * @param far_plane Расстояние до дальней плоскости.
     * @return Матрица ортографической проекции с глубиной [0, 1].
     */
    static constexpr mat ortho(T left, T right, T bottom, T top,
                               T near_plane, T far_plane) noexcept
        requires (N == 4) {
        static_assert(std::is_floating_point_v<T>,
                      "gremath::mat::ortho требует float или double");
        const T denom_z = near_plane - far_plane;
        mat m = identity();
        m[0][0] = T{2} / (right - left);
        m[3][0] = -(right + left) / (right - left);
        m[1][1] = T{2} / (top - bottom);
        m[3][1] = -(top + bottom) / (top - bottom);
        m[2][2] = T{1} / denom_z;
        m[3][2] = near_plane / denom_z;
        return m;
    }

    /**
     * @brief Ортографическая проекция для OpenGL (4x4), глубина в [-1, 1].
     *
     * Границы области те же, что у ortho. Ближняя плоскость переходит
     * в -1, дальняя в +1, поэтому меняются только коэффициенты глубины.
     *
     * @param left Левая граница.
     * @param right Правая граница.
     * @param bottom Нижняя граница.
     * @param top Верхняя граница.
     * @param near_plane Расстояние до ближней плоскости.
     * @param far_plane Расстояние до дальней плоскости.
     * @return Матрица ортографической проекции с глубиной [-1, 1].
     */
    static constexpr mat ortho_gl(T left, T right, T bottom, T top,
                                  T near_plane, T far_plane) noexcept
        requires (N == 4) {
        static_assert(std::is_floating_point_v<T>,
                      "gremath::mat::ortho_gl требует float или double");
        const T denom_z = near_plane - far_plane;
        mat m = identity();
        m[0][0] = T{2} / (right - left);
        m[3][0] = -(right + left) / (right - left);
        m[1][1] = T{2} / (top - bottom);
        m[3][1] = -(top + bottom) / (top - bottom);
        m[2][2] = T{2} / denom_z;
        m[3][2] = (near_plane + far_plane) / denom_z;
        return m;
    }
};

/// @name Готовые имена матриц
/// @{

using mat2 = mat<float, 2>;   ///< Матрица 2x2 из float.
using mat3 = mat<float, 3>;   ///< Матрица 3x3 из float.
using mat4 = mat<float, 4>;   ///< Матрица 4x4 из float.

using dmat2 = mat<double, 2>; ///< Матрица 2x2 из double.
using dmat3 = mat<double, 3>; ///< Матрица 3x3 из double.
using dmat4 = mat<double, 4>; ///< Матрица 4x4 из double.

/// @}

// ---------------------------------------------------------------------------
// Арифметика матриц
// ---------------------------------------------------------------------------

/**
 * @brief Сложение матриц поэлементно.
 * @param a Первая матрица.
 * @param b Вторая матрица.
 * @return Сумма матриц.
 */
template <typename T, int N>
constexpr mat<T, N> operator+(const mat<T, N>& a, const mat<T, N>& b) noexcept {
    mat<T, N> result{};
    for (int c = 0; c < N; ++c) {
        result[c] = a[c] + b[c];
    }
    return result;
}

/**
 * @brief Вычитание матриц поэлементно.
 * @param a Уменьшаемое.
 * @param b Вычитаемое.
 * @return Разность матриц.
 */
template <typename T, int N>
constexpr mat<T, N> operator-(const mat<T, N>& a, const mat<T, N>& b) noexcept {
    mat<T, N> result{};
    for (int c = 0; c < N; ++c) {
        result[c] = a[c] - b[c];
    }
    return result;
}

/**
 * @brief Унарный минус: меняет знак каждого элемента.
 * @param m Исходная матрица.
 * @return Матрица с противоположными знаками элементов.
 */
template <typename T, int N>
constexpr mat<T, N> operator-(const mat<T, N>& m) noexcept {
    mat<T, N> result{};
    for (int c = 0; c < N; ++c) {
        result[c] = -m[c];
    }
    return result;
}

/**
 * @brief Умножение матрицы на скаляр.
 * @param m Матрица.
 * @param s Скаляр.
 * @return Матрица, умноженная на s.
 */
template <typename T, int N>
constexpr mat<T, N> operator*(const mat<T, N>& m, T s) noexcept {
    mat<T, N> result{};
    for (int c = 0; c < N; ++c) {
        result[c] = m[c] * s;
    }
    return result;
}

/**
 * @brief Умножение скаляра на матрицу.
 * @param s Скаляр.
 * @param m Матрица.
 * @return Матрица, умноженная на s.
 */
template <typename T, int N>
constexpr mat<T, N> operator*(T s, const mat<T, N>& m) noexcept {
    return m * s;
}

/**
 * @brief Деление матрицы на скаляр.
 * @param m Матрица.
 * @param s Скаляр, не равный нулю.
 * @return Матрица, разделённая на s.
 */
template <typename T, int N>
constexpr mat<T, N> operator/(const mat<T, N>& m, T s) noexcept {
    mat<T, N> result{};
    for (int c = 0; c < N; ++c) {
        result[c] = m[c] / s;
    }
    return result;
}

/**
 * @brief Произведение двух матриц: C = A * B.
 *
 * Элемент C в строке r и столбце c равен сумме A[k][r] * B[c][k] по k.
 * Индексы переставлены относительно школьной записи, потому что матрица
 * хранится по столбцам: A[k][r] это A_{r,k}, а B[c][k] это B_{k,c}.
 *
 * В геометрии произведение читается справа налево: (A * B) * v равно
 * A * (B * v), то есть сначала к вектору применяется B, потом A.
 * Произведение матриц некоммутативно: A * B и B * A обычно различаются.
 *
 * @param a Левая матрица, применяется последней.
 * @param b Правая матрица, применяется первой.
 * @return Произведение a * b.
 */
template <typename T, int N>
constexpr mat<T, N> operator*(const mat<T, N>& a, const mat<T, N>& b) noexcept {
    mat<T, N> result{};
    for (int c = 0; c < N; ++c) {
        for (int row = 0; row < N; ++row) {
            T sum{};
            for (int k = 0; k < N; ++k) {
                sum += a[k][row] * b[c][k];
            }
            result[c][row] = sum;
        }
    }
    return result;
}

/**
 * @brief Умножение матрицы на вектор-столбец: result = m * v.
 *
 * Для каждой строки row сумма m[c][row] * v[c] по всем столбцам c.
 *
 * @param m Матрица.
 * @param v Вектор-столбец.
 * @return Результат умножения.
 */
template <typename T, int N>
constexpr vec<T, N> operator*(const mat<T, N>& m, const vec<T, N>& v) noexcept {
    vec<T, N> result{};
    for (int row = 0; row < N; ++row) {
        T sum{};
        for (int c = 0; c < N; ++c) {
            sum += m[c][row] * v[c];
        }
        result[row] = sum;
    }
    return result;
}

/**
 * @brief Составное сложение матриц.
 * @param a Левый аргумент, меняется на месте.
 * @param b Прибавляемая матрица.
 * @return Ссылка на a.
 */
template <typename T, int N>
constexpr mat<T, N>& operator+=(mat<T, N>& a, const mat<T, N>& b) noexcept {
    for (int c = 0; c < N; ++c) {
        a[c] += b[c];
    }
    return a;
}

/**
 * @brief Составное вычитание матриц.
 * @param a Левый аргумент, меняется на месте.
 * @param b Вычитаемая матрица.
 * @return Ссылка на a.
 */
template <typename T, int N>
constexpr mat<T, N>& operator-=(mat<T, N>& a, const mat<T, N>& b) noexcept {
    for (int c = 0; c < N; ++c) {
        a[c] -= b[c];
    }
    return a;
}

/**
 * @brief Умножение матрицы на скаляр на месте.
 * @param m Матрица, меняется на месте.
 * @param s Скаляр.
 * @return Ссылка на m.
 */
template <typename T, int N>
constexpr mat<T, N>& operator*=(mat<T, N>& m, T s) noexcept {
    for (int c = 0; c < N; ++c) {
        m[c] *= s;
    }
    return m;
}

/**
 * @brief Деление матрицы на скаляр на месте.
 * @param m Матрица, меняется на месте.
 * @param s Скаляр, не равный нулю.
 * @return Ссылка на m.
 */
template <typename T, int N>
constexpr mat<T, N>& operator/=(mat<T, N>& m, T s) noexcept {
    for (int c = 0; c < N; ++c) {
        m[c] /= s;
    }
    return m;
}

/**
 * @brief Точное поэлементное сравнение.
 *
 * Для чисел с плавающей точкой используйте is_near для матриц, объявленную
 * ниже.
 *
 * @param a Первая матрица.
 * @param b Вторая матрица.
 * @return true, если все элементы совпадают точно.
 */
template <typename T, int N>
constexpr bool operator==(const mat<T, N>& a, const mat<T, N>& b) noexcept {
    for (int c = 0; c < N; ++c) {
        if (!(a[c] == b[c])) {
            return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Транспонирование, определитель, обратная матрица
// ---------------------------------------------------------------------------

/**
 * @brief Транспонирование: столбцы становятся строками.
 *
 * Элемент result[c][r] равен исходному m[r][c]. Для матрицы поворота
 * транспонирование совпадает с обратной матрицей, потому что поворот
 * ортогонален.
 *
 * @param m Исходная матрица.
 * @return Транспонированная матрица.
 */
template <typename T, int N>
constexpr mat<T, N> transpose(const mat<T, N>& m) noexcept {
    mat<T, N> result{};
    for (int c = 0; c < N; ++c) {
        for (int row = 0; row < N; ++row) {
            result[c][row] = m[row][c];
        }
    }
    return result;
}

/**
 * @brief Внутренние детали библиотеки.
 * @internal
 */
namespace detail {

/**
 * @brief Минор матрицы: копия m без строки remove_row и столбца remove_col.
 * @internal
 *
 * Размер уменьшается на единицу. Функция нужна для матриц 3x3 и 4x4:
 * для 2x2 определитель и обратная матрица записываются формулой напрямую.
 *
 * @param m Исходная матрица.
 * @param remove_row Удаляемая строка.
 * @param remove_col Удаляемый столбец.
 * @return Матрица минора.
 */
template <typename T, int N>
constexpr mat<T, N - 1> minor_of(const mat<T, N>& m, int remove_row,
                                 int remove_col) noexcept {
    mat<T, N - 1> result{};
    int out_col = 0;
    for (int col = 0; col < N; ++col) {
        if (col == remove_col) {
            continue;
        }
        int out_row = 0;
        for (int row = 0; row < N; ++row) {
            if (row == remove_row) {
                continue;
            }
            result[out_col][out_row] = m[col][row];
            ++out_row;
        }
        ++out_col;
    }
    return result;
}

} // namespace detail

/**
 * @brief Определитель квадратной матрицы.
 *
 * Для 2x2 используется готовая формула det = a*d - b*c. Для 3x3 и 4x4
 * применяется разложение Лапласа по первой строке: определитель равен
 * знакочередующейся сумме произведений элементов первой строки на миноры.
 * Знак чередуется как (+ - + - ...).
 *
 * Геометрический смысл: для матрицы преобразования модуль определителя
 * показывает, во сколько раз меняются объёмы, а знак показывает, сохраняется
 * ли ориентация. У матрицы поворота определитель равен 1, у отражения -1.
 *
 * @param m Квадратная матрица.
 * @return Определитель.
 */
template <typename T, int N>
constexpr T determinant(const mat<T, N>& m) noexcept {
    if constexpr (N == 2) {
        // При хранении по столбцам m[0][0] = a, m[1][0] = b,
        // m[0][1] = c, m[1][1] = d.
        return m[0][0] * m[1][1] - m[1][0] * m[0][1];
    } else {
        T det{};
        for (int col = 0; col < N; ++col) {
            const T minor = determinant<T, N - 1>(detail::minor_of(m, 0, col));
            const T term = m[col][0] * minor;
            det += (col % 2 == 0) ? term : -term;
        }
        return det;
    }
}

/**
 * @brief Обратная матрица: такая B, что m * B = B * m = единичная.
 *
 * Для 2x2 используется явная формула через определитель. Для 3x3 и 4x4
 * считается алгебраическое дополнение каждого элемента, и результат делится
 * на определитель. Формула в терминах хранения по столбцам:
 * @code
 * inverse[c][r] = (-1)^(c + r) * minor(без строки c и столбца r) / det
 * @endcode
 *
 * @param m Обратимая матрица.
 * @return Обратная матрица.
 *
 * @warning Если определитель равен нулю, обратной матрицы не существует;
 * функция не проверяет это и вернёт бесконечности или NaN. Убедитесь, что
 * матрица обратима, или проверьте determinant(m) заранее.
 */
template <typename T, int N>
constexpr mat<T, N> inverse(const mat<T, N>& m) noexcept {
    if constexpr (N == 2) {
        const T det = m[0][0] * m[1][1] - m[1][0] * m[0][1];
        mat<T, 2> result{};
        result[0][0] = m[1][1] / det;
        result[1][0] = -m[1][0] / det;
        result[0][1] = -m[0][1] / det;
        result[1][1] = m[0][0] / det;
        return result;
    } else {
        const T det = determinant(m);
        mat<T, N> result{};
        for (int c = 0; c < N; ++c) {
            for (int row = 0; row < N; ++row) {
                const T minor =
                    determinant<T, N - 1>(detail::minor_of(m, c, row));
                const T cofactor = ((c + row) % 2 == 0) ? minor : -minor;
                result[c][row] = cofactor / det;
            }
        }
        return result;
    }
}

// ---------------------------------------------------------------------------
// Преобразование точек и направлений
// ---------------------------------------------------------------------------

/**
 * @brief Преобразование точки матрицей 4x4 для аффинных преобразований.
 *
 * Точка дополняется w = 1, поэтому перенос на неё действует.
 * Предполагается, что последняя строка матрицы равна (0, 0, 0, 1);
 * перспективного деления здесь нет. Для матрицы вида model или model * view
 * это именно то, что нужно. Результат это первые три координаты
 * произведения m * (x, y, z, 1).
 *
 * @param m Аффинная матрица 4x4.
 * @param p Точка в трёхмерном пространстве.
 * @return Преобразованная точка.
 */
template <typename T>
constexpr vec<T, 3> transform_point(const mat<T, 4>& m,
                                    const vec<T, 3>& p) noexcept {
    const vec<T, 4> r = m * vec<T, 4>{p.x, p.y, p.z, T{1}};
    return vec<T, 3>{r.x, r.y, r.z};
}

/**
 * @brief Преобразование направления матрицей 4x4.
 *
 * Направление дополняется w = 0, поэтому перенос на него не действует:
 * важны только линейная часть и масштаб. Длина результата не сохраняется,
 * если в матрице есть масштаб.
 *
 * @param m Аффинная матрица 4x4.
 * @param d Вектор направления.
 * @return Преобразованное направление.
 */
template <typename T>
constexpr vec<T, 3> transform_direction(const mat<T, 4>& m,
                                        const vec<T, 3>& d) noexcept {
    const vec<T, 4> r = m * vec<T, 4>{d.x, d.y, d.z, T{0}};
    return vec<T, 3>{r.x, r.y, r.z};
}

/**
 * @brief Проекция точки матрицей 4x4 с перспективным делением.
 *
 * Точка дополняется w = 1, затем все четыре координаты делятся на w.
 * Результат это нормализованные координаты устройства (NDC) для матрицы
 * вида view_projection. Для точек перед камерой w положительна; для точек
 * на камере или позади неё w <= 0, и результат теряет смысл. Отсечение
 * по ближней плоскости выполняется до вызова этой функции.
 *
 * @param m Матрица вида и проекции.
 * @param p Точка в трёхмерном пространстве.
 * @return Координаты NDC.
 */
template <typename T>
constexpr vec<T, 3> project_point(const mat<T, 4>& m,
                                  const vec<T, 3>& p) noexcept {
    const vec<T, 4> r = m * vec<T, 4>{p.x, p.y, p.z, T{1}};
    return vec<T, 3>{r.x / r.w, r.y / r.w, r.z / r.w};
}

/**
 * @brief Поэлементная проверка близости двух матриц с допуском eps.
 * @param a Первая матрица.
 * @param b Вторая матрица.
 * @param eps Допустимое абсолютное отклонение по каждому элементу.
 * @return true, если все элементы матриц близки по модулю.
 */
template <typename T, int N>
constexpr bool is_near(const mat<T, N>& a, const mat<T, N>& b,
                       T eps = std::numeric_limits<T>::epsilon()) noexcept {
    for (int c = 0; c < N; ++c) {
        if (!is_near(a[c], b[c], eps)) {
            return false;
        }
    }
    return true;
}

} // namespace gremath
