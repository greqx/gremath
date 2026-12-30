/**
 * @file vec.hpp
 * @brief Векторы с двумя, тремя и четырьмя компонентами.
 *
 * gremath: лёгкая математическая библиотека на C++ без внешних зависимостей.
 * Copyright (c) 2026 Greg
 * SPDX-License-Identifier: MIT
 *
 * Тип vec<T, N> параметризован скаляром T и размерностью N. Готовые имена
 * vec2, vec3, vec4 используют float, имена с буквой d в начале
 * (dvec2, dvec3, dvec4) используют double. Целочисленный вектор можно получить
 * напрямую: vec<int, 3>. Геометрические операции (длина, нормализация)
 * осмысленны только для чисел с плавающей точкой, это проверяется
 * static_assert.
 *
 * Векторы это обычные агрегаты с публичными полями x, y, z, w, поэтому
 * работают списки инициализации вида vec3{1.0f, 2.0f, 3.0f} и Structured
 * Bindings. По умолчанию все компоненты равны нулю.
 *
 * Компоненты можно читать и по индексу через operator[]: 0 это x, 1 это y,
 * 2 это z, 3 это w. Выход за границы не проверяется, как и у обычного
 * массива.
 */

#pragma once

#include "core.hpp"

#include <limits>
#include <type_traits>

namespace gremath {

// ---------------------------------------------------------------------------
// Объявление и специализации
// ---------------------------------------------------------------------------

/**
 * @brief Объявление вектора произвольной размерности.
 *
 * Первичный шаблон намеренно не определён для N вне диапазона [2, 4].
 * Сообщение static_assert подскажет, что случилось, если указать
 * vec<float, 5>.
 *
 * @tparam T Тип компонент.
 * @tparam N Число компонент, допустимы 2, 3 и 4.
 */
template <typename T, int N>
struct vec {
    static_assert(N >= 2 && N <= 4,
                  "gremath::vec поддерживает 2, 3 или 4 компоненты");
};

/**
 * @brief Двумерный вектор: x и y.
 *
 * @tparam T Арифметический тип компонент.
 */
template <typename T>
struct vec<T, 2> {
    static_assert(std::is_arithmetic_v<T>,
                  "gremath::vec требует арифметический тип T");

    T x = T{0}; ///< Компонента вдоль оси X.
    T y = T{0}; ///< Компонента вдоль оси Y.

    /**
     * @brief Доступ к компоненте по индексу.
     * @param i Индекс компоненты, ожидается 0 или 1.
     * @return Ссылка на компоненту, 0 это x, 1 это y.
     */
    constexpr T& operator[](int i) noexcept { return i == 0 ? x : y; }

    /**
     * @brief Доступ к компоненте по индексу для константного вектора.
     * @param i Индекс компоненты, ожидается 0 или 1.
     * @return Константная ссылка на компоненту.
     */
    constexpr const T& operator[](int i) const noexcept {
        return i == 0 ? x : y;
    }

    /**
     * @brief Количество компонент.
     * @return Всегда 2.
     */
    static constexpr int size() noexcept { return 2; }
};

/**
 * @brief Трёхмерный вектор: x, y и z.
 *
 * @tparam T Арифметический тип компонент.
 */
template <typename T>
struct vec<T, 3> {
    static_assert(std::is_arithmetic_v<T>,
                  "gremath::vec требует арифметический тип T");

    T x = T{0}; ///< Компонента вдоль оси X.
    T y = T{0}; ///< Компонента вдоль оси Y.
    T z = T{0}; ///< Компонента вдоль оси Z.

    /**
     * @brief Доступ к компоненте по индексу.
     * @param i Индекс компоненты, ожидается от 0 до 2.
     * @return Ссылка на компоненту: 0 это x, 1 это y, 2 это z.
     */
    constexpr T& operator[](int i) noexcept {
        return i == 0 ? x : (i == 1 ? y : z);
    }

    /**
     * @brief Доступ к компоненте по индексу для константного вектора.
     * @param i Индекс компоненты, ожидается от 0 до 2.
     * @return Константная ссылка на компоненту.
     */
    constexpr const T& operator[](int i) const noexcept {
        return i == 0 ? x : (i == 1 ? y : z);
    }

    /**
     * @brief Количество компонент.
     * @return Всегда 3.
     */
    static constexpr int size() noexcept { return 3; }
};

/**
 * @brief Четырёхмерный вектор: x, y, z и w.
 *
 * В однородных координатах w хранит масштаб: точка это (x, y, z, 1),
 * направление это (x, y, z, 0). В кватернионах четвёрка хранится в другом
 * порядке, см. quat.hpp.
 *
 * @tparam T Арифметический тип компонент.
 */
template <typename T>
struct vec<T, 4> {
    static_assert(std::is_arithmetic_v<T>,
                  "gremath::vec требует арифметический тип T");

    T x = T{0}; ///< Компонента вдоль оси X.
    T y = T{0}; ///< Компонента вдоль оси Y.
    T z = T{0}; ///< Компонента вдоль оси Z.
    T w = T{0}; ///< Четвёртая компонента, в однородных координатах это масштаб.

    /**
     * @brief Доступ к компоненте по индексу.
     * @param i Индекс компоненты, ожидается от 0 до 3.
     * @return Ссылка на компоненту: 0 это x, 1 это y, 2 это z, 3 это w.
     */
    constexpr T& operator[](int i) noexcept {
        return i == 0 ? x : (i == 1 ? y : (i == 2 ? z : w));
    }

    /**
     * @brief Доступ к компоненте по индексу для константного вектора.
     * @param i Индекс компоненты, ожидается от 0 до 3.
     * @return Константная ссылка на компоненту.
     */
    constexpr const T& operator[](int i) const noexcept {
        return i == 0 ? x : (i == 1 ? y : (i == 2 ? z : w));
    }

    /**
     * @brief Количество компонент.
     * @return Всегда 4.
     */
    static constexpr int size() noexcept { return 4; }
};

/// @name Готовые имена векторов
/// @{

using vec2 = vec<float, 2>;   ///< Двумерный вектор float.
using vec3 = vec<float, 3>;   ///< Трёхмерный вектор float.
using vec4 = vec<float, 4>;   ///< Четырёхмерный вектор float.

using dvec2 = vec<double, 2>; ///< Двумерный вектор double.
using dvec3 = vec<double, 3>; ///< Трёхмерный вектор double.
using dvec4 = vec<double, 4>; ///< Четырёхмерный вектор double.

/// @}

// ---------------------------------------------------------------------------
// Покомпонентная арифметика
// ---------------------------------------------------------------------------
//
// Все операции возвращают новый вектор и не меняют аргументы. Составные
// операторы +=, -=, *=, /= меняют левый аргумент на месте.
// Умножение векторов покомпонентное (произведение Адамара), а не скалярное.
// Скалярное произведение считается функцией dot, векторное произведением cross.

/**
 * @brief Сложение двух векторов одинаковой размерности.
 * @param a Первый вектор.
 * @param b Второй вектор.
 * @return Покомпонентная сумма.
 */
template <typename T, int N>
constexpr vec<T, N> operator+(const vec<T, N>& a, const vec<T, N>& b) noexcept {
    vec<T, N> result{};
    for (int i = 0; i < N; ++i) {
        result[i] = a[i] + b[i];
    }
    return result;
}

/**
 * @brief Вычитание двух векторов одинаковой размерности.
 * @param a Уменьшаемое.
 * @param b Вычитаемое.
 * @return Покомпонентная разность.
 */
template <typename T, int N>
constexpr vec<T, N> operator-(const vec<T, N>& a, const vec<T, N>& b) noexcept {
    vec<T, N> result{};
    for (int i = 0; i < N; ++i) {
        result[i] = a[i] - b[i];
    }
    return result;
}

/**
 * @brief Унарный минус: меняет знак каждой компоненты.
 * @param v Исходный вектор.
 * @return Вектор с противоположными знаками компонент.
 */
template <typename T, int N>
constexpr vec<T, N> operator-(const vec<T, N>& v) noexcept {
    vec<T, N> result{};
    for (int i = 0; i < N; ++i) {
        result[i] = -v[i];
    }
    return result;
}

/**
 * @brief Покомпонентное умножение двух векторов.
 * @param a Первый вектор.
 * @param b Второй вектор.
 * @return Вектор, где component[i] равен a[i] * b[i].
 */
template <typename T, int N>
constexpr vec<T, N> operator*(const vec<T, N>& a, const vec<T, N>& b) noexcept {
    vec<T, N> result{};
    for (int i = 0; i < N; ++i) {
        result[i] = a[i] * b[i];
    }
    return result;
}

/**
 * @brief Умножение вектора на скаляр справа.
 * @param v Вектор.
 * @param s Скаляр.
 * @return Вектор, умноженный на s.
 */
template <typename T, int N>
constexpr vec<T, N> operator*(const vec<T, N>& v, T s) noexcept {
    vec<T, N> result{};
    for (int i = 0; i < N; ++i) {
        result[i] = v[i] * s;
    }
    return result;
}

/**
 * @brief Умножение скаляра на вектор слева.
 *
 * Нужно, чтобы выражения вида 2 * v и v * 2 записывались одинаково
 * естественно.
 *
 * @param s Скаляр.
 * @param v Вектор.
 * @return Вектор, умноженный на s.
 */
template <typename T, int N>
constexpr vec<T, N> operator*(T s, const vec<T, N>& v) noexcept {
    return v * s;
}

/**
 * @brief Покомпонентное деление двух векторов.
 *
 * Вторая компонента не должна быть нулевой, иначе для чисел с плавающей
 * точкой получится бесконечность или NaN.
 *
 * @param a Делимое.
 * @param b Делитель.
 * @return Вектор, где component[i] равен a[i] / b[i].
 */
template <typename T, int N>
constexpr vec<T, N> operator/(const vec<T, N>& a, const vec<T, N>& b) noexcept {
    vec<T, N> result{};
    for (int i = 0; i < N; ++i) {
        result[i] = a[i] / b[i];
    }
    return result;
}

/**
 * @brief Деление вектора на скаляр.
 *
 * Нулевой делитель не проверяется.
 *
 * @param v Вектор.
 * @param s Скаляр.
 * @return Вектор, разделённый на s.
 */
template <typename T, int N>
constexpr vec<T, N> operator/(const vec<T, N>& v, T s) noexcept {
    vec<T, N> result{};
    for (int i = 0; i < N; ++i) {
        result[i] = v[i] / s;
    }
    return result;
}

/**
 * @brief Составное сложение a += b.
 * @param a Левый аргумент, меняется на месте.
 * @param b Прибавляемый вектор.
 * @return Ссылка на a.
 */
template <typename T, int N>
constexpr vec<T, N>& operator+=(vec<T, N>& a, const vec<T, N>& b) noexcept {
    for (int i = 0; i < N; ++i) {
        a[i] += b[i];
    }
    return a;
}

/**
 * @brief Составное вычитание a -= b.
 * @param a Левый аргумент, меняется на месте.
 * @param b Вычитаемый вектор.
 * @return Ссылка на a.
 */
template <typename T, int N>
constexpr vec<T, N>& operator-=(vec<T, N>& a, const vec<T, N>& b) noexcept {
    for (int i = 0; i < N; ++i) {
        a[i] -= b[i];
    }
    return a;
}

/**
 * @brief Составное покомпонентное умножение a *= b.
 * @param a Левый аргумент, меняется на месте.
 * @param b Вектор-множитель.
 * @return Ссылка на a.
 */
template <typename T, int N>
constexpr vec<T, N>& operator*=(vec<T, N>& a, const vec<T, N>& b) noexcept {
    for (int i = 0; i < N; ++i) {
        a[i] *= b[i];
    }
    return a;
}

/**
 * @brief Умножение вектора на скаляр на месте: a *= s.
 * @param a Левый аргумент, меняется на месте.
 * @param s Скалярный множитель.
 * @return Ссылка на a.
 */
template <typename T, int N>
constexpr vec<T, N>& operator*=(vec<T, N>& a, T s) noexcept {
    for (int i = 0; i < N; ++i) {
        a[i] *= s;
    }
    return a;
}

/**
 * @brief Покомпонентное деление на месте: a /= b.
 * @param a Левый аргумент, меняется на месте.
 * @param b Вектор-делитель.
 * @return Ссылка на a.
 */
template <typename T, int N>
constexpr vec<T, N>& operator/=(vec<T, N>& a, const vec<T, N>& b) noexcept {
    for (int i = 0; i < N; ++i) {
        a[i] /= b[i];
    }
    return a;
}

/**
 * @brief Деление на скаляр на месте: a /= s.
 * @param a Левый аргумент, меняется на месте.
 * @param s Скалярный делитель.
 * @return Ссылка на a.
 */
template <typename T, int N>
constexpr vec<T, N>& operator/=(vec<T, N>& a, T s) noexcept {
    for (int i = 0; i < N; ++i) {
        a[i] /= s;
    }
    return a;
}

/**
 * @brief Точное сравнение всех компонент.
 *
 * Для чисел с плавающей точкой почти всегда нужна функция is_near: после
 * нескольких умножений и сложений равные по смыслу числа могут отличаться
 * в последнем разряде. Оператор != в C++20 выводится из == автоматически.
 *
 * @param a Первый вектор.
 * @param b Второй вектор.
 * @return true, если все компоненты совпадают точно.
 */
template <typename T, int N>
constexpr bool operator==(const vec<T, N>& a, const vec<T, N>& b) noexcept {
    for (int i = 0; i < N; ++i) {
        if (!(a[i] == b[i])) {
            return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Скалярные произведения и метрика
// ---------------------------------------------------------------------------

/**
 * @brief Скалярное произведение: сумма попарных произведений компонент.
 *
 * Для векторов одинаковой длины сонаправленные дают максимум,
 * перпендикулярные дают ноль, противоположные дают минус произведение длин.
 *
 * @param a Первый вектор.
 * @param b Второй вектор.
 * @return Скалярное произведение.
 */
template <typename T, int N>
constexpr T dot(const vec<T, N>& a, const vec<T, N>& b) noexcept {
    T sum{};
    for (int i = 0; i < N; ++i) {
        sum += a[i] * b[i];
    }
    return sum;
}

/**
 * @brief Векторное произведение двух трёхмерных векторов.
 *
 * Результат перпендикулярен обоим аргументам, а его длина равна площади
 * параллелограмма, построенного на векторах. Направление выбирается по
 * правилу правой руки: x cross y = z.
 *
 * @param a Первый вектор.
 * @param b Второй вектор.
 * @return Векторное произведение a x b.
 */
template <typename T>
constexpr vec<T, 3> cross(const vec<T, 3>& a, const vec<T, 3>& b) noexcept {
    return vec<T, 3>{
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    };
}

/**
 * @brief Псевдоскалярное произведение двумерных векторов.
 *
 * Равно z-компоненте векторного произведения (a.x, a.y, 0) и (b.x, b.y, 0).
 * Знак показывает, куда повёрнут вектор b относительно a: положительный
 * означает поворот против часовой стрелки, отрицательный по часовой, ноль
 * означает коллинеарность.
 *
 * @param a Первый вектор.
 * @param b Второй вектор.
 * @return Скаляр a.x * b.y - a.y * b.x.
 */
template <typename T>
constexpr T cross(const vec<T, 2>& a, const vec<T, 2>& b) noexcept {
    return a.x * b.y - a.y * b.x;
}

/**
 * @brief Квадрат длины вектора: сумма квадратов компонент.
 *
 * Выгоднее length(), если нужно только сравнить длины: корень не вычисляется,
 * а порядок сохраняется.
 *
 * @param v Вектор.
 * @return Квадрат евклидовой нормы.
 */
template <typename T, int N>
constexpr T length_sq(const vec<T, N>& v) noexcept {
    return dot(v, v);
}

/**
 * @brief Длина вектора (евклидова норма).
 *
 * Корень работает и в constexpr.
 *
 * @param v Вектор.
 * @return Длина вектора.
 */
template <typename T, int N>
constexpr T length(const vec<T, N>& v) noexcept {
    static_assert(std::is_floating_point_v<T>,
                  "gremath::length требует float или double");
    return detail::sqrt(length_sq(v));
}

/**
 * @brief Расстояние между точками a и b: length(b - a).
 * @param a Первая точка.
 * @param b Вторая точка.
 * @return Расстояние между точками.
 */
template <typename T, int N>
constexpr T distance(const vec<T, N>& a, const vec<T, N>& b) noexcept {
    static_assert(std::is_floating_point_v<T>,
                  "gremath::distance требует float или double");
    return length(b - a);
}

/**
 * @brief Нормализация: вектор той же направленности с единичной длиной.
 *
 * Для нулевого вектора направление не определено, и деление на ноль даст NaN
 * или бесконечности. Если нулевой вектор возможен, проверьте длину заранее.
 *
 * @param v Вектор.
 * @return Единичный вектор сонаправленный с v.
 */
template <typename T, int N>
constexpr vec<T, N> normalize(const vec<T, N>& v) noexcept {
    static_assert(std::is_floating_point_v<T>,
                  "gremath::normalize требует float или double");
    return v / length(v);
}

// ---------------------------------------------------------------------------
// Интерполяция и покомпонентные операции
// ---------------------------------------------------------------------------

/**
 * @brief Линейная интерполяция векторов: a + (b - a) * t.
 *
 * Как и для скаляров, значение t может выходить за пределы [0, 1], тогда
 * это экстраполяция.
 *
 * @param a Значение при t = 0.
 * @param b Значение при t = 1.
 * @param t Коэффициент интерполяции.
 * @return Интерполированный вектор.
 */
template <typename T, int N>
constexpr vec<T, N> lerp(const vec<T, N>& a, const vec<T, N>& b, T t) noexcept {
    return a + (b - a) * t;
}

/**
 * @brief Покомпонентный минимум двух векторов.
 * @param a Первый вектор.
 * @param b Второй вектор.
 * @return Вектор из минимумов по каждой компоненте.
 */
template <typename T, int N>
constexpr vec<T, N> min(const vec<T, N>& a, const vec<T, N>& b) noexcept {
    vec<T, N> result{};
    for (int i = 0; i < N; ++i) {
        result[i] = a[i] < b[i] ? a[i] : b[i];
    }
    return result;
}

/**
 * @brief Покомпонентный максимум двух векторов.
 * @param a Первый вектор.
 * @param b Второй вектор.
 * @return Вектор из максимумов по каждой компоненте.
 */
template <typename T, int N>
constexpr vec<T, N> max(const vec<T, N>& a, const vec<T, N>& b) noexcept {
    vec<T, N> result{};
    for (int i = 0; i < N; ++i) {
        result[i] = a[i] > b[i] ? a[i] : b[i];
    }
    return result;
}

/**
 * @brief Покомпонентный модуль: отрицательные компоненты меняют знак.
 * @param v Вектор.
 * @return Вектор модулей компонент.
 */
template <typename T, int N>
constexpr vec<T, N> abs(const vec<T, N>& v) noexcept {
    vec<T, N> result{};
    for (int i = 0; i < N; ++i) {
        result[i] = v[i] < T{0} ? -v[i] : v[i];
    }
    return result;
}

/**
 * @brief Ограничение каждой компоненты общим отрезком [lo, hi].
 * @param v Вектор.
 * @param lo Нижняя граница.
 * @param hi Верхняя граница.
 * @return Вектор, компоненты которого лежат в [lo, hi].
 */
template <typename T, int N>
constexpr vec<T, N> clamp(const vec<T, N>& v, T lo, T hi) noexcept {
    vec<T, N> result{};
    for (int i = 0; i < N; ++i) {
        result[i] = clamp(v[i], lo, hi);
    }
    return result;
}

/**
 * @brief Ограничение каждой компоненты своим отрезком [lo[i], hi[i]].
 *
 * Удобно для ограничения позиции в прямоугольной области.
 *
 * @param v Вектор.
 * @param lo Вектор нижних границ.
 * @param hi Вектор верхних границ.
 * @return Вектор, где result[i] лежит между lo[i] и hi[i].
 */
template <typename T, int N>
constexpr vec<T, N> clamp(const vec<T, N>& v, const vec<T, N>& lo,
                          const vec<T, N>& hi) noexcept {
    vec<T, N> result{};
    for (int i = 0; i < N; ++i) {
        result[i] = clamp(v[i], lo[i], hi[i]);
    }
    return result;
}

/**
 * @brief Покомпонентная проверка близости.
 *
 * Каждая пара компонент должна отличаться не больше чем на eps.
 *
 * @param a Первый вектор.
 * @param b Второй вектор.
 * @param eps Допустимое абсолютное отклонение по каждой компоненте.
 * @return true, если все компоненты близки по модулю.
 */
template <typename T, int N>
constexpr bool is_near(const vec<T, N>& a, const vec<T, N>& b,
                       T eps = std::numeric_limits<T>::epsilon()) noexcept {
    for (int i = 0; i < N; ++i) {
        if (!is_near(a[i], b[i], eps)) {
            return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Отражение, преломление и проекция
// ---------------------------------------------------------------------------

/**
 * @brief Отражение вектора относительно плоскости с нормалью n.
 *
 * Формула: result = v - 2 * dot(v, n) * n. Нормаль должна быть единичной,
 * иначе плоскость отражения исказится. Направление v значения не имеет:
 * работает и для падающего, и для отражённого луча.
 *
 * @param v Вектор.
 * @param n Единичная нормаль плоскости.
 * @return Отражённый вектор.
 */
template <typename T, int N>
constexpr vec<T, N> reflect(const vec<T, N>& v, const vec<T, N>& n) noexcept {
    return v - n * (T{2} * dot(v, n));
}

/**
 * @brief Преломление луча на границе двух сред по закону Снеллиуса.
 *
 * v это падающий луч, направленный к поверхности, n это единичная нормаль,
 * направленная навстречу лучу, eta это отношение показателей преломления
 * eta = n_из / n_в. Формула совпадает с GLSL refract. Если подкоренное
 * выражение отрицательно, происходит полное внутреннее отражение: функция
 * возвращает нулевой вектор, и луч не проходит внутрь.
 *
 * @param v Падающий луч.
 * @param n Единичная нормаль навстречу лучу.
 * @param eta Отношение показателей преломления.
 * @return Преломлённый луч или нулевой вектор при полном внутреннем
 * отражении.
 */
template <typename T>
constexpr vec<T, 3> refract(const vec<T, 3>& v, const vec<T, 3>& n,
                            T eta) noexcept {
    static_assert(std::is_floating_point_v<T>,
                  "gremath::refract требует float или double");
    const T cos_i = dot(n, v);
    const T k = T{1} - eta * eta * (T{1} - cos_i * cos_i);
    if (k < T{0}) {
        return vec<T, 3>{};
    }
    return v * eta - n * (eta * cos_i + detail::sqrt(k));
}

/**
 * @brief Проекция вектора v на направление onto.
 *
 * Формула: onto * (dot(v, onto) / dot(onto, onto)). Вектор onto не обязан
 * быть единичным, но не должен быть нулевым.
 *
 * @param v Проецируемый вектор.
 * @param onto Направление проекции.
 * @return Векторная проекция v на onto.
 */
template <typename T, int N>
constexpr vec<T, N> project(const vec<T, N>& v, const vec<T, N>& onto) noexcept {
    return onto * (dot(v, onto) / dot(onto, onto));
}

/**
 * @brief Ортогональная составляющая v относительно onto.
 *
 * Равна v минус его проекция. Вместе project и reject раскладывают вектор
 * на две перпендикулярные части.
 *
 * @param v Исходный вектор.
 * @param onto Направление проекции.
 * @return Составляющая v, перпендикулярная onto.
 */
template <typename T, int N>
constexpr vec<T, N> reject(const vec<T, N>& v, const vec<T, N>& onto) noexcept {
    return v - project(v, onto);
}

} // namespace gremath
