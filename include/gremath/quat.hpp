/**
 * @file quat.hpp
 * @brief Кватернионы и повороты с их помощью.
 *
 * gremath: лёгкая математическая библиотека на C++ без внешних зависимостей.
 * Copyright (c) 2026 Greg
 * SPDX-License-Identifier: MIT
 *
 * Кватернион хранится как q = w + x*i + y*j + z*k, но поля идут в порядке
 * x, y, z, w. Единичный кватернион (0, 0, 0, 1) задаёт поворот на ноль
 * градусов и стоит по умолчанию: quat q; создаёт именно его. Это отличается
 * от векторов и матриц, которые по умолчанию нулевые, зато пустой кватернион
 * сразу пригоден для поворота.
 *
 * Единичный кватернион поворачивает вектор v по формуле q * v * q^-1.
 * В библиотеке для этого есть оператор q * v и функция rotate(q, v).
 * Умножение кватернионов соответствует композиции поворотов и читается
 * справа налево: (a * b) поворачивает вектор сначала на b, затем на a.
 * Это совпадает с порядком умножения матриц.
 *
 * Кватернионы q и -q задают один и тот же поворот: они отличаются знаком
 * всех четырёх компонент. При интерполяции slerp и nlerp выбирается короткая
 * дуга, поэтому знак второго кватерниона при необходимости меняется.
 *
 * Здесь же лежат функции связи с матрицами: from_matrix, to_matrix3,
 * to_matrix4, а также look_rotation. Они требуют заголовок mat.hpp, который
 * подключается первым.
 */

#pragma once

#include "mat.hpp"

#include <cmath>
#include <limits>
#include <type_traits>

namespace gremath {

// ---------------------------------------------------------------------------
// Тип кватерниона
// ---------------------------------------------------------------------------

/**
 * @brief Кватернион над вещественным типом T (float или double).
 *
 * @tparam T Тип компонент, float или double.
 */
template <typename T>
struct quat_t {
    static_assert(std::is_floating_point_v<T>,
                  "gremath::quat_t требует float или double");

    T x = T{0}; ///< Коэффициент при мнимой единице i.
    T y = T{0}; ///< Коэффициент при мнимой единице j.
    T z = T{0}; ///< Коэффициент при мнимой единице k.
    T w = T{1}; ///< Вещественная часть; единица означает единичный кватернион.

    /**
     * @brief Доступ к компоненте по индексу.
     * @param i Номер компоненты: 0 это x, 1 это y, 2 это z, 3 это w.
     * @return Ссылка на компоненту.
     */
    constexpr T& operator[](int i) noexcept {
        return i == 0 ? x : (i == 1 ? y : (i == 2 ? z : w));
    }

    /**
     * @brief Доступ к компоненте по индексу для константного кватерниона.
     * @param i Номер компоненты: 0 это x, 1 это y, 2 это z, 3 это w.
     * @return Константная ссылка на компоненту.
     */
    constexpr const T& operator[](int i) const noexcept {
        return i == 0 ? x : (i == 1 ? y : (i == 2 ? z : w));
    }

    /**
     * @brief Количество компонент кватерниона.
     * @return Всегда 4.
     */
    static constexpr int size() noexcept { return 4; }

    /**
     * @brief Единичный кватернион, поворот на ноль.
     * @return Кватернион (0, 0, 0, 1), совпадает с quat{}.
     */
    static constexpr quat_t identity() noexcept { return quat_t{}; }

    /**
     * @brief Поворот вокруг оси axis на угол angle.
     *
     * Ось не обязана быть единичной, функция нормализует её сама. Нулевая
     * ось не задаёт поворот, для неё возвращается единичный кватернион.
     *
     * Формула: q = (axis * sin(angle / 2), cos(angle / 2)). Полуугол
     * появляется потому, что при повороте на угол angle вектор умножается
     * на q и q^-1, и половинные углы складываются в полный.
     *
     * @param axis Ось вращения, не обязательно единичная.
     * @param angle Угол поворота в радианах.
     * @return Кватернион поворота.
     */
    static quat_t from_axis_angle(const vec<T, 3>& axis, T angle) noexcept {
        const T len_sq = length_sq(axis);
        if (len_sq == T{0}) {
            return identity();
        }
        const vec<T, 3> a = axis / detail::sqrt(len_sq);
        const T half = angle / T{2};
        const T s = std::sin(half);
        return quat_t{a.x * s, a.y * s, a.z * s, std::cos(half)};
    }

    /**
     * @brief Поворот по углам Эйлера yaw, pitch, roll.
     *
     * Конвенция зафиксирована одна, чтобы не было разночтений:
     * yaw это рыскание вокруг оси Y, pitch это тангаж вокруг оси X,
     * roll это крен вокруг оси Z. Повороты активные, система координат
     * правая. Матрица поворота равна R_y(yaw) * R_x(pitch) * R_z(roll),
     * то есть к вектору сначала применяется roll, затем pitch, затем yaw.
     *
     * @param yaw Рыскание вокруг Y, радианы.
     * @param pitch Тангаж вокруг X, радианы.
     * @param roll Крен вокруг Z, радианы.
     * @return Кватернион поворота.
     */
    static quat_t from_euler(T yaw, T pitch, T roll) noexcept {
        const quat_t q_yaw = from_axis_angle(vec<T, 3>{T{0}, T{1}, T{0}}, yaw);
        const quat_t q_pitch = from_axis_angle(vec<T, 3>{T{1}, T{0}, T{0}}, pitch);
        const quat_t q_roll = from_axis_angle(vec<T, 3>{T{0}, T{0}, T{1}}, roll);
        return q_yaw * q_pitch * q_roll;
    }

    /**
     * @brief Кватернион из матрицы поворота 3x3.
     *
     * Матрица должна быть ортонормированной и иметь определитель +1.
     * Если в матрице есть масштаб или сдвиг, результат не задаёт чистый
     * поворот. Функция устойчива к выбору ветви: в зависимости от следа
     * матрицы выбирается та компонента кватерниона, которая получится
     * наибольшей, чтобы не делить на близкое к нулю число. В конце результат
     * нормализуется, это убирает накопленную ошибку округления.
     *
     * Формулы для следа trace = r00 + r11 + r22 дают w = sqrt(trace + 1) / 2,
     * а разности внедиагональных элементов делятся на 4w и дают x, y, z.
     * Для трёх остальных ветвей главной считается компонента x, y или z,
     * и формулы поворачиваются соответствующим образом.
     *
     * @param m Матрица поворота 3x3.
     * @return Кватернион поворота.
     */
    static constexpr quat_t from_matrix(const mat<T, 3>& m) noexcept {
        // r[строка][столбец]; в матрице по столбцам m[столбец][строка].
        const T r00 = m[0][0];
        const T r10 = m[0][1];
        const T r20 = m[0][2];
        const T r01 = m[1][0];
        const T r11 = m[1][1];
        const T r21 = m[1][2];
        const T r02 = m[2][0];
        const T r12 = m[2][1];
        const T r22 = m[2][2];

        const T trace = r00 + r11 + r22;
        quat_t q{};

        if (trace > T{0}) {
            const T s = T{2} * detail::sqrt(trace + T{1});
            q.w = T{0.25} * s;
            q.x = (r21 - r12) / s;
            q.y = (r02 - r20) / s;
            q.z = (r10 - r01) / s;
        } else if (r00 > r11 && r00 > r22) {
            const T s = T{2} * detail::sqrt(T{1} + r00 - r11 - r22);
            q.w = (r21 - r12) / s;
            q.x = T{0.25} * s;
            q.y = (r01 + r10) / s;
            q.z = (r02 + r20) / s;
        } else if (r11 > r22) {
            const T s = T{2} * detail::sqrt(T{1} + r11 - r00 - r22);
            q.w = (r02 - r20) / s;
            q.x = (r01 + r10) / s;
            q.y = T{0.25} * s;
            q.z = (r12 + r21) / s;
        } else {
            const T s = T{2} * detail::sqrt(T{1} + r22 - r00 - r11);
            q.w = (r10 - r01) / s;
            q.x = (r02 + r20) / s;
            q.y = (r12 + r21) / s;
            q.z = T{0.25} * s;
        }
        return normalize(q);
    }

    /**
     * @brief Кватернион look_rotation.
     *
     * Поворот, при котором локальная ось -Z смотрит вдоль forward,
     * а локальный верх +Y по возможности совпадает с up. Такая конвенция
     * согласована с камерой из mat::look_at: камера смотрит вдоль -Z,
     * а forward это направление взгляда.
     *
     * forward и up не обязаны быть единичными и перпендикулярными друг другу.
     * Функция строит ортонормированный базис: f = normalize(forward),
     * s = normalize(f cross up), u = s cross f. Столбцы матрицы поворота
     * равны s, u и -f. Вектор up не должен быть коллинеарен forward.
     *
     * @param forward Направление взгляда, вдоль -Z.
     * @param up Примерное направление верха.
     * @return Кватернион поворота камеры.
     */
    static constexpr quat_t look_rotation(const vec<T, 3>& forward,
                                          const vec<T, 3>& up) noexcept {
        const vec<T, 3> f = normalize(forward);
        const vec<T, 3> s = normalize(cross(f, up));
        const vec<T, 3> u = cross(s, f);
        mat<T, 3> m{};
        m[0] = s;    // локальная ось X смотрит вправо
        m[1] = u;    // локальная ось Y смотрит вверх
        m[2] = -f;   // локальная ось Z смотрит назад, противоположно взгляду
        return from_matrix(m);
    }

    /**
     * @brief Матрица поворота 3x3 для этого кватерниона.
     *
     * Формула считает, что кватернион единичный. Для произвольного
     * кватерниона матрица получится умноженной на |q|^2, то есть с масштабом.
     *
     * @return Матрица поворота 3x3.
     */
    constexpr mat<T, 3> to_matrix3() const noexcept {
        const T xx = x * x;
        const T yy = y * y;
        const T zz = z * z;
        const T xy = x * y;
        const T xz = x * z;
        const T yz = y * z;
        const T wx = w * x;
        const T wy = w * y;
        const T wz = w * z;

        mat<T, 3> m{};
        m[0][0] = T{1} - T{2} * (yy + zz);
        m[0][1] = T{2} * (xy + wz);
        m[0][2] = T{2} * (xz - wy);

        m[1][0] = T{2} * (xy - wz);
        m[1][1] = T{1} - T{2} * (xx + zz);
        m[1][2] = T{2} * (yz + wx);

        m[2][0] = T{2} * (xz + wy);
        m[2][1] = T{2} * (yz - wx);
        m[2][2] = T{1} - T{2} * (xx + yy);
        return m;
    }

    /**
     * @brief Матрица поворота 4x4 для этого кватерниона.
     *
     * Поворот 3x3 стоит в левом верхнем углу, последняя строка и столбец
     * как у единичной матрицы.
     *
     * @return Матрица поворота 4x4.
     */
    constexpr mat<T, 4> to_matrix4() const noexcept {
        const mat<T, 3> r = to_matrix3();
        mat<T, 4> m = mat<T, 4>::identity();
        for (int c = 0; c < 3; ++c) {
            for (int row = 0; row < 3; ++row) {
                m[c][row] = r[c][row];
            }
        }
        return m;
    }
};

using quat = quat_t<float>;  ///< Кватернион float.
using dquat = quat_t<double>; ///< Кватернион double.

// ---------------------------------------------------------------------------
// Арифметика кватернионов
// ---------------------------------------------------------------------------

/**
 * @brief Сложение кватернионов поэлементно.
 * @param a Первый кватернион.
 * @param b Второй кватернион.
 * @return Сумма.
 */
template <typename T>
constexpr quat_t<T> operator+(const quat_t<T>& a, const quat_t<T>& b) noexcept {
    return quat_t<T>{a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w};
}

/**
 * @brief Вычитание кватернионов поэлементно.
 * @param a Уменьшаемое.
 * @param b Вычитаемое.
 * @return Разность.
 */
template <typename T>
constexpr quat_t<T> operator-(const quat_t<T>& a, const quat_t<T>& b) noexcept {
    return quat_t<T>{a.x - b.x, a.y - b.y, a.z - b.z, a.w - b.w};
}

/**
 * @brief Унарный минус: меняет знак всех компонент.
 *
 * Кватернион -q задаёт тот же поворот, что и q.
 *
 * @param q Исходный кватернион.
 * @return Кватернион с противоположными знаками компонент.
 */
template <typename T>
constexpr quat_t<T> operator-(const quat_t<T>& q) noexcept {
    return quat_t<T>{-q.x, -q.y, -q.z, -q.w};
}

/**
 * @brief Умножение кватернионов (произведение Гамильтона).
 *
 * Для базисных мнимых единиц i*i = j*j = k*k = ijk = -1. Если a задаёт
 * поворот A, а b задаёт поворот B, то a * b задаёт композицию: сначала B,
 * затем A. Это та же очерёдность, что у матриц.
 *
 * Векторная часть произведения выглядит как w1*v2 + w2*v1 + v1 cross v2,
 * а скалярная как w1*w2 - dot(v1, v2). Ниже формулы расписаны по
 * компонентам, чтобы не создавать временных векторов и не зависеть от
 * порядка вычислений.
 *
 * @param a Левый кватернион, поворот применяется последним.
 * @param b Правый кватернион, поворот применяется первым.
 * @return Произведение a * b.
 */
template <typename T>
constexpr quat_t<T> operator*(const quat_t<T>& a, const quat_t<T>& b) noexcept {
    return quat_t<T>{
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    };
}

/**
 * @brief Умножение кватерниона на скаляр.
 * @param q Кватернион.
 * @param s Скаляр.
 * @return Кватернион, умноженный на s.
 */
template <typename T>
constexpr quat_t<T> operator*(const quat_t<T>& q, T s) noexcept {
    return quat_t<T>{q.x * s, q.y * s, q.z * s, q.w * s};
}

/**
 * @brief Умножение скаляра на кватернион.
 * @param s Скаляр.
 * @param q Кватернион.
 * @return Кватернион, умноженный на s.
 */
template <typename T>
constexpr quat_t<T> operator*(T s, const quat_t<T>& q) noexcept {
    return q * s;
}

/**
 * @brief Деление кватерниона на скаляр.
 * @param q Кватернион.
 * @param s Скаляр, не равный нулю.
 * @return Кватернион, разделённый на s.
 */
template <typename T>
constexpr quat_t<T> operator/(const quat_t<T>& q, T s) noexcept {
    return quat_t<T>{q.x / s, q.y / s, q.z / s, q.w / s};
}

/**
 * @brief Составное сложение кватернионов.
 * @param a Левый аргумент, меняется на месте.
 * @param b Прибавляемый кватернион.
 * @return Ссылка на a.
 */
template <typename T>
constexpr quat_t<T>& operator+=(quat_t<T>& a, const quat_t<T>& b) noexcept {
    a.x += b.x;
    a.y += b.y;
    a.z += b.z;
    a.w += b.w;
    return a;
}

/**
 * @brief Составное вычитание кватернионов.
 * @param a Левый аргумент, меняется на месте.
 * @param b Вычитаемый кватернион.
 * @return Ссылка на a.
 */
template <typename T>
constexpr quat_t<T>& operator-=(quat_t<T>& a, const quat_t<T>& b) noexcept {
    a.x -= b.x;
    a.y -= b.y;
    a.z -= b.z;
    a.w -= b.w;
    return a;
}

/**
 * @brief Умножение кватерниона на скаляр на месте.
 * @param q Кватернион, меняется на месте.
 * @param s Скаляр.
 * @return Ссылка на q.
 */
template <typename T>
constexpr quat_t<T>& operator*=(quat_t<T>& q, T s) noexcept {
    q.x *= s;
    q.y *= s;
    q.z *= s;
    q.w *= s;
    return q;
}

/**
 * @brief Точное сравнение всех компонент.
 *
 * Помните, что q и -q задают один поворот, но сравнение == считает их
 * разными. Для поворотов сравнивайте результат вращения векторов или
 * матрицы, а не сами компоненты.
 *
 * @param a Первый кватернион.
 * @param b Второй кватернион.
 * @return true, если все компоненты совпадают точно.
 */
template <typename T>
constexpr bool operator==(const quat_t<T>& a, const quat_t<T>& b) noexcept {
    return a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w;
}

// ---------------------------------------------------------------------------
// Вращение векторов
// ---------------------------------------------------------------------------

/**
 * @brief Поворот трёхмерного вектора кватернионом.
 *
 * Формула через векторную часть u = (x, y, z):
 * @code
 * t = 2 * (u cross v);
 * result = v + w * t + (u cross t);
 * @endcode
 * Это переписанное произведение q * (0, v) * q^-1 без лишних операций.
 * Деление на норму сокращается внутри формулы, поэтому результат это чистый
 * поворот: длина вектора сохраняется даже для неединичного кватерниона.
 * Нулевой кватернион не задаёт поворот, для него результат не определён.
 *
 * @param q Кватернион поворота, ненулевой.
 * @param v Вектор.
 * @return Повёрнутый вектор.
 */
template <typename T>
constexpr vec<T, 3> operator*(const quat_t<T>& q, const vec<T, 3>& v) noexcept {
    const vec<T, 3> u{q.x, q.y, q.z};
    const vec<T, 3> t = T{2} * cross(u, v);
    return v + q.w * t + cross(u, t);
}

/**
 * @brief То же вращение в виде именованной функции.
 * @param q Кватернион поворота.
 * @param v Вектор.
 * @return Повёрнутый вектор, равно q * v.
 */
template <typename T>
constexpr vec<T, 3> rotate(const quat_t<T>& q, const vec<T, 3>& v) noexcept {
    return q * v;
}

// ---------------------------------------------------------------------------
// Норма, сопряжение, обратный кватернион
// ---------------------------------------------------------------------------

/**
 * @brief Скалярное произведение кватернионов как четырёхмерных векторов.
 *
 * Для единичных кватернионов это косинус половины угла между поворотами.
 *
 * @param a Первый кватернион.
 * @param b Второй кватернион.
 * @return Скалярное произведение.
 */
template <typename T>
constexpr T dot(const quat_t<T>& a, const quat_t<T>& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

/**
 * @brief Квадрат нормы кватерниона: x^2 + y^2 + z^2 + w^2.
 * @param q Кватернион.
 * @return Квадрат нормы.
 */
template <typename T>
constexpr T norm_sq(const quat_t<T>& q) noexcept {
    return dot(q, q);
}

/**
 * @brief Норма (длина) кватерниона как четырёхмерного вектора.
 * @param q Кватернион.
 * @return Норма.
 */
template <typename T>
constexpr T norm(const quat_t<T>& q) noexcept {
    return detail::sqrt(norm_sq(q));
}

/**
 * @brief Нормализация кватерниона: деление всех компонент на норму.
 *
 * После неё кватернион задаёт чистый поворот без масштаба.
 *
 * @param q Ненулевой кватернион.
 * @return Единичный кватернион.
 *
 * @warning Нулевой кватернион нормализовать нельзя, получится деление
 * на ноль.
 */
template <typename T>
constexpr quat_t<T> normalize(const quat_t<T>& q) noexcept {
    return q / norm(q);
}

/**
 * @brief Сопряжение: меняет знак мнимой части, вещественная остаётся.
 *
 * Для единичного кватерниона сопряжение совпадает с обратным поворотом.
 *
 * @param q Кватернион.
 * @return Сопряжённый кватернион.
 */
template <typename T>
constexpr quat_t<T> conjugate(const quat_t<T>& q) noexcept {
    return quat_t<T>{-q.x, -q.y, -q.z, q.w};
}

/**
 * @brief Обратный кватернион: q^-1 = conjugate(q) / norm_sq(q).
 *
 * Для единичного кватерниона норма равна единице, и обратный совпадает
 * с сопряжённым. Для произвольного кватерниона деление на норму нужно,
 * чтобы q * q^-1 дало единицу.
 *
 * @param q Ненулевой кватернион.
 * @return Обратный кватернион.
 */
template <typename T>
constexpr quat_t<T> inverse(const quat_t<T>& q) noexcept {
    return conjugate(q) / norm_sq(q);
}

// ---------------------------------------------------------------------------
// Интерполяция поворотов
// ---------------------------------------------------------------------------

/**
 * @brief Нормализованная линейная интерполяция nlerp.
 *
 * Сначала проверяется знак скалярного произведения: если dot(a, b) < 0,
 * второй кватернион заменяется на противоположный. Так интерполяция идёт
 * по короткой дуге, а не по почти полному обороту. Затем компоненты
 * смешиваются линейно и результат нормализуется. Скорость вращения немного
 * неравномерна, зато nlerp дешевле slerp и подходит для малых углов между
 * поворотами. Оба кватерниона должны быть единичными.
 *
 * @param a Начальный единичный кватернион.
 * @param b Конечный единичный кватернион.
 * @param t Коэффициент интерполяции от 0 до 1.
 * @return Нормализованный кватернион на короткой дуге.
 */
template <typename T>
constexpr quat_t<T> nlerp(const quat_t<T>& a, const quat_t<T>& b,
                          T t) noexcept {
    const quat_t<T> b_short = dot(a, b) < T{0} ? -b : b;
    return normalize(a + (b_short - a) * t);
}

/**
 * @brief Сферическая линейная интерполяция slerp.
 *
 * Идёт по кратчайшей дуге большой окружности на единичной сфере
 * кватернионов с постоянной угловой скоростью. При t = 0 возвращает a,
 * при t = 1 возвращает b (с точностью до знака, если был выбран короткий
 * путь). Оба кватерниона должны быть единичными.
 *
 * Если угол между поворотами мал, sin(theta) близок к нулю и формула
 * теряет устойчивость. В этом случае (1 - cos(theta) порядка машинного
 * эпсилона) функция переключается на nlerp: результат практически
 * не отличается, а деления на маленькое число нет.
 *
 * @param a Начальный единичный кватернион.
 * @param b Конечный единичный кватернион.
 * @param t Коэффициент интерполяции от 0 до 1.
 * @return Нормализованный кватернион на кратчайшей дуге.
 */
template <typename T>
quat_t<T> slerp(const quat_t<T>& a, const quat_t<T>& b, T t) {
    T d = dot(a, b);
    quat_t<T> b_short = b;
    if (d < T{0}) {
        d = -d;
        b_short = -b_short;
    }
    if (d > T{1}) {
        d = T{1};
    }
    const T eps = T{4} * std::numeric_limits<T>::epsilon();
    if (T{1} - d <= eps) {
        return normalize(a + (b_short - a) * t);
    }
    const T theta = std::acos(d);
    const T sin_theta = std::sin(theta);
    const T weight_a = std::sin((T{1} - t) * theta) / sin_theta;
    const T weight_b = std::sin(t * theta) / sin_theta;
    return normalize(a * weight_a + b_short * weight_b);
}

/**
 * @brief Поэлементная проверка близости двух кватернионов с допуском eps.
 *
 * Как и для оператора ==, кватернионы q и -q считаются разными.
 *
 * @param a Первый кватернион.
 * @param b Второй кватернион.
 * @param eps Допустимое абсолютное отклонение по каждой компоненте.
 * @return true, если все компоненты близки по модулю.
 */
template <typename T>
constexpr bool is_near(const quat_t<T>& a, const quat_t<T>& b,
                       T eps = std::numeric_limits<T>::epsilon()) noexcept {
    return is_near(a.x, b.x, eps) && is_near(a.y, b.y, eps) &&
           is_near(a.z, b.z, eps) && is_near(a.w, b.w, eps);
}

} // namespace gremath
