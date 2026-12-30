// gremath: тесты библиотеки.
// Copyright (c) 2026 Greg
// SPDX-License-Identifier: MIT
//
// Минимальный тестовый каркас без внешних зависимостей. Каждый тест это
// функция без аргументов, зарегистрированная макросом GREMMATH_TEST.
// Проверки внутри теста пишутся макросами CHECK и CHECK_NEAR. Если проверка
// не прошла, каркас печатает файл, строку и подробности, но продолжает
// выполнение остальных проверок, чтобы за один запуск увидеть все ошибки.
//
// Почему свой каркас, а не готовая библиотека: у gremath нет внешних
// зависимостей, и тесты не должны тащить их с собой. Здесь достаточно
// вектора функций и пары счётчиков.

#pragma once

#include <cstdio>
#include <vector>

namespace gremath_test {

// Один зарегистрированный тест: имя для вывода и указатель на функцию.
struct test_case {
    const char* name;
    void (*function)();
};

// Общий список тестов. Локальная статическая переменная в inline-функции
// одна на всю программу, поэтому регистрация из разных .cpp работает
// корректно.
inline std::vector<test_case>& registry() {
    static std::vector<test_case> cases;
    return cases;
}

// Регистратор создаётся статическим объектом при загрузке программы
// и добавляет тест в список до вызова main.
struct registrar {
    registrar(const char* name, void (*function)()) {
        registry().push_back(test_case{name, function});
    }
};

// Счётчики проверок и ошибок, тоже общие на всю программу.
inline int& checks() {
    static int count = 0;
    return count;
}

inline int& failures() {
    static int count = 0;
    return count;
}

// Вывод одной ошибки. detail может быть nullptr, если дополнительных
// подробностей нет.
inline void report_failure(const char* file, int line, const char* expression,
                           const char* detail) {
    ++failures();
    if (detail != nullptr) {
        std::printf("  [ошибка] %s:%d: %s (%s)\n", file, line, expression,
                    detail);
    } else {
        std::printf("  [ошибка] %s:%d: %s\n", file, line, expression);
    }
}

// Запуск всех зарегистрированных тестов. Возвращает 0, если ошибок нет,
// и 1, если хотя бы одна проверка провалилась.
inline int run_all() {
    int failed_tests = 0;
    for (const test_case& tc : registry()) {
        const int before = failures();
        tc.function();
        if (failures() != before) {
            ++failed_tests;
            std::printf("[провален] %s\n", tc.name);
        }
    }
    std::printf("Тестов: %zu, проверок: %d, провалено тестов: %d, ошибок: %d\n",
                registry().size(), checks(), failed_tests, failures());
    return failures() == 0 ? 0 : 1;
}

} // namespace gremath_test

// Объявление и регистрация теста. Служебный объект получает имя,
// производное от имени теста, поэтому имена тестов должны быть уникальны
// внутри файла.
#define GREMMATH_TEST(name)                                                  \
    static void name();                                                      \
    static const ::gremath_test::registrar gremath_test_registrar_##name(    \
        #name, &name);                                                       \
    static void name()

// Проверка логического условия. Макрос вариадический, чтобы в выражении
// можно было писать списки инициализации с запятыми: CHECK(v == vec3{1, 2, 3}).
#define CHECK(...)                                                           \
    do {                                                                     \
        ++::gremath_test::checks();                                          \
        if (!(__VA_ARGS__)) {                                                \
            ::gremath_test::report_failure(__FILE__, __LINE__, #__VA_ARGS__, \
                                           nullptr);                         \
        }                                                                    \
    } while (false)

// Проверка близости двух чисел: |actual - expected| <= eps.
// Для вывода значения приводятся к double, чтобы не зависеть от типа.
#define CHECK_NEAR(actual, expected, eps)                                    \
    do {                                                                     \
        ++::gremath_test::checks();                                          \
        const auto gremath_test_actual = (actual);                           \
        const auto gremath_test_expected = (expected);                       \
        const auto gremath_test_eps = (eps);                                 \
        auto gremath_test_diff = gremath_test_actual - gremath_test_expected;\
        if (gremath_test_diff < 0) {                                         \
            gremath_test_diff = -gremath_test_diff;                          \
        }                                                                    \
        if (!(gremath_test_diff <= gremath_test_eps)) {                      \
            char gremath_test_buf[256];                                      \
            std::snprintf(gremath_test_buf, sizeof gremath_test_buf,         \
                          "получено %.9g, ожидалось %.9g, допуск %.3g",     \
                          static_cast<double>(gremath_test_actual),          \
                          static_cast<double>(gremath_test_expected),        \
                          static_cast<double>(gremath_test_eps));            \
            ::gremath_test::report_failure(                                  \
                __FILE__, __LINE__, #actual " ~= " #expected,                \
                gremath_test_buf);                                           \
        }                                                                    \
    } while (false)
