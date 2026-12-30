// gremath: тесты библиотеки.
// Copyright (c) 2026 Greg
// SPDX-License-Identifier: MIT
//
// Точка входа тестового исполняемого файла. Все тесты регистрируются
// статическими объектами в отдельных .cpp и запускаются одной функцией
// run_all. Код возврата ноль означает, что все проверки прошли.

#include "test_framework.hpp"

int main() {
    return gremath_test::run_all();
}
