# gremath: лёгкая математическая библиотека на C++ без внешних зависимостей.
# Copyright (c) 2026 Greg
# SPDX-License-Identifier: MIT
#
# Библиотека состоит из одних заголовков, поэтому здесь только INTERFACE-таргет.
# Подключение в своём проекте:
#   add_subdirectory(gremath)
#   target_link_libraries(мой_проект PRIVATE gremath::gremath)

cmake_minimum_required(VERSION 3.20)
project(gremath VERSION 0.1.0 LANGUAGES CXX)

# Интерфейсный таргет несёт путь к заголовкам и требование C++20.
add_library(gremath INTERFACE)
add_library(gremath::gremath ALIAS gremath)

target_include_directories(gremath INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_compile_features(gremath INTERFACE cxx_std_20)

# Тесты необязательны: отключаются флагом -DGREMMATH_BUILD_TESTS=OFF.
option(GREMMATH_BUILD_TESTS "Собирать тесты gremath" ON)

if(GREMMATH_BUILD_TESTS)
    enable_testing()

    add_executable(gremath_tests
        tests/test_main.cpp
        tests/test_core.cpp
        tests/test_vec.cpp
        tests/test_mat.cpp
        tests/test_quat.cpp
        tests/test_transform.cpp
        tests/test_geometry.cpp)

    target_link_libraries(gremath_tests PRIVATE gremath::gremath)
    set_target_properties(gremath_tests PROPERTIES
        CXX_STANDARD 20
        CXX_STANDARD_REQUIRED ON
        CXX_EXTENSIONS OFF)

    # Предупреждения включаем только для тестов. Заголовки библиотеки
    # компилируются в составе тестов и тоже проверяются этими флагами.
    if(MSVC)
        target_compile_options(gremath_tests PRIVATE /W4 /permissive-)
    else()
        target_compile_options(gremath_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
    endif()

    add_test(NAME gremath_tests COMMAND gremath_tests)
endif()
