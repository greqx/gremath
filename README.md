<!--
gremath: лёгкая математическая библиотека на C++ без внешних зависимостей.
Copyright (c) 2026 Greg
SPDX-License-Identifier: MIT
-->

# gremath

Небольшая библиотека линейной алгебры и трёхмерной геометрии на C++20.
Состоит из одних заголовков, не тянет внешних зависимостей и подходит для
графики, физики, робототехники, навигации, игр, обработки данных и любых
других задач, где нужны векторы, матрицы, кватернионы и пересечения.

Код написан без исключений, RTTI и динамических аллокаций. Где позволяет
стандарт C++20, функции помечены `constexpr` и `noexcept`; это касается
арифметики, длин, нормализации, матриц преобразований, `trs`, `decompose_trs`
и геометрических пересечений. Функции с `std::sin`, `std::cos`, `std::tan`
и `std::acos` работают во время выполнения, потому что в C++20 эти
тригонометрические функции не обязаны быть `constexpr`.

## Требования

- Компилятор с поддержкой C++20 (`g++` 13+, `clang++` 16+ или новее).
- CMake 3.20+ нужен только для сборки тестов.
- Внешние библиотеки не требуются.

## Состав

| Заголовок | Содержимое |
|---|---|
| `gremath/core.hpp` | Константы (`pi`, `tau`, `epsilon` и double-версии), `radians`, `degrees`, `clamp`, `lerp`, `smoothstep`, `is_near` |
| `gremath/vec.hpp` | `vec<T, N>`, `vec2/3/4`, `dvec2/3/4`, арифметика, `dot`, `cross`, `length`, `distance`, `normalize`, `lerp`, `min`, `max`, `abs`, `clamp`, `reflect`, `refract`, `project`, `reject` |
| `gremath/mat.hpp` | `mat<T, N>`, `mat2/3/4`, `dmat2/3/4`, арифметика, умножение, `transpose`, `determinant`, `inverse`, `transform_point`, `transform_direction`, `project_point`, `translation`, `scaling`, `rotation`, `rotation_x/y/z`, `look_at`, `perspective`, `perspective_gl`, `ortho`, `ortho_gl` |
| `gremath/quat.hpp` | `quat_t<T>`, `quat`, `dquat`, арифметика, `dot`, `norm`, `normalize`, `conjugate`, `inverse`, `from_axis_angle`, `from_euler`, `from_matrix`, `look_rotation`, `to_matrix3/4`, `rotate`, `nlerp`, `slerp` |
| `gremath/transform.hpp` | `trs`, `trs_parts<T>`, `decompose_trs` |
| `gremath/geometry.hpp` | `ray`, `segment`, `plane`, `aabb`, `sphere`, `frustum` (и double-версии с `d`), `intersect`, `overlaps`, `depth_range` |
| `gremath/gremath.hpp` | Подключает остальные заголовки |

Каждый заголовок самодостаточен: его можно подключать отдельно. Внутри
используются относительные включения, поэтому путь `include/` достаточно
добавить в каталоги поиска заголовков.

## Соглашения

Система координат правая: X вправо, Y вверх, Z на наблюдателя. Векторы
считаются столбцами, матрицы хранятся по столбцам: `m[col][row]` это элемент
в столбце `col` и строке `row`, а `m[col]` это столбец. Умножение матрицы на
вектор записывается как `m * v`. Произведение `A * B` применяется к вектору
справа налево: сначала `B`, затем `A`.

Камера смотрит вдоль `-Z`, поэтому точки перед ней в пространстве вида имеют
отрицательную z-координату. `mat::look_at(eye, target, up)` переводит мир
в пространство вида, `mat::perspective` и `mat::perspective_gl` возвращают
матрицу проекции.

Матрица по умолчанию нулевая, единичная создаётся явно: `mat4::identity()`.
Кватернион по умолчанию единичный: `quat q;` задаёт поворот на ноль, он же
возвращается из `quat::identity()`. Векторы по умолчанию заполнены нулями.
Имена без суффикса (`vec3`, `mat4`, `quat`, `ray`, ...) используют `float`,
имена с буквой `d` в начале (`dvec3`, `dmat4`, `dquat`, `dray`, ...) используют
`double`.

### Глубина и проекции

- `perspective` и `ortho` дают глубину в диапазоне `[0, 1]`, как в Vulkan
  и Direct3D. Ближняя плоскость переходит в 0, дальняя в 1.
- `perspective_gl` и `ortho_gl` дают глубину в диапазоне `[-1, 1]`, как
  в OpenGL. Ближняя плоскость переходит в -1, дальняя в 1.
- У Vulkan ось Y в нормализованных координатах устройства направлена вниз.
  Если целевое API ждёт такую ориентацию, к матрице проекции дополнительно
  применяют отражение `y -> -y`. В библиотеке этой поправки нет, матрицы
  возвращают Y вверх.
- `frustum::from_view_projection(vp, range)` извлекает шесть плоскостей.
  Диапазон глубины задаётся явно: `depth_range::zero_to_one` (по умолчанию)
  для `perspective` и `ortho`, `depth_range::negative_one_to_one` для
  `perspective_gl` и `ortho_gl`. Нормали плоскостей единичные и смотрят внутрь,
  поэтому точка внутри пирамиды даёт неотрицательное `signed_distance` для всех
  шести плоскостей.

### Повороты и преобразования

- `quat::from_axis_angle(axis, angle)` строит поворот вокруг оси на угол
  в радианах. Ось нормализуется автоматически; нулевая ось даёт единичный
  кватернион.
- `quat::from_euler(yaw, pitch, roll)` следует соглашению
  `R = R_y(yaw) * R_x(pitch) * R_z(roll)`: к вектору сначала применяется крен,
  затем тангаж, затем рыскание.
- Умножение кватернионов совпадает с композицией поворотов и читается справа
  налево, как умножение матриц. `quat::from_matrix` переводит ортонормированную
  матрицу поворота в кватернион, `to_matrix3` и `to_matrix4` делают обратное.
- `quat::look_rotation(forward, up)` строит поворот, при котором локальная ось
  `-Z` смотрит вдоль `forward`, а локальная `+Y` направлена вверх. Это та же
  конвенция, что у `mat4::look_at`: матрица из `look_rotation` транспонирована
  к поворотной части матрицы вида.
- `trs(position, rotation, scale)` собирает матрицу `T * R * S`: объект
  масштабируется вдоль своих осей, поворачивается и переносится.
- `decompose_trs(matrix)` возвращает `trs_parts<T>` с полями `position`,
  `rotation`, `scale`; поля доступны и через Structured Bindings. Масштаб
  извлекается как длины первых трёх столбцов. Если определитель матрицы
  отрицателен, отражение переносится в масштаб по X: `scale.x` становится
  отрицательным, а оставшаяся матрица превращается в собственный поворот.
  Из-за этого отрицательный масштаб по Y или Z возвращается как отрицательный
  масштаб по X с другим поворотом, но произведение `T * R * S` совпадает
  с исходной матрицей.

### Геометрия

- Плоскость задаётся уравнением `dot(normal, p) + d = 0`. Нормаль
  в `plane::from_point_normal` и `plane::from_points` нормализуется;
  положительная сторона это сторона, куда указывает нормаль.
- `ray` хранит начало и направление. Параметр `t` в `point_at` и
  пересечениях отсчитывается в единицах длины вектора направления: для
  единичного направления `t` равно расстоянию, для направления длиной 2
  расстоянию равно `2 * t`.
- `intersect` возвращает `std::optional<T>` с ближайшим неотрицательным `t`.
  Касание считается пересечением, точки позади начала луча не учитываются.
  Для луча, который лежит в плоскости или направлен почти параллельно ей,
  пересечения с плоскостью нет; для треугольника с вырожденными вершинами
  или параллельного плоскостью луча тоже нет. Треугольник двусторонний:
  ориентация вершин на результат не влияет.
- Для параллелепипеда используется метод плит: луч, параллельный оси
  и лежащий вне полосы `[min, max]` по этой оси, пересечения не имеет;
  если луч направлен от бокса, оба конца отрезка пересечения отрицательны
  и результат пустой.
- `overlaps(frustum, aabb)` и `overlaps(frustum, sphere)` это консервативные
  тесты отсечения: ложных отрицаний нет, но объект снаружи рядом с ребром или
  углом пирамиды может быть признан видимым. Для отсечения этого хватает.

### Вырожденные случаи

Библиотека не проверяет вырожденные входные данные и не бросает исключений:
- `normalize` нулевого вектора или нулевого кватерниона делит на ноль;
- `inverse` матрицы с нулевым определителем вернёт `NaN` или бесконечности;
- `decompose_trs` матрицы с нулевым масштабом по какой-либо оси делит
  на длину нулевого столбца;
- `look_at` и `look_rotation` требуют, чтобы `up` не был коллинеарен
  направлению взгляда;
- нулевое направление луча и нулевая нормаль плоскости не задают геометрию;
  для луча с нулевым направлением пересечения возвращают пустой результат,
  а `plane::from_point_normal` с нулевой нормалью даёт `NaN`;
- у `aabb` ожидается `min[i] <= max[i]` по каждой оси, у `sphere` ожидается
  неотрицательный радиус;
- `operator[]` у векторов, матриц и кватернионов не проверяет границы;
- `perspective` и `ortho` ожидают положительные `near_plane`, `far_plane`,
  `near_plane < far_plane`, ненулевой `aspect` и правильный порядок границ.

## Пример

```cpp
#include <gremath/gremath.hpp>

#include <cstdio>

int main() {
    using namespace gremath;

    // Повёрнутая модель в точке (0, 0, -5).
    const quat turn =
        quat::from_axis_angle(vec3{0.0f, 1.0f, 0.0f}, radians(30.0f));
    const mat4 model =
        trs(vec3{0.0f, 0.0f, -5.0f}, turn, vec3{1.0f, 1.0f, 1.0f});

    // Камера в начале координат смотрит вдоль -Z.
    const vec3 eye{0.0f, 0.0f, 0.0f};
    const vec3 target{0.0f, 0.0f, -1.0f};
    const vec3 up{0.0f, 1.0f, 0.0f};
    const mat4 view = mat4::look_at(eye, target, up);
    const mat4 proj =
        mat4::perspective(radians(60.0f), 16.0f / 9.0f, 0.1f, 100.0f);

    // Угол куба (1, 1, 1) в локальных координатах переходит в NDC.
    const vec3 ndc = project_point(proj * view * model, vec3{1.0f, 1.0f, 1.0f});
    std::printf("NDC: %.3f %.3f %.3f\n",
                static_cast<double>(ndc.x), static_cast<double>(ndc.y),
                static_cast<double>(ndc.z));

    // Пирамида видимости и луч из центра экрана.
    const frustum f = frustum::from_view_projection(proj * view);
    const aabb box = aabb::from_center_half_extents(vec3{0.0f, 0.0f, -5.0f},
                                                    vec3{1.0f, 1.0f, 1.0f});
    const ray r{eye, vec3{0.0f, 0.0f, -1.0f}};
    if (overlaps(f, box)) {
        if (const auto t = intersect(r, box)) {
            std::printf("попадание: t = %.3f\n", static_cast<double>(*t));
        }
    }

    // Разложение матрицы модели обратно на перенос, поворот и масштаб.
    const auto [position, rotation, scale] = decompose_trs(model);
    std::printf("позиция: %.1f %.1f %.1f, масштаб: %.1f %.1f %.1f, w = %.3f\n",
                static_cast<double>(position.x), static_cast<double>(position.y),
                static_cast<double>(position.z), static_cast<double>(scale.x),
                static_cast<double>(scale.y), static_cast<double>(scale.z),
                static_cast<double>(rotation.w));
    return 0;
}
```

Векторы и матрицы:

```cpp
using namespace gremath;

const vec3 a{1.0f, 2.0f, 3.0f};
const vec3 b{4.0f, 5.0f, 6.0f};
const vec3 n = normalize(cross(a, b));
const float area = length(cross(a, b));

const mat3 rot = mat3::rotation_z(radians(45.0f));
const mat3 inv = inverse(rot);
const bool ok = is_near(rot * inv, mat3::identity(), 1e-5f);
```

Кватернионы и преобразования:

```cpp
using namespace gremath;

const quat q =
    quat::from_euler(radians(90.0f), 0.0f, 0.0f); // рыскание вокруг Y
const quat q_inv = inverse(q);
const vec3 v{0.0f, 0.0f, 1.0f};
const vec3 rotated = q * v; // примерно (1, 0, 0)
const vec3 back = q_inv * rotated;

const mat4 model = trs(vec3{1.0f, 2.0f, 3.0f}, q, vec3{2.0f, 2.0f, 2.0f});
const quat half_turn = slerp(quat::identity(), q, 0.5f);

const quat cam = quat::look_rotation(vec3{0.0f, 0.0f, -1.0f},
                                     vec3{0.0f, 1.0f, 0.0f});
const mat4 view = mat4::look_at(vec3{0.0f, 2.0f, 5.0f}, vec3{0.0f, 0.0f, 0.0f},
                                vec3{0.0f, 1.0f, 0.0f});
```

Геометрия:

```cpp
using namespace gremath;

const plane ground =
    plane::from_point_normal(vec3{0.0f, 0.0f, 0.0f}, vec3{0.0f, 1.0f, 0.0f});
const ray r{vec3{0.0f, 5.0f, 0.0f}, vec3{0.0f, -1.0f, 0.0f}};
if (const auto t = intersect(r, ground)) {
    const vec3 hit = point_at(r, *t); // (0, 0, 0), t = 5
}

const sphere ball{vec3{0.0f, 0.0f, -5.0f}, 1.0f};
const ray to_sphere{vec3{0.0f, 0.0f, 0.0f}, vec3{0.0f, 0.0f, -1.0f}};
const auto hit_sphere = intersect(to_sphere, ball); // t = 4

const mat4 view = mat4::look_at(vec3{0.0f, 0.0f, 0.0f}, vec3{0.0f, 0.0f, -1.0f},
                                vec3{0.0f, 1.0f, 0.0f});
const mat4 proj = mat4::perspective(radians(60.0f), 1.0f, 0.1f, 100.0f);
const aabb box = aabb::from_center_half_extents(vec3{0.0f, 0.0f, -5.0f},
                                                vec3{1.0f, 1.0f, 1.0f});
const bool visible = overlaps(frustum::from_view_projection(proj * view), box);

const auto tri_hit =
    intersect(r, vec3{-1.0f, 0.0f, -1.0f}, vec3{1.0f, 0.0f, -1.0f},
              vec3{0.0f, 0.0f, 1.0f}); // t = 5
```

## Подключение

### CMake

```cmake
add_subdirectory(gremath)
target_link_libraries(мой_проект PRIVATE gremath::gremath)
```

Таргет `gremath::gremath` интерфейсный: он добавляет путь к заголовкам и
требование C++20, компилировать отдельную библиотеку не нужно.

### Без CMake

Скопируйте каталог `include/gremath` в свой проект или добавьте `include/`
в каталоги поиска заголовков и подключайте нужные файлы:

```cpp
#include <gremath/gremath.hpp>
```

## Сборка и тесты

```sh
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

Тесты собираются в исполняемый файл `gremath_tests` и используют собственный
минимальный каркас без внешних зависимостей. Для отключения тестов при
подключении библиотеки передайте `-DGREMMATH_BUILD_TESTS=OFF`. Тестовый
таргет компилируется с `-Wall -Wextra -Wpedantic -Werror` на GCC и Clang
или с `/W4 /permissive-` на MSVC.

Проверка под санитайзерами:

```sh
cmake -S . -B build-san -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer"
cmake --build build-san
./build-san/gremath_tests
```

## Лицензия

MIT, см. файл `LICENSE`. Copyright (c) 2026 Greg.
