cmake_minimum_required(VERSION 3.25)
project(Delivery LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set_property(GLOBAL PROPERTY USE_FOLDERS ON)

# ---------------- 第三方库（third_party/ 只放原样源码，不修改） ----------------
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS    OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_DOCS     OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL        OFF CACHE BOOL "" FORCE)
add_subdirectory(third_party/glfw EXCLUDE_FROM_ALL)
set_target_properties(glfw PROPERTIES FOLDER third_party)

# glad2 header-only：实现放在 src/core/gl_impl.cpp 里（GLAD_GL_IMPLEMENTATION）
add_library(glad INTERFACE)
target_include_directories(glad SYSTEM INTERFACE third_party/glad/include)

add_library(glm INTERFACE)
target_include_directories(glm SYSTEM INTERFACE third_party/glm)
target_compile_definitions(glm INTERFACE GLM_ENABLE_EXPERIMENTAL)

add_library(stb INTERFACE)
target_include_directories(stb SYSTEM INTERFACE third_party/stb)

add_library(nlohmann_json INTERFACE)
target_include_directories(nlohmann_json SYSTEM INTERFACE third_party/nlohmann/include)

add_library(doctest INTERFACE)
target_include_directories(doctest SYSTEM INTERFACE third_party/doctest/include)

set(IMGUI_DIR third_party/imgui)
add_library(imgui STATIC
    ${IMGUI_DIR}/imgui.cpp ${IMGUI_DIR}/imgui_draw.cpp ${IMGUI_DIR}/imgui_tables.cpp
    ${IMGUI_DIR}/imgui_widgets.cpp ${IMGUI_DIR}/imgui_demo.cpp
    ${IMGUI_DIR}/backends/imgui_impl_glfw.cpp ${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp)
target_include_directories(imgui SYSTEM PUBLIC ${IMGUI_DIR} ${IMGUI_DIR}/backends)
target_link_libraries(imgui PUBLIC glfw)
set_target_properties(imgui PROPERTIES FOLDER third_party)

# ---------------- 游戏本体 ----------------
# 除 main.cpp 外的代码编成静态库，exe 和单元测试都链接它
file(GLOB_RECURSE CORE_SOURCES CONFIGURE_DEPENDS src/*.cpp src/*.h)
list(FILTER CORE_SOURCES EXCLUDE REGEX ".*/src/main\\.cpp$")
add_library(delivery_core STATIC ${CORE_SOURCES})
target_include_directories(delivery_core PUBLIC src)
target_link_libraries(delivery_core PUBLIC glfw glad glm stb nlohmann_json imgui)
# 运行时以项目根目录为基准查找 shaders/ config/（可用 --root 覆盖）
target_compile_definitions(delivery_core PUBLIC PROJECT_ROOT="${CMAKE_SOURCE_DIR}" NOMINMAX WIN32_LEAN_AND_MEAN)
if(WIN32)
    target_link_libraries(delivery_core PUBLIC winmm)  # timeBeginPeriod：让 Sleep(1) 精确到约 1 ms
endif()

add_executable(delivery src/main.cpp)
target_link_libraries(delivery PRIVATE delivery_core)

if(MSVC)
    foreach(t delivery_core delivery)
        target_compile_options(${t} PRIVATE /W4 /utf-8 /permissive- /external:W0)
    endforeach()
    set_property(DIRECTORY PROPERTY VS_STARTUP_PROJECT delivery)
    set_target_properties(delivery PROPERTIES VS_DEBUGGER_WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
endif()

# ---------------- 单元测试（doctest + ctest） ----------------
enable_testing()
file(GLOB_RECURSE TEST_SOURCES CONFIGURE_DEPENDS tests/unit/*.cpp)
add_executable(delivery_tests ${TEST_SOURCES})
target_link_libraries(delivery_tests PRIVATE delivery_core doctest)
if(MSVC)
    target_compile_options(delivery_tests PRIVATE /W4 /utf-8 /permissive- /external:W0)
endif()
add_test(NAME unit COMMAND delivery_tests)
