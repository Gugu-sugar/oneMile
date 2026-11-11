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
file(GLOB_RECURSE GAME_SOURCES CONFIGURE_DEPENDS src/*.cpp src/*.h)
add_executable(delivery ${GAME_SOURCES})
target_include_directories(delivery PRIVATE src)
target_link_libraries(delivery PRIVATE glfw glad glm stb nlohmann_json imgui)
# 运行时以项目根目录为基准查找 shaders/ config/（T002 增加命令行覆盖）
target_compile_definitions(delivery PRIVATE PROJECT_ROOT="${CMAKE_SOURCE_DIR}" NOMINMAX WIN32_LEAN_AND_MEAN)
if(MSVC)
    target_compile_options(delivery PRIVATE /W4 /utf-8 /permissive- /external:W0)
    set_property(DIRECTORY PROPERTY VS_STARTUP_PROJECT delivery)
    set_target_properties(delivery PROPERTIES VS_DEBUGGER_WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
endif()
