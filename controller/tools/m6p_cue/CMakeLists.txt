# Host preview of the firmware cue engine for baked runs (r14_pose_run.py --m6p-cue).
#   cmake -S controller/tools/m6p_cue -B build-m6p-cue
#   cmake --build build-m6p-cue --config Release      -> build-m6p-cue/Release/m6p_cue.exe
cmake_minimum_required(VERSION 3.20)
project(m6p-cue LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
set(STEWART_CORE ${CMAKE_CURRENT_SOURCE_DIR}/../../stewart-core)
add_executable(m6p_cue m6p_cue.cpp
    ${STEWART_CORE}/src/MotionCueing.cpp
    ${STEWART_CORE}/src/InverseKinematics.cpp)
target_include_directories(m6p_cue PRIVATE ${STEWART_CORE}/include)
target_compile_definitions(m6p_cue PRIVATE SIL_BUILD=1 _USE_MATH_DEFINES _CRT_SECURE_NO_WARNINGS)
if(NOT WIN32)
    target_link_libraries(m6p_cue PRIVATE m)
endif()
