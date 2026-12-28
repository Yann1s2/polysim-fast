cmake_minimum_required(VERSION 3.20)
project(polysim_adapter LANGUAGES C CXX)
if(NOT IS_ABSOLUTE "${POLYDECOMP_DIR}" OR NOT EXISTS "${POLYDECOMP_DIR}/src/optimized/include/polytrack/simulation.h")
    message(FATAL_ERROR "Set POLYDECOMP_DIR to an absolute path to an authorized local checkout")
endif()
set(PT_CHECKED_API ON CACHE BOOL "" FORCE)
set(PT_BUILD_FAITHFUL OFF CACHE BOOL "" FORCE)
set(PT_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(PT_BULLET_PROFILE OFF CACHE BOOL "" FORCE)
set(PT_LTO ON CACHE BOOL "" FORCE)
option(PT_NATIVE_ARCH "Tune for the build machine" ON)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
add_subdirectory("${POLYDECOMP_DIR}" engine)
add_library(polysim_adapter STATIC polydecomp.cpp)
target_compile_features(polysim_adapter PRIVATE cxx_std_17)
target_compile_options(polysim_adapter PRIVATE -fno-fast-math -ffp-contract=off)
target_link_libraries(polysim_adapter PRIVATE polytrack_physics)

option(POLYSIM_TUNED "Enable the single-car collision optimizations" ON)
if(POLYSIM_TUNED)
    target_compile_definitions(polysim_adapter PRIVATE POLYSIM_TUNED=1)
    # Avoid signed overflow in lifetime diagnostic counters on long runs.
    target_compile_options(pt_bullet PRIVATE -fwrapv)
    option(POLYSIM_AUDIT "Recheck skipped contacts and wheel hits with Bullet" OFF)
    if(POLYSIM_AUDIT)
        target_compile_definitions(pt_bullet PRIVATE POLYSIM_AUDIT=1)
    endif()

    # A frame with no impulses can have a null vector::data(). Build a
    # private copy that skips memcpy in this case, even with a zero length.
    set(car "${POLYDECOMP_DIR}/src/optimized/src/car.cpp")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${car}")
    file(READ "${car}" car_text)
    string(REPLACE "std::memcpy(out_, data, size);" "if (size) std::memcpy(out_, data, size);"
           checked_text "${car_text}")
    if(checked_text STREQUAL car_text)
        message(FATAL_ERROR "Unexpected PolyDecomp writer. Check the revision in docs/single-car.md")
    endif()
    set(copy "${CMAKE_CURRENT_BINARY_DIR}/car.cpp")
    file(WRITE "${copy}" "${checked_text}")
    get_target_property(engine_sources polytrack_physics SOURCES)
    list(FIND engine_sources "${car}" index)
    if(index EQUAL -1)
        message(FATAL_ERROR "Unexpected PolyDecomp car source path")
    endif()
    list(REMOVE_AT engine_sources ${index})
    list(INSERT engine_sources ${index} "${copy}")
    set_property(TARGET polytrack_physics PROPERTY SOURCES "${engine_sources}")

    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        apply_bullet.py cache.inl support.inl probe.inl free_body.inl mesh.inl
        wheel_rays.inl tires.inl vehicle.inl damping.inl)
    # The dependency regenerates a private Bullet copy on every configure.
    execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/apply_bullet.py"
                    "${CMAKE_BINARY_DIR}" COMMAND_ERROR_IS_FATAL ANY)
endif()

if(POLYSIM_TUNED AND (CMAKE_OSX_ARCHITECTURES STREQUAL "arm64" OR CMAKE_SYSTEM_PROCESSOR MATCHES "^(arm64|aarch64)$"))
    add_executable(check_wheels EXCLUDE_FROM_ALL check_wheels.cpp)
    target_compile_features(check_wheels PRIVATE cxx_std_17)
    target_compile_options(check_wheels PRIVATE -ffp-contract=off -fno-fast-math
        "SHELL:-include \"${POLYDECOMP_DIR}/native/compat/bullet_detmath.h\"")
    target_link_libraries(check_wheels PRIVATE pt_bullet)
endif()
