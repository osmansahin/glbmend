cmake_minimum_required(VERSION 3.20)
project(mk_mesh_finisher LANGUAGES CXX)

# The public name lives here and nowhere else in the code.
set(PUBLIC_NAME "glbmend" CACHE STRING "Public tool name")
set(PUBLIC_VERSION "0.1.0")
option(MK_BUILD_TESTS "Build unit tests" ON)
option(MK_BUILD_CAPI "Build the shared library with the C ABI" ON)
option(MK_AVX2 "Use AVX2 instructions (needs a CPU from 2013 or later)" ON)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()
find_package(Threads REQUIRED)

add_library(mk_third_party STATIC
  third_party/xatlas/xatlas.cpp
  third_party/meshoptimizer/simplifier.cpp
  third_party/meshoptimizer/allocator.cpp
  third_party/meshoptimizer/vcacheoptimizer.cpp
  third_party/meshoptimizer/vfetchoptimizer.cpp
  third_party/meshoptimizer/indexgenerator.cpp)
target_include_directories(mk_third_party PUBLIC third_party/xatlas third_party/meshoptimizer)
target_compile_definitions(mk_third_party PRIVATE XA_THREAD_COUNT=6u)
target_link_libraries(mk_third_party PUBLIC Threads::Threads)

file(GLOB MK_SOURCES CONFIGURE_DEPENDS src/*.cpp)
add_library(mk STATIC ${MK_SOURCES})
target_include_directories(mk PUBLIC include)
target_include_directories(mk SYSTEM PRIVATE third_party/stb third_party/cgltf)
target_compile_definitions(mk PUBLIC MK_PUBLIC_NAME="${PUBLIC_NAME}" MK_VERSION="${PUBLIC_VERSION}")
target_link_libraries(mk PUBLIC mk_third_party)
set_target_properties(mk mk_third_party PROPERTIES POSITION_INDEPENDENT_CODE ON)

if(MSVC)
  foreach(t mk mk_third_party)
    target_compile_options(${t} PRIVATE /fp:precise /utf-8 /wd4244 /wd4267 $<$<BOOL:${MK_AVX2}>:/arch:AVX2>)
    target_compile_definitions(${t} PUBLIC _CRT_SECURE_NO_WARNINGS NOMINMAX)
  endforeach()
  target_compile_options(mk PRIVATE /W4 /wd4458 /wd4456)
else()
  target_compile_options(mk PRIVATE -Wall)
  # Joining a product and a sum into one operation, as compilers do for ARM, moves decisions in tie cases.
  # Without it every machine gets the same surface.
  foreach(t mk mk_third_party)
    target_compile_options(${t} PRIVATE -ffp-contract=off)
  endforeach()
  if(MK_AVX2 AND CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64|amd64")
    target_compile_options(mk PRIVATE -mavx2)
  endif()
endif()

add_executable(mk_cli apps/main.cpp)
set_target_properties(mk_cli PROPERTIES OUTPUT_NAME ${PUBLIC_NAME})
target_link_libraries(mk_cli PRIVATE mk)
if(MSVC)
  target_compile_options(mk_cli PRIVATE /O2 /utf-8)
endif()

if(MK_BUILD_CAPI AND EXISTS ${CMAKE_SOURCE_DIR}/capi/capi.cpp)
  add_library(mk_shared SHARED capi/capi.cpp)
  target_compile_definitions(mk_shared PRIVATE MK_CAPI_EXPORTS)
  set_target_properties(mk_shared PROPERTIES OUTPUT_NAME mkcore)
  target_link_libraries(mk_shared PRIVATE mk)
endif()

if(MK_BUILD_TESTS AND EXISTS ${CMAKE_SOURCE_DIR}/tests/tests.cpp)
  enable_testing()
  add_executable(mk_tests tests/tests.cpp)
  target_link_libraries(mk_tests PRIVATE mk)
  if(MSVC)
    target_compile_options(mk_tests PRIVATE /O2 /utf-8)
  endif()
  add_executable(mk_quality tests/quality.cpp) # a measuring tool, not a test
  target_link_libraries(mk_quality PRIVATE mk)
  # Independent parts, so that `ctest -j 8` finishes sooner.
  foreach(part RANGE 1 13)
    add_test(NAME unit_${part} COMMAND mk_tests --part ${part}/13)
  endforeach()
  find_package(Python3 COMPONENTS Interpreter)
  if(Python3_FOUND)
    foreach(part RANGE 1 6)
      add_test(NAME cli_${part} COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/test_cli.py $<TARGET_FILE:mk_cli> --part ${part}/6)
    endforeach()
    execute_process(COMMAND ${Python3_EXECUTABLE} -c "import numpy" RESULT_VARIABLE MK_NO_NUMPY OUTPUT_QUIET ERROR_QUIET)
    if(TARGET mk_shared AND NOT MK_NO_NUMPY)
      foreach(part RANGE 1 3)
        add_test(NAME python_${part} COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/python/tests/test_meshfinish.py --part ${part}/3)
        set_tests_properties(python_${part} PROPERTIES ENVIRONMENT "MKCORE_LIBRARY=$<TARGET_FILE:mk_shared>")
      endforeach()
    else()
      message(STATUS "The tests of the Python package are left out: they need NumPy and MK_BUILD_CAPI")
    endif()
  endif()
endif()
