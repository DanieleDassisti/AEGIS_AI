cmake_minimum_required(VERSION 3.16)
project(aegis_ai_core C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

add_library(aegis_core SHARED
    core_c/src/safety_fsm.c
)

target_include_directories(aegis_core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/core_c/include
)

target_compile_definitions(aegis_core
    PRIVATE
        AEGIS_CORE_BUILD_SHARED
)

if(MSVC)
    target_compile_options(aegis_core PRIVATE /O2 /W4 /WX)
else()
    target_compile_options(aegis_core PRIVATE -O2 -Wall -Wextra -Werror)
endif()

if(UNIX AND NOT APPLE)
    target_link_libraries(aegis_core PRIVATE m)
elseif(MINGW)
    target_link_libraries(aegis_core PRIVATE m)
endif()

set_target_properties(aegis_core PROPERTIES
    OUTPUT_NAME "aegis_core"
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
    ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
)

enable_testing()

add_executable(test_safety_fsm
    tests/test_safety_fsm.c
    core_c/src/safety_fsm.c
)

target_include_directories(test_safety_fsm
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/core_c/include
)

if(MSVC)
    target_compile_options(test_safety_fsm PRIVATE /O2 /W4 /WX)
else()
    target_compile_options(test_safety_fsm PRIVATE -O2 -Wall -Wextra -Werror)
endif()

if(UNIX OR MINGW)
    target_link_libraries(test_safety_fsm PRIVATE m)
endif()

add_test(NAME SafetyFSMUnitTests COMMAND test_safety_fsm)
