cmake_minimum_required(VERSION 3.16)
project(foc_motor_control C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(FOC_BUILD_SIM   "Build the motor simulator"            ON)
option(FOC_BUILD_TESTS "Build unit and closed-loop tests"     ON)
option(FOC_WERROR      "Treat warnings as errors"             OFF)
option(FOC_SANITIZE    "Build with address/undefined sanitizers" OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release)
endif()

set(FOC_WARNINGS -Wall -Wextra -Wshadow -Wdouble-promotion -Wmissing-prototypes -Wstrict-prototypes)
if(FOC_WERROR)
    list(APPEND FOC_WARNINGS -Werror)
endif()

if(FOC_SANITIZE)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address,undefined)
endif()

# ---- control core: portable, no hardware access, no malloc ----------------
add_library(foc_core STATIC
    firmware/core/src/foc_pi.c
    firmware/core/src/foc_svpwm.c
    firmware/core/src/foc_controller.c
    firmware/core/src/foc_calib.c
    firmware/core/src/foc_tuning.c
)
target_include_directories(foc_core PUBLIC firmware/core/include firmware/hal)
target_compile_options(foc_core PRIVATE ${FOC_WARNINGS})
if(NOT CMAKE_CROSSCOMPILING)
    target_link_libraries(foc_core PUBLIC m)
endif()

# ---- simulator ---------------------------------------------------------------
if(FOC_BUILD_SIM)
    add_library(foc_sim STATIC
        sim/src/plant.c
        sim/src/profiles.c
        sim/src/scenario.c
        sim/src/metrics.c
    )
    target_include_directories(foc_sim PUBLIC sim/include)
    target_link_libraries(foc_sim PUBLIC foc_core)
    target_compile_options(foc_sim PRIVATE ${FOC_WARNINGS})

    add_executable(focsim sim/app/focsim.c)
    target_link_libraries(focsim PRIVATE foc_sim)
    target_compile_options(focsim PRIVATE ${FOC_WARNINGS})
endif()

# ---- tests -------------------------------------------------------------------
if(FOC_BUILD_TESTS AND FOC_BUILD_SIM)
    enable_testing()
    foreach(t test_math test_pi test_svpwm test_controller test_calibration test_closed_loop)
        add_executable(${t} tests/${t}.c)
        target_link_libraries(${t} PRIVATE foc_sim)
        target_include_directories(${t} PRIVATE tests)
        target_compile_options(${t} PRIVATE ${FOC_WARNINGS})
        add_test(NAME ${t} COMMAND ${t})
    endforeach()
endif()
