cmake_minimum_required(VERSION 3.16)
project(uav_mission_planner VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(UAV_BUILD_CLI "Build the uav-plan command line tool" ON)
option(UAV_BUILD_TESTS "Build the C++ unit tests" ON)
option(UAV_BUILD_PYTHON "Build the Python extension module" OFF)
option(UAV_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
option(UAV_SANITIZE "Enable AddressSanitizer and UBSan" OFF)

if(UAV_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined)
  add_link_options(-fsanitize=address,undefined)
endif()

function(uav_set_warnings target)
  if(MSVC)
    target_compile_options(${target} PRIVATE /W4)
    if(UAV_WARNINGS_AS_ERRORS)
      target_compile_options(${target} PRIVATE /WX)
    endif()
  else()
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)
    if(UAV_WARNINGS_AS_ERRORS)
      target_compile_options(${target} PRIVATE -Werror)
    endif()
  endif()
endfunction()

add_library(uavcore STATIC
  src/geo.cpp
  src/json.cpp
  src/terrain.cpp
  src/zones.cpp
  src/planner.cpp
  src/profile.cpp
  src/mission.cpp
  src/survey.cpp
  src/energy.cpp
  src/export.cpp
  src/render.cpp
  src/benchmark.cpp)
target_include_directories(uavcore PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_definitions(uavcore PUBLIC UAV_VERSION="${PROJECT_VERSION}")
set_target_properties(uavcore PROPERTIES POSITION_INDEPENDENT_CODE ON)
uav_set_warnings(uavcore)

if(UAV_BUILD_CLI)
  add_executable(uav-plan cli/main.cpp)
  target_link_libraries(uav-plan PRIVATE uavcore)
  uav_set_warnings(uav-plan)
  if(NOT SKBUILD)
    install(TARGETS uav-plan RUNTIME DESTINATION bin)
  endif()
endif()

if(UAV_BUILD_TESTS)
  enable_testing()
  foreach(name geo json terrain zones planners profile mission survey energy export benchmark)
    add_executable(test_${name} tests/test_${name}.cpp)
    target_link_libraries(test_${name} PRIVATE uavcore)
    uav_set_warnings(test_${name})
    add_test(NAME ${name} COMMAND test_${name})
  endforeach()
  if(UAV_BUILD_CLI)
    add_test(NAME cli_help COMMAND uav-plan --help)
    add_test(NAME cli_plan COMMAND uav-plan plan --synthetic 6 --seed 3 --planner thetastar --smooth)
    set(survey_args survey --synthetic 6 --seed 3 --polygon-xy 300,300,1300,300,1300,900,300,900 --spacing 200)
    add_test(NAME cli_survey COMMAND uav-plan ${survey_args} --heading 90 --ascii --out-wpl survey.waypoints
             --out-plan survey.plan --out-geojson survey.geojson --out-kml survey.kml --out-items survey.json)
    add_test(NAME cli_survey_conflict COMMAND uav-plan ${survey_args} --circle-xy 500,900,20)
    set_tests_properties(cli_survey_conflict PROPERTIES PASS_REGULAR_EXPRESSION "1 of 9 legs touch a no-fly zone")
    add_test(NAME cli_survey_conflict_fails COMMAND uav-plan ${survey_args} --circle-xy 500,900,20)
    set_tests_properties(cli_survey_conflict_fails PROPERTIES WILL_FAIL TRUE)
    add_test(NAME cli_survey_unknown_option COMMAND uav-plan ${survey_args} --circel-xy 500,900,20)
    set_tests_properties(cli_survey_unknown_option PROPERTIES PASS_REGULAR_EXPRESSION "unknown option --circel-xy")
    file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/area.geojson
      "{\"type\": \"Polygon\", \"coordinates\": [[[8.004, 47.004], [8.012, 47.004], [8.012, 47.010], [8.004, 47.004]]]}")
    add_test(NAME cli_survey_area COMMAND uav-plan survey --synthetic 6 --spacing 100
             --area ${CMAKE_CURRENT_BINARY_DIR}/area.geojson)
    file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/holes.geojson
      "{\"type\": \"Polygon\", \"coordinates\": [[[8.004, 47.004], [8.012, 47.004], [8.012, 47.010], [8.004, 47.004]], [[8.010, 47.005], [8.011, 47.005], [8.011, 47.006], [8.010, 47.005]]]}")
    add_test(NAME cli_survey_holes COMMAND uav-plan survey --synthetic 6 --spacing 100
             --area ${CMAKE_CURRENT_BINARY_DIR}/holes.geojson)
    set_tests_properties(cli_survey_holes PROPERTIES PASS_REGULAR_EXPRESSION "must not have holes")
    set(rtl_args plan --synthetic 6 --seed 3 --start-xy 300,960 --goal-xy 1600,960 --takeoff --end rtl)
    add_test(NAME cli_rtl COMMAND uav-plan ${rtl_args} --out-plan rtl.plan --out-wpl rtl.waypoints)
    set_tests_properties(cli_rtl PROPERTIES PASS_REGULAR_EXPRESSION "return altitude to at least [0-9]+ m above home")
    add_test(NAME cli_rtl_blocked COMMAND uav-plan ${rtl_args} --circle-xy 960,960,200)
    set_tests_properties(cli_rtl_blocked PROPERTIES PASS_REGULAR_EXPRESSION "back to launch touches a no-fly zone")
    add_test(NAME cli_rtl_blocked_fails COMMAND uav-plan ${rtl_args} --circle-xy 960,960,200)
    set_tests_properties(cli_rtl_blocked_fails PROPERTIES WILL_FAIL TRUE)
    add_test(NAME cli_survey_land COMMAND uav-plan ${survey_args} --takeoff --end land)
    add_test(NAME cli_plan_energy COMMAND uav-plan plan --synthetic 6 --seed 3 --airspeed 12 --power 400
             --wind 3,270 --battery-wh 200 --climb-rate 3 --descent-rate 2 --reserve 20)
    set_tests_properties(cli_plan_energy PROPERTIES PASS_REGULAR_EXPRESSION "energy:")
    add_test(NAME cli_energy_needs_airspeed COMMAND uav-plan plan --synthetic 5 --power 400)
    set_tests_properties(cli_energy_needs_airspeed PROPERTIES PASS_REGULAR_EXPRESSION "--power needs --airspeed")
    add_test(NAME cli_energy_needs_airspeed_fails COMMAND uav-plan plan --synthetic 5 --power 400)
    set_tests_properties(cli_energy_needs_airspeed_fails PROPERTIES WILL_FAIL TRUE)
    add_test(NAME cli_battery_needs_power COMMAND uav-plan plan --synthetic 5 --airspeed 12 --battery-wh 100)
    set_tests_properties(cli_battery_needs_power PROPERTIES PASS_REGULAR_EXPRESSION "--battery-wh needs --power")
    add_test(NAME cli_energy_unflyable COMMAND uav-plan plan --synthetic 6 --seed 3 --airspeed 8 --power 400
             --wind 20,0)
    set_tests_properties(cli_energy_unflyable PROPERTIES PASS_REGULAR_EXPRESSION "not flyable")
    add_test(NAME cli_energy_unflyable_fails COMMAND uav-plan plan --synthetic 6 --seed 3 --airspeed 8 --power 400
             --wind 20,0 --out-wpl unflyable.waypoints)
    set_tests_properties(cli_energy_unflyable_fails PROPERTIES WILL_FAIL TRUE)
    add_test(NAME cli_bad_end COMMAND uav-plan ${survey_args} --end hover)
    set_tests_properties(cli_bad_end PROPERTIES PASS_REGULAR_EXPRESSION "unknown mission end 'hover'")
    foreach(option margin max-alt)
      add_test(NAME cli_plan_nan_${option} COMMAND uav-plan plan --synthetic 5 --circle-xy 480,480,120 --${option} nan)
    endforeach()
    set_tests_properties(cli_plan_nan_margin PROPERTIES PASS_REGULAR_EXPRESSION "error: planner: zone margin")
    set_tests_properties(cli_plan_nan_max-alt PROPERTIES PASS_REGULAR_EXPRESSION "error: profile: altitude ceiling")
    # Every subcommand takes all of its own options and rejects any other one.
    add_test(NAME cli_gen COMMAND uav-plan gen --synthetic 6 --seed 3 --cell 30 --max-height 1200 --roughness 0.5
             --out N47E008.hgt)
    set_tests_properties(cli_gen PROPERTIES FIXTURES_SETUP tile)
    add_test(NAME cli_gen_from_tile COMMAND uav-plan gen --hgt N47E008.hgt --crop 0,0,33,33 --downsample 2
             --out N48E008.hgt)
    add_test(NAME cli_info COMMAND uav-plan info --hgt N47E008.hgt)
    add_test(NAME cli_plan_all_options COMMAND uav-plan plan --hgt N47E008.hgt --crop 0,0,33,33 --downsample 1
             --synthetic 6 --seed 3 --cell 30 --max-height 1200 --roughness 0.5
             --start 47.1,8.1 --goal 47.4,8.4 --start-xy 100,100 --goal-xy 900,900
             --zones ${CMAKE_CURRENT_BINARY_DIR}/area.geojson --circle 47.25,8.25,500 --circle-xy 20000,1000,100
             --planner astar --margin 10 --agl 60 --max-climb 0.4 --max-descent 0.4 --climb-weight 1
             --terrain-weight 0.2 --max-alt 9000 --rrt-iterations 500 --rrt-step 100 --rrt-seed 2 --smooth
             --takeoff --end land --ascii --ascii-width 40 --out-wpl all.waypoints --out-plan all.plan --out-geojson all.geojson
             --out-kml all.kml --out-items all.json --airspeed 15 --wind 2,180 --climb-rate 3 --descent-rate 2
             --power 350 --climb-power 450 --descent-power 300 --battery-wh 500 --reserve 20)
    add_test(NAME cli_bench_all_options COMMAND uav-plan benchmark --maps 1 --size 5 --seed 1 --rrt-iterations 300
             --agl 40 --csv)
    add_test(NAME cli_plan_unknown_option COMMAND uav-plan plan --synthetic 5 --circel-xy 500,500,50)
    add_test(NAME cli_gen_unknown_option COMMAND uav-plan gen --synthetic 5 --out N49E008.hgt --circel-xy 500,500,50)
    add_test(NAME cli_info_unknown_option COMMAND uav-plan info --hgt N47E008.hgt --circel-xy 500,500,50)
    add_test(NAME cli_bench_unknown_option COMMAND uav-plan benchmark --maps 1 --size 5 --rrt-iterations 300
             --circel-xy 500,500,50)
    set_tests_properties(cli_plan_unknown_option cli_gen_unknown_option cli_info_unknown_option
      cli_bench_unknown_option PROPERTIES PASS_REGULAR_EXPRESSION "unknown option --circel-xy")
    set_tests_properties(cli_gen_from_tile cli_info cli_plan_all_options cli_info_unknown_option
      PROPERTIES FIXTURES_REQUIRED tile)
    add_test(NAME cli_plan_unknown_option_fails COMMAND uav-plan plan --synthetic 5 --circel-xy 500,500,50)
    set_tests_properties(cli_plan_unknown_option_fails PROPERTIES WILL_FAIL TRUE)
    add_test(NAME cli_bench COMMAND uav-plan benchmark --maps 2 --size 5 --seed 1 --rrt-iterations 800)
  endif()
endif()

if(UAV_BUILD_PYTHON)
  include(FetchContent)
  FetchContent_Declare(pybind11
    GIT_REPOSITORY https://github.com/pybind/pybind11.git
    GIT_TAG v2.13.6
    GIT_SHALLOW TRUE)
  FetchContent_MakeAvailable(pybind11)
  pybind11_add_module(_core python/bindings.cpp)
  target_link_libraries(_core PRIVATE uavcore)
  install(TARGETS _core LIBRARY DESTINATION uav_planner)
endif()
