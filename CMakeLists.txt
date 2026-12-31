cmake_minimum_required(VERSION 3.24)
project(starsense_autoguider_alpaca VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()
# Static runtime on Windows, so the programs run without installing anything else.
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

include(FetchContent)
set(USE_TLS OFF CACHE BOOL "" FORCE)
set(USE_ZLIB OFF CACHE BOOL "" FORCE)
set(JSON_BuildTests OFF CACHE INTERNAL "")
FetchContent_Declare(ixwebsocket GIT_REPOSITORY https://github.com/machinezone/IXWebSocket GIT_TAG v13.0.0 GIT_SHALLOW TRUE)
FetchContent_Declare(json GIT_REPOSITORY https://github.com/nlohmann/json GIT_TAG v3.12.0 GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(ixwebsocket json)
find_package(Threads REQUIRED)

if(MSVC)
  add_compile_options(/W4 /permissive- /utf-8)
  add_compile_definitions(_CRT_SECURE_NO_WARNINGS _WINSOCK_DEPRECATED_NO_WARNINGS) # getenv, inet_addr
else()
  add_compile_options(-Wall -Wextra)
endif()

add_library(ssag STATIC src/ssag/mqtt.cpp src/ssag/fits.cpp src/ssag/client.cpp)
target_include_directories(ssag PUBLIC src)
target_link_libraries(ssag PUBLIC ixwebsocket nlohmann_json::nlohmann_json Threads::Threads)

add_library(celestron STATIC src/celestron/serial.cpp src/celestron/packet.cpp src/celestron/sky.cpp
  src/celestron/hand_control.cpp src/celestron/motors.cpp src/celestron/alignment.cpp src/sim/focus_motor.cpp src/sim/mount.cpp)
target_include_directories(celestron PUBLIC src)
target_link_libraries(celestron PUBLIC Threads::Threads)
if(WIN32)
  target_link_libraries(celestron PUBLIC setupapi)
endif()

add_library(ssag_sim STATIC src/sim/simulator.cpp)
target_link_libraries(ssag_sim PUBLIC ssag)

add_library(ssag_alpaca STATIC src/alpaca/image.cpp src/alpaca/camera.cpp src/alpaca/camera_api.cpp
  src/alpaca/focuser.cpp src/alpaca/focuser_api.cpp src/alpaca/telescope.cpp src/alpaca/telescope_api.cpp src/alpaca/page.cpp src/alpaca/server.cpp src/alpaca/discovery.cpp)
target_link_libraries(ssag_alpaca PUBLIC ssag celestron)
target_compile_definitions(ssag_alpaca PRIVATE SSAG_ALPACA_VERSION="${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}")

add_executable(celestron-alpaca apps/celestron_alpaca.cpp)
target_link_libraries(celestron-alpaca PRIVATE ssag_alpaca)
if(WIN32)
  # The same program without a window, for starting with Windows: see tools/autostart.ps1.
  add_executable(celestron-alpaca-background apps/celestron_alpaca.cpp)
  target_link_libraries(celestron-alpaca-background PRIVATE ssag_alpaca)
  if(MSVC)
    target_link_options(celestron-alpaca-background PRIVATE /SUBSYSTEM:WINDOWS /ENTRY:mainCRTStartup)
  else()
    target_link_options(celestron-alpaca-background PRIVATE -mwindows)
  endif()
endif()
add_executable(ssag-capture apps/ssag_capture.cpp)
target_link_libraries(ssag-capture PRIVATE ssag)
add_executable(celestron-probe apps/celestron_probe.cpp)
target_link_libraries(celestron-probe PRIVATE ssag_alpaca)
add_executable(ssag-simulator apps/ssag_simulator.cpp)
target_link_libraries(ssag-simulator PRIVATE ssag_sim)

include(CTest)
if(BUILD_TESTING)
  FetchContent_Declare(doctest GIT_REPOSITORY https://github.com/doctest/doctest GIT_TAG v2.5.3 GIT_SHALLOW TRUE)
  set(DOCTEST_WITH_TESTS OFF CACHE INTERNAL "")
  FetchContent_MakeAvailable(doctest)
  add_executable(ssag-tests tests/main.cpp tests/test_mqtt.cpp tests/test_fits.cpp tests/test_client.cpp tests/test_alpaca.cpp tests/test_focuser.cpp tests/test_mount.cpp tests/test_telescope.cpp)
  target_link_libraries(ssag-tests PRIVATE ssag_sim ssag_alpaca doctest::doctest)
  target_compile_definitions(ssag-tests PRIVATE SAMPLE_FITS="${CMAKE_SOURCE_DIR}/samples/flat-20ms-gain0.fits")
  # One CTest entry per suite, so "ctest -j" runs them side by side.
  foreach(suite mqtt fits client-basic client-connect client-gain client-settings client-timing client-faults
                alpaca-image alpaca-api alpaca-exposure alpaca-link
                focuser-packets focuser-moves focuser-faults focuser-api
                mount-sky mount-motors mount-cable mount-alignment
                telescope-align telescope-pictures telescope-sync telescope-restart telescope-goto telescope-brakes telescope-tracking telescope-moves telescope-limits telescope-faults telescope-api)
    add_test(NAME ${suite} COMMAND ssag-tests --test-suite=${suite} --no-skipped-summary)
    set_tests_properties(${suite} PROPERTIES TIMEOUT 60
      FAIL_REGULAR_EXPRESSION "test cases: +0 ") # a misspelled suite runs nothing and would pass
  endforeach()
endif()
