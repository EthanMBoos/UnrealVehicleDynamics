cmake_minimum_required(VERSION 3.28)
project(UnrealVehicleDynamics LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)
FetchContent_Declare(
  eigen
  URL https://gitlab.com/libeigen/eigen/-/archive/3.4.1/eigen-3.4.1.tar.gz
  URL_HASH SHA256=b93c667d1b69265cdb4d9f30ec21f8facbbe8b307cf34c0b9942834c6d4fdbe2
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_Declare(
  nlohmann_json
  URL https://github.com/nlohmann/json/releases/download/v3.12.0/json.tar.xz
  URL_HASH SHA256=42f6e95cad6ec532fd372391373363b62a14af6d771056dbfc86160e6dfff7aa
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_MakeAvailable(eigen nlohmann_json)

# UnrealBuildTool cannot consume CMake dependencies directly. Stage Eigen in
# the plugin so both builds compile the same shared model sources.
set(UVD_UNREAL_EIGEN_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/unreal/Plugins/UnrealVehicleDynamics/ThirdParty/Eigen")
add_custom_target(stage_unreal ALL
  COMMAND ${CMAKE_COMMAND} -E make_directory "${UVD_UNREAL_EIGEN_DIR}"
  COMMAND ${CMAKE_COMMAND} -E copy_directory
    "${eigen_SOURCE_DIR}/Eigen" "${UVD_UNREAL_EIGEN_DIR}/Eigen")

add_library(uvd_core STATIC
  core/src/aerosonde_integrator.cpp
  core/src/fixed_wing.cpp
  core/src/fossen_otter.cpp
  core/src/geodesy.cpp
  core/src/marine_integrator.cpp
  core/src/rigid_body.cpp
  core/src/waves.cpp)
target_include_directories(uvd_core PUBLIC core/include)
target_link_libraries(uvd_core PUBLIC Eigen3::Eigen)

add_executable(uvd
  cli/aerosonde_analysis.cpp
  cli/aerosonde_simulation.cpp
  cli/config.cpp
  cli/main.cpp
  cli/otter_simulation.cpp)
target_link_libraries(uvd PRIVATE uvd_core nlohmann_json::nlohmann_json)

if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
  target_compile_options(uvd_core PRIVATE -Wall -Wextra -Wpedantic
    -Wno-deprecated-declarations)
  target_compile_options(uvd PRIVATE -Wall -Wextra -Wpedantic
    -Wno-deprecated-declarations)
endif()

include(CTest)
if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_executable(fossen_otter_test tests/fossen_otter_test.cpp)
  target_link_libraries(fossen_otter_test PRIVATE uvd_core)
  if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
    target_compile_options(fossen_otter_test PRIVATE -Wall -Wextra -Wpedantic
      -Wno-deprecated-declarations)
  endif()
  add_test(NAME fossen_otter COMMAND fossen_otter_test)
  add_executable(waves_test tests/waves_test.cpp)
  target_link_libraries(waves_test PRIVATE uvd_core)
  add_test(NAME waves COMMAND waves_test)
  # Offline timestep experiment; uses the production model and RK4 unchanged.
  add_executable(otter_wave_convergence
    validation/otter_wave_convergence.cpp cli/config.cpp)
  target_include_directories(otter_wave_convergence PRIVATE cli)
  target_link_libraries(otter_wave_convergence PRIVATE
    uvd_core nlohmann_json::nlohmann_json)
  add_test(NAME dual_contract
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/dual_contract_test.py)
  add_test(NAME validation_process
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/validation_process_test.py)
  set_tests_properties(validation_process PROPERTIES TIMEOUT 60)
endif()
