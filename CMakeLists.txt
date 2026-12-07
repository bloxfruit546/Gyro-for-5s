cmake_minimum_required(VERSION 3.16)
project(HorizonCam5sCore LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(hc_core STATIC
    CoreStabilizer/src/LieSO3.cpp
    CoreStabilizer/src/SensorCalibration.cpp
    CoreStabilizer/src/VQFEstimator.cpp
    CoreStabilizer/src/LookaheadTrajectorySolver.cpp
    CoreStabilizer/src/WarpMeshGenerator.cpp
    CoreStabilizer/src/SidecarStream.cpp
    CoreStabilizer/src/BenchmarkMetrics.cpp
    CoreStabilizer/src/OpticalAutoSync.cpp
    CoreStabilizer/src/VirtualGyroEngine.cpp
    CoreStabilizer/src/CalibrationRefiner.cpp
    CoreStabilizer/src/ConstrainedPathOptimizer.cpp
    CoreStabilizer/src/TranslationalStabilizer2D.cpp
    CoreStabilizer/src/FrameWarpCalculator.cpp
)

target_include_directories(hc_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/CoreStabilizer/include
)

if(MSVC)
    target_compile_options(hc_core PRIVATE /W4)
else()
    target_compile_options(hc_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(hc_test_lie_vqf CoreStabilizer/tests/test_lie_vqf.cpp)
target_link_libraries(hc_test_lie_vqf PRIVATE hc_core)

add_executable(hc_test_lookahead CoreStabilizer/tests/test_lookahead_and_horizon360.cpp)
target_link_libraries(hc_test_lookahead PRIVATE hc_core)

add_executable(hc_test_mesh CoreStabilizer/tests/test_mesh_and_opengate.cpp)
target_link_libraries(hc_test_mesh PRIVATE hc_core)

add_executable(hc_test_sidecar CoreStabilizer/tests/test_sidecar_and_metrics.cpp)
target_link_libraries(hc_test_sidecar PRIVATE hc_core)

add_executable(hc_test_autosync CoreStabilizer/tests/test_optical_autosync.cpp)
target_link_libraries(hc_test_autosync PRIVATE hc_core)

add_executable(hc_test_l1_optimizer CoreStabilizer/tests/test_l1_optimizer.cpp)
target_link_libraries(hc_test_l1_optimizer PRIVATE hc_core)

add_executable(hc_test_calib_refiner_and_2d CoreStabilizer/tests/test_calib_refiner_and_2d.cpp)
target_link_libraries(hc_test_calib_refiner_and_2d PRIVATE hc_core)

add_executable(hc_test_photo_horizon CoreStabilizer/tests/test_photo_horizon.cpp)
target_link_libraries(hc_test_photo_horizon PRIVATE hc_core)

add_executable(hc_benchmark_cli CoreStabilizer/tools/hc_benchmark_cli.cpp)
target_link_libraries(hc_benchmark_cli PRIVATE hc_core)

if(NOT MSVC)
    target_compile_options(hc_benchmark_cli PRIVATE -Wall -Wextra -Wpedantic)
    foreach(t
        hc_test_lie_vqf
        hc_test_lookahead
        hc_test_mesh
        hc_test_sidecar
        hc_test_autosync
        hc_test_l1_optimizer
        hc_test_calib_refiner_and_2d
        hc_test_photo_horizon
    )
        target_compile_options(${t} PRIVATE -Wall -Wextra -Wpedantic -UNDEBUG)
    endforeach()
endif()

enable_testing()
add_test(NAME hc_test_lie_vqf COMMAND hc_test_lie_vqf)
add_test(NAME hc_test_lookahead COMMAND hc_test_lookahead)
add_test(NAME hc_test_mesh COMMAND hc_test_mesh)
add_test(NAME hc_test_sidecar COMMAND hc_test_sidecar)
add_test(NAME hc_test_autosync COMMAND hc_test_autosync)
add_test(NAME hc_test_l1_optimizer COMMAND hc_test_l1_optimizer)
add_test(NAME hc_test_calib_refiner_and_2d COMMAND hc_test_calib_refiner_and_2d)
add_test(NAME hc_test_photo_horizon COMMAND hc_test_photo_horizon)
