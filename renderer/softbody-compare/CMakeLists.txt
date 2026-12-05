cmake_minimum_required(VERSION 3.26.0)
project(SoftBodyCompare)

# Headless runner: simulates the Bullet Soft Cube and XPBD Soft Body scene
# setups from the same start state and writes per-frame metric CSVs.
add_executable(${PROJECT_NAME}
    main.cpp
    ${CMAKE_SOURCE_DIR}/test-app/src/XpbdSoftBodyApi.cpp
)
target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_20)
target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/test-app/src
)
target_link_libraries(${PROJECT_NAME} PRIVATE
    BulletSoftBodyAdapter
    soft_body_xpbd_params
    spdlog::spdlog
)
target_compile_definitions(${PROJECT_NAME} PRIVATE
    XPBD_ADAPTER_SOURCE_DLL="$<TARGET_FILE:soft_body_xpbd_adapter>"
)
add_dependencies(${PROJECT_NAME} soft_body_xpbd_adapter)
