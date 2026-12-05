cmake_minimum_required(VERSION 3.26.0)
project(XpbdSoftBodySmoke)

add_executable(${PROJECT_NAME}
    main.cpp
    ${CMAKE_SOURCE_DIR}/test-app/src/XpbdSoftBodyApi.cpp
)
target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/src/include
    ${CMAKE_SOURCE_DIR}/test-app/src
)
target_link_libraries(${PROJECT_NAME} PRIVATE spdlog::spdlog soft_body_xpbd_params)
target_compile_definitions(${PROJECT_NAME} PRIVATE
    XPBD_ADAPTER_SOURCE_DLL="$<TARGET_FILE:soft_body_xpbd_adapter>"
)

add_dependencies(${PROJECT_NAME} soft_body_xpbd_adapter)

add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E rm -f
        "$<TARGET_FILE_DIR:${PROJECT_NAME}>/soft_body_xpbd_adapter.dll"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "$<TARGET_FILE:soft_body_xpbd_adapter>"
        "$<TARGET_FILE_DIR:${PROJECT_NAME}>"
    COMMENT "Copying XPBD runtime DLL"
)
