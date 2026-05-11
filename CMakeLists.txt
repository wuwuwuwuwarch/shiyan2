cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Core project settings
project(shiyan2 C ASM)

# Include toolchain file
include("cmake/gcc-arm-none-eabi.cmake")

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

message("Build type: " ${CMAKE_BUILD_TYPE})

# Create an executable object type
add_executable(${PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${PROJECT_NAME} PRIVATE
    Core/Src/button_handler.c
    Core/Src/hm10_ble.c
    Core/Src/oled_display.c
    Core/Src/positioning.c
    # 新增传感器文件
    Core/Src/qmc5883l.c
    Core/Src/mpu9250.c
    Core/Src/gyro_only_heading.c
)

# Add include paths
target_include_directories(${PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc
)

# Add project symbols (macros)
target_compile_definitions(${PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Add linked libraries
target_link_libraries(${PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# Generate a HEX file from the ELF executable and ensure it is built as part of every build
set(HEX_FILE "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.hex")

# 主要的hex文件生成目标 - 使用ALWAYS选项确保每次构建都运行
add_custom_target(${PROJECT_NAME}_hex ALL
    COMMAND "${CMAKE_COMMAND}" -E echo "=== Generating HEX file ==="
    COMMAND "${CMAKE_COMMAND}" -E remove -f "${HEX_FILE}"
    COMMAND "${CMAKE_OBJCOPY}" -O ihex "$<TARGET_FILE:${PROJECT_NAME}>" "${HEX_FILE}"
    COMMAND "${CMAKE_COMMAND}" -E echo "HEX file generated: ${HEX_FILE}"
    COMMENT "Generating HEX file (always fresh)"
    VERBATIM
)

# 添加POST_BUILD事件作为额外保障
add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E echo "Post-build: Ensuring hex file is generated..."
    COMMAND "${CMAKE_OBJCOPY}" -O ihex "$<TARGET_FILE:${PROJECT_NAME}>" "${HEX_FILE}"
    COMMENT "Post-build HEX generation"
    VERBATIM
)

# 添加一个hex文件的依赖，确保${PROJECT_NAME}_hex在主目标之后运行
add_dependencies(${PROJECT_NAME}_hex ${PROJECT_NAME})
