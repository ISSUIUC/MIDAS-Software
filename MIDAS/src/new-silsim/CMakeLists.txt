cmake_minimum_required(VERSION 3.16)

project(new-silsim LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Required for POSIX threading
find_package(Threads REQUIRED)

# Download FreeRTOS automatically
include(FetchContent)

FetchContent_Declare(
    freertos_kernel
    GIT_REPOSITORY https://github.com/FreeRTOS/FreeRTOS-Kernel.git
    GIT_TAG V11.1.0
)

# Select Linux POSIX port and heap implementation
set(FREERTOS_PORT GCC_POSIX CACHE STRING "" FORCE)
set(FREERTOS_HEAP 4 CACHE STRING "" FORCE)

# FreeRTOS configuration
add_library(freertos_config INTERFACE)

target_include_directories(freertos_config SYSTEM
    INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/freertos_config
)

# Download and configure FreeRTOS
FetchContent_MakeAvailable(freertos_kernel)

# Your executable
add_executable(${PROJECT_NAME}
    main.cpp
    simulated_sensors.cpp
    sensors/IMU.cpp
)

# Link dependencies
target_link_libraries(${PROJECT_NAME} PRIVATE
    freertos_kernel
    Threads::Threads
)



# cmake_minimum_required(VERSION 4.2)
# project(new-silsim)
# set(CMAKE_CXX_STANDARD 20)

# find_package(FreeRTOS)

# add_executable(${PROJECT_NAME} 
#     main.cpp
#     simulated_sensors.cpp
#     sensors/IMU.cpp
# )

# target_link_libraries(${PROJECT_NAME} FreeRTOS::FreeRTOS)
# include(FetchContent)

# FetchContent_Declare(
#     freertos_kernel
#     GIT_REPOSITORY https://github.com/FreeRTOS/FreeRTOS-Kernel.git
#     GIT_TAG V11.1.0
# )

# set(FREERTOS_PORT GCC_POSIX CACHE STRING "" FORCE)
# set(FREERTOS_HEAP 4 CACHE STRING "" FORCE)

# add_library(freertos_config INTERFACE)

# target_include_directories(freertos_config SYSTEM
#     INTERFACE
#     ${CMAKE_CURRENT_SOURCE_DIR}/freertos_config
# )

# FetchContent_MakeAvailable(freertos_kernel)

# target_link_libraries(new-silsim PRIVATE
#     freertos_kernel
#     Threads::Threads
# )