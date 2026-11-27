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

# Set the project name
set(CMAKE_PROJECT_NAME H743_AD9959_TX)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Src/tx_app.c
    Core/Src/tx_waveform.c
    Core/Src/ad9959_vendor.c

)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# Independent lab diagnostic image; default TX build is unchanged.
option(TX_USB_DIAG "USB register readback diagnostics" OFF)
option(TX_DIAG_ORIGINAL_DEMO "Use the old four-channel demo for diagnostic comparison" ON)
if(TX_USB_DIAG)
    target_compile_definitions(stm32cubemx INTERFACE TX_USB_DIAG=1 HAL_PCD_MODULE_ENABLED USE_USB_FS)
    if(NOT TX_DIAG_ORIGINAL_DEMO)
        target_compile_definitions(stm32cubemx INTERFACE TX_DIAG_TX_APP=1)
    endif()
    target_sources(STM32_Drivers PRIVATE
        Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pcd.c
        Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pcd_ex.c
        Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_ll_usb.c)
    target_include_directories(H743_AD9959_TX PRIVATE
        Diagnostics Diagnostics/USB Diagnostics/USB/Core/Inc Diagnostics/USB/CDC/Inc)
    target_sources(H743_AD9959_TX PRIVATE
        Diagnostics/dds_diag.c Diagnostics/USB/usbd_conf.c Diagnostics/USB/usbd_desc.c
        Diagnostics/USB/Core/Src/usbd_core.c Diagnostics/USB/Core/Src/usbd_ctlreq.c
        Diagnostics/USB/Core/Src/usbd_ioreq.c Diagnostics/USB/CDC/Src/usbd_cdc.c)
endif()
# Generate flashable images alongside the ELF after every successful link.
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex
            $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary
            $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    BYPRODUCTS
            ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex
            ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    COMMENT "Generating HEX and BIN images"
    VERBATIM
)
