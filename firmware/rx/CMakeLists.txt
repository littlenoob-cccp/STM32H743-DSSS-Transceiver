cmake_minimum_required(VERSION 3.22)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
project(H743_AD9226_RX C ASM)

add_executable(${PROJECT_NAME}
    startup_stm32h743xx.s
    Core/Src/main.c Core/Src/system_stm32h7xx.c
    Core/Src/syscalls.c Core/Src/sysmem.c
    Core/Src/rx_adc.c Core/Src/rx_dsp.c Core/Src/rx_tracking.c Core/Src/rx_predictor.c Core/Src/rx_ramp.c
    Core/Src/rx_outputs.c Core/Src/rx_pn_filter.c Core/Src/rx_pn_clock.c Core/Src/ad9834.c Core/Src/rx_app.c Core/Src/tjc_lock.c
)
set(HAL ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32H7xx_HAL_Driver)
set(HAL_SOURCES
    stm32h7xx_hal.c stm32h7xx_hal_cortex.c
    stm32h7xx_hal_rcc.c stm32h7xx_hal_rcc_ex.c
    stm32h7xx_hal_pwr.c stm32h7xx_hal_pwr_ex.c
    stm32h7xx_hal_flash.c stm32h7xx_hal_flash_ex.c
    stm32h7xx_hal_gpio.c stm32h7xx_hal_dma.c stm32h7xx_hal_dma_ex.c
    stm32h7xx_hal_tim.c stm32h7xx_hal_tim_ex.c stm32h7xx_hal_dcmi.c
    stm32h7xx_hal_uart.c stm32h7xx_hal_uart_ex.c
)
list(TRANSFORM HAL_SOURCES PREPEND "${HAL}/Src/")
target_sources(${PROJECT_NAME} PRIVATE ${HAL_SOURCES})
target_include_directories(${PROJECT_NAME} PRIVATE
    Core/Inc ${HAL}/Inc ${HAL}/Inc/Legacy
    Drivers/CMSIS/Include Drivers/CMSIS/Device/ST/STM32H7xx/Include)
target_compile_definitions(${PROJECT_NAME} PRIVATE STM32H743xx USE_HAL_DRIVER)
# Optimize even the debug build: acquisition/tracking must run on the target,
# not just pass host tests. Leave symbols enabled for SWD diagnostics.
target_compile_options(${PROJECT_NAME} PRIVATE $<$<COMPILE_LANGUAGE:C>:-O3;-fno-math-errno;-Wall;-Wextra>)
target_link_libraries(${PROJECT_NAME} PRIVATE m)
add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${PROJECT_NAME}> ${PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${PROJECT_NAME}> ${PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${PROJECT_NAME}>
    VERBATIM)
