# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial

# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2 CACHE STRING "Board type")

option(DSPMAX_ENABLE_PERF_DIAG "Enable detailed RT-01 real-time cycle profiling" ON)

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(DSP_max C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Optional lab builds only. Keep the normal VS Code Release at 381 MHz.
set(DSPMAX_CLOCK_MHZ "381" CACHE STRING "System clock profile in MHz")
set_property(CACHE DSPMAX_CLOCK_MHZ PROPERTY STRINGS 381 404 408 424 432)
if(DSPMAX_CLOCK_MHZ STREQUAL "381")
    set(DSPMAX_QMI_DIV 5)
elseif(DSPMAX_CLOCK_MHZ MATCHES "^(404|408|424|432)$")
    set(DSPMAX_QMI_DIV 6)
else()
    message(FATAL_ERROR "Unsupported DSPMax clock profile")
endif()

# Separate generated headers allow Ninja to build both variants concurrently.
function(dspmax_firmware display)
    set(target DSP_max_${display})
    set(pio_dir ${CMAKE_CURRENT_BINARY_DIR}/generated/${display})
    file(MAKE_DIRECTORY ${pio_dir})
    add_executable(${target}
            DSP_max.c
            src/audio_dma.c
            src/audio_engine.c
            src/tcxo_ctrl.c
            src/soft_vcxo.c
            src/fir_filter.c
            src/siggen.c
            src/oled.c
            src/rotary_encoder.c
            src/volume_pot.c
            src/uart_parser.c
            src/ui_menu.c
            src/event_log.c
            src/config_store.c
            src/perf_diag.c
    )

    if(display STREQUAL "SSD1322")
        target_sources(${target} PRIVATE src/ssd1322.c)
        target_compile_definitions(${target} PRIVATE DSPMAX_SSD1322=1)
        pico_generate_pio_header(${target} ${CMAKE_CURRENT_LIST_DIR}/pio/oled_spi.pio OUTPUT_DIR ${pio_dir})
    else()
        target_sources(${target} PRIVATE src/ssd1309.c)
        target_link_libraries(${target} hardware_i2c)
    endif()

    pico_set_program_name(${target} "${target}")
    pico_set_program_version(${target} "0.1")

    # Generate PIO headers
    pico_generate_pio_header(${target} ${CMAKE_CURRENT_LIST_DIR}/pio/i2s_slave_in.pio OUTPUT_DIR ${pio_dir})
    pico_generate_pio_header(${target} ${CMAKE_CURRENT_LIST_DIR}/pio/mclk_out.pio OUTPUT_DIR ${pio_dir})
    pico_generate_pio_header(${target} ${CMAKE_CURRENT_LIST_DIR}/pio/dac_out_burrbrown.pio OUTPUT_DIR ${pio_dir})
    pico_generate_pio_header(${target} ${CMAKE_CURRENT_LIST_DIR}/pio/dac_out_tda1387_bal.pio OUTPUT_DIR ${pio_dir})
    pico_generate_pio_header(${target} ${CMAKE_CURRENT_LIST_DIR}/pio/dac_out_tda_sim.pio OUTPUT_DIR ${pio_dir})
    pico_generate_pio_header(${target} ${CMAKE_CURRENT_LIST_DIR}/pio/dac_out_tda_sim_bal_n.pio OUTPUT_DIR ${pio_dir})
    pico_generate_pio_header(${target} ${CMAKE_CURRENT_LIST_DIR}/pio/dac_out_tda1541_staggered.pio OUTPUT_DIR ${pio_dir})
    pico_generate_pio_header(${target} ${CMAKE_CURRENT_LIST_DIR}/pio/dem_clk_out.pio OUTPUT_DIR ${pio_dir})
    pico_generate_pio_header(${target} ${CMAKE_CURRENT_LIST_DIR}/pio/lrclk_measure.pio OUTPUT_DIR ${pio_dir})

    # Modify the below lines to enable/disable output over UART/USB
    pico_enable_stdio_uart(${target} 1)
    pico_enable_stdio_usb(${target} 0)

    # Hardware-Absicherung:
    # - PICO_FLASH_SPI_CLKDIV=5: QSPI-Flash laeuft bei 381 MHz sicher mit 76,2 MHz
    # - PICO_DOUBLE_IN_RAM=1 / PICO_FLOAT_IN_RAM=1: DCP-Double- & Float-Routinen im SRAM
    #   (keine XIP-Flash-Stalls waehrend der 64-Bit-FIR-Berechnung im DMA_IRQ_0)
    # - UART0 GPIO 0/1
    target_compile_definitions(${target} PRIVATE
            DSPMAX_CLOCK_MHZ=${DSPMAX_CLOCK_MHZ}
            PICO_FLASH_SPI_CLKDIV=${DSPMAX_QMI_DIV}
            PICO_DOUBLE_IN_RAM=1
            PICO_FLOAT_IN_RAM=1
            DSPMAX_ENABLE_PERF_DIAG=$<BOOL:${DSPMAX_ENABLE_PERF_DIAG}>
            PICO_DEFAULT_UART_TX_PIN=0
            PICO_DEFAULT_UART_RX_PIN=1
    )

    # Strengere Compiler-Warnungen fuer sauberen Echtzeit-Code
    target_compile_options(${target} PRIVATE
            -Wall
            -Wextra
    )

    # Add the standard library to the build
    target_link_libraries(${target}
            pico_stdlib
            pico_multicore
    )

    # Add the standard include files to the build
    target_include_directories(${target} PRIVATE
            ${CMAKE_CURRENT_LIST_DIR}
            ${CMAKE_CURRENT_LIST_DIR}/src
    )

    # Add hardware libraries
    target_link_libraries(${target}
            hardware_adc
            hardware_dma
            hardware_pio
            hardware_clocks
            hardware_flash
            hardware_watchdog
    )

    pico_add_extra_outputs(${target})
endfunction()

dspmax_firmware(SSD1309)
dspmax_firmware(SSD1322)
add_custom_target(DSP_max ALL DEPENDS DSP_max_SSD1309 DSP_max_SSD1322)
