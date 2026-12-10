set(APP_ROOT "${CMAKE_CURRENT_LIST_DIR}")
set(REPO_ROOT "${APP_ROOT}/../../..")
set(USERSRC "${REPO_ROOT}/User")
set(FREERTOS "${BOARD}/Middlewares/Third_Party/FreeRTOS/Source")
set(DSP "${BOARD}/Drivers/CMSIS/DSP")

file(GLOB CORE_SOURCES CONFIGURE_DEPENDS "${BOARD}/Core/Src/*.c")
file(GLOB_RECURSE USER_SOURCES CONFIGURE_DEPENDS "${USERSRC}/*.c")
list(FILTER USER_SOURCES EXCLUDE REGEX "/User/(Tools|Data)/|/tests/|/(dev_as5047|dev_drv8301|dev_encoder_as5047|drv_flash_f4)\\.c$")

set(HAL_SOURCES "${HAL}/Src/stm32g4xx_hal.c")
foreach(module adc adc_ex cordic cortex dma dma_ex exti fdcan flash flash_ex flash_ramfunc gpio i2c i2c_ex pwr pwr_ex rcc rcc_ex spi spi_ex tim tim_ex uart uart_ex)
    list(APPEND HAL_SOURCES "${HAL}/Src/stm32g4xx_hal_${module}.c")
endforeach()
list(APPEND HAL_SOURCES "${HAL}/Src/stm32g4xx_ll_adc.c")

file(GLOB RTOS_SOURCES CONFIGURE_DEPENDS "${FREERTOS}/*.c")
add_executable(jm_ce_app
    ${CORE_SOURCES} ${USER_SOURCES} ${HAL_SOURCES} ${RTOS_SOURCES}
    "${FREERTOS}/CMSIS_RTOS/cmsis_os.c" "${FREERTOS}/portable/MemMang/heap_4.c"
    "${APP_ROOT}/freertos/port.c" "${APP_ROOT}/startup_stm32g474xx.s"
    "${APP_ROOT}/ccm_init.c" "${APP_ROOT}/syscalls.c")
target_compile_features(jm_ce_app PRIVATE c_std_11)

set(USER_INCLUDES
    AppEntry AppServices/FaultManager AppServices/LEDManager AppServices/ParamService
    AppServices/StateMachine AppServices/ThreadManager Common Config DataHub Devices Driver
    MotorAlgorithms MotorCalibration MotorControl/CascadeControl MotorControl/ControlProcess
    MotorControl/Modes MotorControl/PidManager Protocol/joint_proto Protocol/packer_parser)
list(TRANSFORM USER_INCLUDES PREPEND "${USERSRC}/")
target_include_directories(jm_ce_app PRIVATE
    ${USER_INCLUDES} "${BOARD}/Core/Inc" "${HAL}/Inc" "${HAL}/Inc/Legacy"
    "${BOARD}/Drivers/CMSIS/Device/ST/STM32G4xx/Include" "${BOARD}/Drivers/CMSIS/Include"
    "${DSP}/Include" "${FREERTOS}/include" "${FREERTOS}/CMSIS_RTOS" "${APP_ROOT}/freertos")
target_compile_definitions(jm_ce_app PRIVATE
    USE_HAL_DRIVER STM32G474xx JM_BOARD_${JM_OTA_BOARD} JM_OTA_CE
    JM_OTA_BOARD_NUMBER=${BOARD_NUMBER} USER_VECT_TAB_ADDRESS VECT_TAB_OFFSET=0x8000U)

set(MCU_FLAGS -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)
target_compile_options(jm_ce_app PRIVATE ${MCU_FLAGS}
    -O2 -g -ffunction-sections -fdata-sections -fcommon -fno-math-errno
    -fno-unwind-tables -fno-asynchronous-unwind-tables)
target_link_options(jm_ce_app PRIVATE ${MCU_FLAGS} --specs=nano.specs
    "-T${APP_ROOT}/app.ld" "-Wl,--gc-sections,--print-memory-usage,-Map=${CMAKE_CURRENT_BINARY_DIR}/jm_ce_app.map")
target_link_libraries(jm_ce_app PRIVATE "${DSP}/Lib/GCC/libarm_cortexM4lf_math.a" m)
set_target_properties(jm_ce_app PROPERTIES SUFFIX ".elf" LINK_DEPENDS "${APP_ROOT}/app.ld")

add_custom_command(TARGET jm_ce_app POST_BUILD
    COMMAND "${CMAKE_OBJCOPY}" -O binary --gap-fill=0xff $<TARGET_FILE:jm_ce_app> "${CMAKE_CURRENT_BINARY_DIR}/jm_ce_app.bin"
    VERBATIM)
