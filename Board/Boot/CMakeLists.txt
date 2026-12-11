cmake_minimum_required(VERSION 3.22)
project(JointMotor_Boot C ASM)

set(JM_OTA_BOARD V2 CACHE STRING "Hardware build (V1 or V2)")
if(NOT JM_OTA_BOARD MATCHES "^V[12]$")
    message(FATAL_ERROR "JM_OTA_BOARD must be V1 or V2")
endif()
string(SUBSTRING "${JM_OTA_BOARD}" 1 1 BOARD_NUMBER)
set(JM_OTA_PUBLIC_KEY "" CACHE FILEPATH "PEM ECDSA P-256 public key for the bootloader")
if(NOT EXISTS "${JM_OTA_PUBLIC_KEY}")
    message(FATAL_ERROR "Set JM_OTA_PUBLIC_KEY to the release verification public key (PEM)")
endif()
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(BOARD "${CMAKE_CURRENT_SOURCE_DIR}/../${JM_OTA_BOARD}")
set(USER "${CMAKE_CURRENT_SOURCE_DIR}/../../User")
set(HAL "${BOARD}/Drivers/STM32G4xx_HAL_Driver")
set(ECC "${CMAKE_CURRENT_SOURCE_DIR}/vendor/micro-ecc")
set(KEY_HEADER "${CMAKE_CURRENT_BINARY_DIR}/ota_public_key.h")
add_custom_command(OUTPUT "${KEY_HEADER}"
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/ota_pack.py"
            public-header "${JM_OTA_PUBLIC_KEY}" "${KEY_HEADER}"
    DEPENDS "${JM_OTA_PUBLIC_KEY}" "${CMAKE_CURRENT_SOURCE_DIR}/ota_pack.py"
    VERBATIM)

option(JM_OTA_BUILD_APP "Build the fixed-address CE application" ON)
if(JM_OTA_BUILD_APP)
    add_subdirectory(app)
endif()

add_executable(jm_ce_boot
    boot_stm32.c ota_can.c ota_core.c ota_journal.c ota_crypto.c
    "${KEY_HEADER}" "${ECC}/uECC.c" "${USER}/Common/crc16.c"
    "${BOARD}/Core/Src/system_stm32g4xx.c"
    "${HAL}/Src/stm32g4xx_hal.c" "${HAL}/Src/stm32g4xx_hal_cortex.c"
    "${HAL}/Src/stm32g4xx_hal_fdcan.c" "${HAL}/Src/stm32g4xx_hal_gpio.c"
    "${HAL}/Src/stm32g4xx_hal_rcc.c")
target_compile_features(jm_ce_boot PRIVATE c_std_11)
target_include_directories(jm_ce_boot PRIVATE
    "${CMAKE_CURRENT_BINARY_DIR}" "${ECC}" "${USER}/Common"
    "${USER}/Protocol/joint_proto" "${USER}/DataHub" "${BOARD}/Core/Inc"
    "${HAL}/Inc" "${BOARD}/Drivers/CMSIS/Include"
    "${BOARD}/Drivers/CMSIS/Device/ST/STM32G4xx/Include")
target_compile_definitions(jm_ce_boot PRIVATE
    STM32G474xx USE_HAL_DRIVER JM_OTA_BOARD_NUMBER=${BOARD_NUMBER}
    uECC_PLATFORM=uECC_arch_other uECC_WORD_SIZE=4
    uECC_SUPPORTS_secp160r1=0 uECC_SUPPORTS_secp192r1=0
    uECC_SUPPORTS_secp224r1=0 uECC_SUPPORTS_secp256r1=1
    uECC_SUPPORTS_secp256k1=0 uECC_SUPPORT_COMPRESSED_POINT=0
    uECC_OPTIMIZATION_LEVEL=2)
target_compile_options(jm_ce_boot PRIVATE
    -mcpu=cortex-m4 -mthumb -Os -g -ffunction-sections -fdata-sections
    -fno-unwind-tables -fno-asynchronous-unwind-tables -Wall -Wextra)
target_link_options(jm_ce_boot PRIVATE
    -mcpu=cortex-m4 -mthumb -nostartfiles --specs=nano.specs
    "-T${CMAKE_CURRENT_SOURCE_DIR}/boot.ld"
    "-Wl,--gc-sections,--print-memory-usage,-Map=${CMAKE_CURRENT_BINARY_DIR}/jm_ce_boot.map")
set_target_properties(jm_ce_boot PROPERTIES SUFFIX ".elf" LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/boot.ld")
add_custom_command(TARGET jm_ce_boot POST_BUILD
    COMMAND "${CMAKE_OBJCOPY}" -O ihex $<TARGET_FILE:jm_ce_boot> "${CMAKE_CURRENT_BINARY_DIR}/jm_ce_boot.hex"
    VERBATIM)
