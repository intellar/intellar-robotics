#pragma once

/**
 * @file board_config.h
 * @brief Hardware Abstraction Layer (HAL) board selector for the Teach Pendant.
 *
 * Select the target board via build flag:
 *   -DBOARD_INTELLAR_ENGINE  -> Intellar Engine ESP32-S3-N8R8 (plug-and-play)
 *   -DBOARD_GENERIC_S3       -> Community generic ESP32-S3 DevKitC
 */

#if defined(BOARD_INTELLAR_ENGINE)
    #include "board_intellar_engine.h"
#elif defined(BOARD_GENERIC_S3)
    #include "board_generic_s3.h"
#else
    #error "No Teach Pendant board defined! Define BOARD_INTELLAR_ENGINE or BOARD_GENERIC_S3."
#endif
