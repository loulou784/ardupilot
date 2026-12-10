#pragma once

#define HAL_BOARD_NAME "QNX"
#define HAL_CPU_CLASS HAL_CPU_CLASS_1000
#define HAL_MEM_CLASS HAL_MEM_CLASS_1000
#ifndef HAL_STORAGE_SIZE
#define HAL_STORAGE_SIZE            16384
#endif
#define HAL_STORAGE_SIZE_AVAILABLE  HAL_STORAGE_SIZE
#define HAL_OS_SOCKETS 1

#ifndef HAL_OS_POSIX_IO
#define HAL_OS_POSIX_IO 1
#endif

#ifndef CONFIG_HAL_BOARD_SUBTYPE
#define CONFIG_HAL_BOARD_SUBTYPE HAL_BOARD_SUBTYPE_NONE
#endif

// the board's buses, sensors and features, before the defaults below
#if CONFIG_HAL_BOARD_SUBTYPE == HAL_BOARD_SUBTYPE_QNX_ICEPILOT
#include <AP_HAL_QNX/boards/icepilot/board.h>
#endif

#ifndef HAL_PROGRAM_SIZE_LIMIT_KB
#define HAL_PROGRAM_SIZE_LIMIT_KB 4096
#endif

#ifndef HAL_HAVE_BOARD_VOLTAGE
#define HAL_HAVE_BOARD_VOLTAGE 0
#endif
#ifndef HAL_HAVE_SERVO_VOLTAGE
#define HAL_HAVE_SERVO_VOLTAGE 0
#endif
#ifndef HAL_HAVE_SAFETY_SWITCH
#define HAL_HAVE_SAFETY_SWITCH 0
#endif

// no filesystem backend yet, and scripting needs one
#ifndef AP_SCRIPTING_LUA_ENABLED
#define AP_SCRIPTING_LUA_ENABLED 0
#endif

#ifndef HAL_HAVE_HARDWARE_DOUBLE
#define HAL_HAVE_HARDWARE_DOUBLE 1
#endif

#ifndef HAL_WITH_EKF_DOUBLE
#define HAL_WITH_EKF_DOUBLE HAL_HAVE_HARDWARE_DOUBLE
#endif

#ifndef HAL_BOARD_STATE_DIRECTORY
#define HAL_BOARD_STATE_DIRECTORY "/var/lib/ardupilot"
#endif

#ifndef HAL_BOARD_LOG_DIRECTORY
#define HAL_BOARD_LOG_DIRECTORY HAL_BOARD_STATE_DIRECTORY "/logs"
#endif

#ifndef HAL_BOARD_TERRAIN_DIRECTORY
#define HAL_BOARD_TERRAIN_DIRECTORY HAL_BOARD_STATE_DIRECTORY "/terrain"
#endif

#ifndef HAL_BOARD_STORAGE_DIRECTORY
#define HAL_BOARD_STORAGE_DIRECTORY HAL_BOARD_STATE_DIRECTORY
#endif

// I2C buses ArduPilot may use, if the board does not say, as on Linux
#ifndef HAL_QNX_I2C_BUS_MASK
#define HAL_QNX_I2C_BUS_MASK 0xFFFF
#endif

#ifndef HAL_QNX_I2C_INTERNAL_BUS_MASK
#define HAL_QNX_I2C_INTERNAL_BUS_MASK 0xFFFF
#endif

#ifndef HAL_QNX_I2C_EXTERNAL_BUS_MASK
#define HAL_QNX_I2C_EXTERNAL_BUS_MASK 0xFFFF
#endif

#ifdef __cplusplus
#include <AP_HAL_QNX/Semaphores.h>
#define HAL_Semaphore QNX::Semaphore
#define HAL_BinarySemaphore QNX::BinarySemaphore
#endif