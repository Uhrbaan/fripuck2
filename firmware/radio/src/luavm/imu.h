#ifndef LUA_VM_IMU_H
#define LUA_VM_IMU_H

#include <lua.h>
#include <lualib.h>
#include <lauxlib.h>

#include "sensors_reader.h"

/** @brief Registers the IMU datatype (`ImuData`). */
void imu_type_init(lua_State* L);

/** @brief Registers (or with `nil`, unregisters) the `telemetry:imu` hook. */
int register_imu_hook(lua_State* L, int narg);

/** @brief Pushes the persistent IMU instance (used by `robot.imu`). */
int push_imu_data(lua_State* L);

/** @brief Stores a new sample and wakes the VM so it runs the hook (SPI task safe). */
void trigger_imu_hook(const FripuckProtocol_Sensors_ImuData_t* new_value);

/** @brief Runs the registered IMU hook, if any. Called from the VM task. */
void execute_imu_hook(lua_State* L);

#endif
