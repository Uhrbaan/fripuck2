#ifndef TOF_LUA_T_H
#define TOF_LUA_T_H

#include <lua.h>
#include "sensors_reader.h"

/** @brief Registers the `telemetry:tof` hook (nil unregisters). */
int register_tof_hook(lua_State* L, int narg);

/** @brief Stores a new sample and wakes the VM so it runs the hook (SPI task safe). */
void trigger_tof_hook(const FripuckProtocol_Sensors_TofData_t* new_value);

/** @brief Runs the registered TOF hook, if any. Called from the VM task. */
void execute_tof_hook(lua_State* L);

/** @brief Pushes the last distance in millimetres (used by `robot.tof`). */
int push_tof_data(lua_State* L);

#endif