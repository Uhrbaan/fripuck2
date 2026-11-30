#ifndef LUA_VM_PROXIMITY_H
#define LUA_VM_PROXIMITY_H

#include <lua.h>
#include <lualib.h>
#include <lauxlib.h>

#include "sensors_reader.h"

/**
 * @brief Registers the proximity datatypes (`ProximityData`, `ProximityArray`).
 */
void proximity_type_init(lua_State* L);

/**
 * @brief Registers (or with `nil`, unregisters) the `telemetry:proximity` hook.
 */
int register_proximity_hook(lua_State* L, int narg);

/**
 * @brief Pushes the persistent proximity instance (used by `robot.prox`).
 */
int push_proximity_data(lua_State* L);

/**
 * @brief Stores a new sample and wakes the VM so it runs the hook.
 *
 * Safe to call from the SPI receive task.
 */
void trigger_proximity_hook(const FripuckProtocol_Sensors_ProximityData_t* new_value);

/**
 * @brief Runs the registered proximity hook, if any. Called from the VM task.
 */
void execute_proximity_hook(lua_State* L);

#endif
