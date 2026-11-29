#ifndef LUA_VM_ENCODER_H
#define LUA_VM_ENCODER_H

#include <lua.h>
#include <lualib.h>
#include <lauxlib.h>

#include "sensors_reader.h"

void encoder_type_init(lua_State* L);
int register_encoder_hook(lua_State* L, int narg);
void trigger_encoder_hook(const FripuckProtocol_Sensors_EncoderData_t* new_value);
void execute_encoder_hook(lua_State* L);
int push_encoder_data(lua_State* L);

#endif
