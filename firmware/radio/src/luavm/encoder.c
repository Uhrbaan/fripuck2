#include "esp_log.h"
#include <freertos/FreeRTOS.h>
#include <string.h>

#include "vm.h"
#include "encoder.h"

static const char* TAG = "ENCODER LTYPE";

/**
 * This file creates the lua datatype for the encoders. The robot has no wheel
 * position feedback: these are the steps the firmware commanded the stepper
 * motors to take, counted separately for each direction.
 *
 * An encoder object (`robot.encoders` or the hook parameter) exposes:
 *
 * encoders.left           -> signed position of the left wheel in steps (forward - backward)
 * encoders.right          -> signed position of the right wheel in steps
 * encoders.left_forward   -> total steps commanded forward on the left wheel
 * encoders.left_backward  -> total steps commanded backward on the left wheel
 * encoders.right_forward  -> total steps commanded forward on the right wheel
 * encoders.right_backward -> total steps commanded backward on the right wheel
 */

typedef FripuckProtocol_Sensors_EncoderData_t EncoderData;

// Double buffering to safely pass data between the SPI context and the Lua VM context
static EncoderData double_encoder_buffers[2] = {0};
static volatile int active_encoder_buffer = 0;

static void update_encoder_c_state(const EncoderData* new_data) {
    int inactive_encoder_buffer = 1 - active_encoder_buffer;
    double_encoder_buffers[inactive_encoder_buffer] = *new_data;
    active_encoder_buffer = inactive_encoder_buffer;
}

static const EncoderData* get_current_encoder_data(void) { return &double_encoder_buffers[active_encoder_buffer]; }

static int l_encoder_index(lua_State* L) {
    const EncoderData* d = (const EncoderData*)luaL_checkudata(L, 1, "EncoderData");

    // Indexed access mirrors the named one: encoders[1] = left, encoders[2] = right.
    if (lua_type(L, 2) == LUA_TNUMBER) {
        int i = (int)lua_tointeger(L, 2);
        if (i == 1) {
            lua_pushinteger(L, (lua_Integer)d->left_forward - (lua_Integer)d->left_backward);
            return 1;
        }
        if (i == 2) {
            lua_pushinteger(L, (lua_Integer)d->right_forward - (lua_Integer)d->right_backward);
            return 1;
        }
        return luaL_error(L, "encoders index %d out of range [1,2]", i);
    }

    const char* key = luaL_checkstring(L, 2);

    // Signed wheel positions, computed from the per-direction counters.
    if (strcmp(key, "left") == 0) {
        lua_pushinteger(L, (lua_Integer)d->left_forward - (lua_Integer)d->left_backward);
        return 1;
    }
    if (strcmp(key, "right") == 0) {
        lua_pushinteger(L, (lua_Integer)d->right_forward - (lua_Integer)d->right_backward);
        return 1;
    }

    // Raw running totals, one per direction.
    if (strcmp(key, "left_forward") == 0) {
        lua_pushinteger(L, (lua_Integer)d->left_forward);
        return 1;
    }
    if (strcmp(key, "left_backward") == 0) {
        lua_pushinteger(L, (lua_Integer)d->left_backward);
        return 1;
    }
    if (strcmp(key, "right_forward") == 0) {
        lua_pushinteger(L, (lua_Integer)d->right_forward);
        return 1;
    }
    if (strcmp(key, "right_backward") == 0) {
        lua_pushinteger(L, (lua_Integer)d->right_backward);
        return 1;
    }

    ESP_LOGW(TAG, "Lua called unknown key: %s", key);
    return 0;
}

static int l_encoder_tostring(lua_State* L) {
    const EncoderData* d = (const EncoderData*)luaL_checkudata(L, 1, "EncoderData");
    lua_pushfstring(L, "encoders(left=%d, right=%d)",
                    (int)((lua_Integer)d->left_forward - (lua_Integer)d->left_backward),
                    (int)((lua_Integer)d->right_forward - (lua_Integer)d->right_backward));
    return 1;
}

static int l_encoder_len(lua_State* L) {
    (void)L;
    lua_pushinteger(L, 2);  // [1] = left, [2] = right
    return 1;
}

static const luaL_Reg encoder_mt[] = {{"__index", l_encoder_index},
                                      {"__len", l_encoder_len},
                                      {"__tostring", l_encoder_tostring},
                                      {NULL, NULL}};

static int encoder_data_ref = LUA_NOREF;

void encoder_type_init(lua_State* L) {
    luaL_newmetatable(L, "EncoderData");
    luaL_register(L, NULL, encoder_mt);
    lua_pop(L, 1);

    // Create the persistent EncoderData instance
    EncoderData* e = (EncoderData*)lua_newuserdata(L, sizeof(EncoderData));
    memset(e, 0, sizeof(*e));
    luaL_getmetatable(L, "EncoderData");
    lua_setmetatable(L, -2);
    encoder_data_ref = luaL_ref(L, LUA_REGISTRYINDEX);
    ESP_LOGI(TAG, "Created EncoderData in lua registry.");
}

// Push the persistent EncoderData userdata from the registry.
int push_encoder_data(lua_State* L) {
    // Must always push exactly one value: l_robot_index returns this count, so
    // pushing nothing (an unset ref is LUA_NOREF == -2) makes Lua read whatever
    // sits below the stack top and turns robot.encoders into nil.
    if (!encoder_has_data || encoder_data_ref == LUA_NOREF || encoder_data_ref == LUA_REFNIL) {
        ESP_LOGW(TAG, "robot.encoders requested before encoder_type_init()");
        lua_pushnil(L);
        return 1;
    }
    lua_rawgeti(L, LUA_REGISTRYINDEX, encoder_data_ref);
    return 1;
}

static int encoder_lua_func_ref = LUA_NOREF;

/** An event for this hook was dropped by a full queue; run it on the next pass. */
volatile bool encoder_event_pending = false;

/**
 * Call this function after having parsed argument 1 (the hook name), meaning the lua function is in argument 2.
 * If the function is instead nil, it unregisters the function.
 */
int register_encoder_hook(lua_State* L, int narg) {
    // Unregister function if is nil.
    if (lua_type(L, narg) == LUA_TNIL) {
        if (encoder_lua_func_ref != LUA_NOREF) {
            luaL_unref(L, LUA_REGISTRYINDEX, encoder_lua_func_ref);
            encoder_lua_func_ref = LUA_NOREF;
        }
        ESP_LOGI(TAG, "Unregistered encoder hook successfully.");
        return 0;
    }

    if (lua_type(L, narg) != LUA_TFUNCTION) {
        return 1;
    }

    lua_pushvalue(L, narg);

    // Store the function in the registry and get reference
    if (encoder_lua_func_ref != LUA_NOREF) {
        luaL_unref(L, LUA_REGISTRYINDEX, encoder_lua_func_ref);
    }
    encoder_lua_func_ref = luaL_ref(L, LUA_REGISTRYINDEX);
    ESP_LOGI(TAG, "Registered encoder hook successfully.");
    return 0;
}

extern QueueHandle_t lua_event_queue;

void trigger_encoder_hook(const FripuckProtocol_Sensors_EncoderData_t* new_value) {
    if (encoder_data_ref == LUA_NOREF) return;  // VM was not initialized, prevent useless work.

    update_encoder_c_state(new_value);
    encoder_has_data = true;

    if (lua_event_queue == NULL) return;

    // No function registered: the value is already stored (update_*_c_state above)
    // and is read directly by `robot.<sensor>`, so there is nothing to run. Do not
    // queue an event: at 50 Hz that fills the queue faster than the VM empties it.
    if (encoder_lua_func_ref == LUA_NOREF) return;

    lua_event_t evt = {.type = HOOK_TELEMETRY_ENCODER};
    if (xQueueSend(lua_event_queue, &evt, 0) != pdTRUE) {
        // The queue is momentarily full: remember that this sensor has an event
        // pending instead of losing the sample. The VM runs the hook as soon as
        // it drains the queue (see lua_vm()).
        encoder_event_pending = true;
    }
}

void execute_encoder_hook(lua_State* L) {
    // Refresh the persistent instance with the latest value before anyone can read it.
    // The userdata lives in the registry: it has to be pushed to become a pointer,
    // then popped so the stack stays balanced.
    if (encoder_data_ref != LUA_NOREF) {
        lua_rawgeti(L, LUA_REGISTRYINDEX, encoder_data_ref);
        EncoderData* vm_encoder = (EncoderData*)lua_touserdata(L, -1);
        *vm_encoder = *get_current_encoder_data();
        lua_pop(L, 1);
    }

    if (encoder_lua_func_ref == LUA_NOREF) return;  // don't execute if no function was saved

    lua_rawgeti(L, LUA_REGISTRYINDEX, encoder_lua_func_ref);  // push the function to the stack
    lua_rawgeti(L, LUA_REGISTRYINDEX, encoder_data_ref);      // push the argument, the encoder data, to the stack

    lua_vm_call(L, 1, "hook telemetry:encoder");
}
