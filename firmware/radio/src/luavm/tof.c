#include "esp_log.h"
#include <freertos/FreeRTOS.h>
#include <string.h>

#include "vm.h"
#include "tof.h"

static const char* TAG = "TOF LTYPE";

typedef struct FripuckProtocol_Sensors_TofData FripuckProtocol_Sensors_TofData_t;
typedef FripuckProtocol_Sensors_TofData_t TofData;

// Double buffering to safely pass data between the SPI/ISR context and the Lua VM context
static TofData double_buffers[2] = {0};
static volatile int active_tof_buffer = 0;

void update_tof_c_state(const FripuckProtocol_Sensors_TofData_t* new_data) {
    int inactive_tof_buffer = 1 - active_tof_buffer;
    double_buffers[inactive_tof_buffer] = *new_data;
    active_tof_buffer = inactive_tof_buffer;
}

const TofData* get_current_tof_data(void) { return &double_buffers[active_tof_buffer]; }

// -------------------------------------------------------------------
// Hook Management
// -------------------------------------------------------------------

static int tof_lua_func_ref = LUA_NOREF;

/** An event for this hook was dropped by a full queue; run it on the next pass. */
volatile bool tof_event_pending = false;

/**
 * Call this function after having parsed argument 1 (the hook name), meaning the lua function is in argument 2.
 * If the function is instead nil, it unregisters the function.
 */
int register_tof_hook(lua_State* L, int narg) {
    // Unregister function if is nil.
    if (lua_type(L, narg) == LUA_TNIL) {
        if (tof_lua_func_ref != LUA_NOREF) {
            luaL_unref(L, LUA_REGISTRYINDEX, tof_lua_func_ref);
            tof_lua_func_ref = LUA_NOREF;
        }
        ESP_LOGI(TAG, "Unregistered tof hook successfully.");
        return 0;
    }

    if (lua_type(L, narg) != LUA_TFUNCTION) {
        return 1;
    }

    lua_pushvalue(L, narg);

    // Store the function in the registry and get reference
    if (tof_lua_func_ref != LUA_NOREF) {
        luaL_unref(L, LUA_REGISTRYINDEX, tof_lua_func_ref);
    }
    tof_lua_func_ref = luaL_ref(L, LUA_REGISTRYINDEX);
    ESP_LOGI(TAG, "Registered tof hook successfully.");
    return 0;
}

extern QueueHandle_t lua_event_queue;

void trigger_tof_hook(const FripuckProtocol_Sensors_TofData_t* new_value) {
    update_tof_c_state(new_value);
    tof_has_data = true;

    if (lua_event_queue == NULL) return;

    // Assuming HOOK_TELEMETRY_TOF is defined in your lua_event_t enum/struct definition
    // No function registered: the value is already stored (update_*_c_state above)
    // and is read directly by `robot.<sensor>`, so there is nothing to run. Do not
    // queue an event: at 50 Hz that fills the queue faster than the VM empties it.
    if (tof_lua_func_ref == LUA_NOREF) return;

    lua_event_t evt = {.type = HOOK_TELEMETRY_TOF};
    if (xQueueSend(lua_event_queue, &evt, 0) != pdTRUE) {
        // The queue is momentarily full: remember that this sensor has an event
        // pending instead of losing the sample. The VM runs the hook as soon as
        // it drains the queue (see lua_vm()).
        tof_event_pending = true;
    }
}

int push_tof_data(lua_State* L) {
    // No sample since the module was enabled: nil rather than "0 mm".
    if (!tof_has_data) {
        lua_pushnil(L);
        return 1;
    }
    // Plain number: `local d = robot.tof` is what a script expects to act on.
    lua_pushinteger(L, get_current_tof_data()->distance);
    return 1;
}

void execute_tof_hook(lua_State* L) {
    if (tof_lua_func_ref == LUA_NOREF) return;  // don't execute if no function was saved

    // Safely retrieve the latest data from the buffer
    TofData current_tof = *get_current_tof_data();

    lua_rawgeti(L, LUA_REGISTRYINDEX, tof_lua_func_ref);  // push the function to the stack

    // Push the distance as a simple integer, ignoring the timestamp
    lua_pushinteger(L, current_tof.distance);

    lua_vm_call(L, 1, "hook telemetry:tof");
}