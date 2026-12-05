#include "esp_log.h"
#include <freertos/FreeRTOS.h>

#include "vm.h"
#include "ground.h"

static const char* TAG = "GROUND LTYPE";

// TODO: track how many parameters the provided lua function has. If it is one, then the signature should simply be
// (data). Else, we should return two objects: (delta, ambient)

/**
 * Lua datatype for the ground and cliff sensors.
 *
 * | Expression | Value |
 * |---|---|
 * | `ground[1..3]` | ground sensor delta values (g0..g2) |
 * | `ground[4..5]` | cliff sensor delta values (cliff0, cliff1) |
 * | `ground.delta[1..5]` | same as the index accessor |
 * | `ground.ambient[1..5]` | ambient light of the same five sensors |
 * | `ground.timestamp` | sample time in milliseconds since boot (wraps) |
 */

typedef FripuckProtocol_Sensors_GroundData_t GroundData;
static GroundData* vm_ground = NULL;
typedef struct {
    uint16_t* base;  // first of the five values: g0..g2 then cliff0..cliff1
} GroundArrayView;

/** Copies the three ground and then the two cliff values into @p out. */
static void ground_values(const GroundArrayView* view, uint16_t out[5]) {
    if (view->base == NULL) {
        memset(out, 0, 5 * sizeof(uint16_t));
        return;
    }
    memcpy(out, view->base, 5 * sizeof(uint16_t));  // g0..g2 then cliff0..cliff1
}

static GroundData double_ground_buffers[2] = {0};
static volatile int active_ground_buffer = 0;

void update_ground_c_state(const FripuckProtocol_Sensors_GroundData_t* new_data) {
    int inactive_ground_buffer = 1 - active_ground_buffer;
    double_ground_buffers[inactive_ground_buffer] = *new_data;
    active_ground_buffer = inactive_ground_buffer;
}

const GroundData* get_current_ground_data(void) { return &double_ground_buffers[active_ground_buffer]; }

static int l_ground_array_index(lua_State* L) {
    GroundArrayView* view = (GroundArrayView*)luaL_checkudata(L, 1, "GroundArray");

    if (lua_type(L, 2) == LUA_TNUMBER) {
        int i = lua_tointeger(L, 2);
        if (i < 1 || i > 5) return luaL_error(L, "index %d out of range [1,5]", i);
        uint16_t values[5];
        ground_values(view, values);
        lua_pushinteger(L, values[i - 1]);
        return 1;
    }

    ESP_LOGW(TAG, "Lua called unknown key.");
    return 0;
}

static int l_ground_array_len(lua_State* L) {
    lua_pushinteger(L, 5);
    return 1;
}

// TODO: set __tostring

static const luaL_Reg ground_array_mt[] = {
    {"__index", l_ground_array_index},
    {"__len", l_ground_array_len},
    {NULL, NULL},
};

static int delta_view_ref = LUA_NOREF;
static int ambient_view_ref = LUA_NOREF;

static int l_grounddata_index(lua_State* L) {
    GroundData* d = (GroundData*)luaL_checkudata(L, 1, "GroundData");

    // Direct access returns the delta. The delta struct holds the three ground
    // values followed by the two cliff values, so indices 1..5 map to all five.
    if (lua_type(L, 2) == LUA_TNUMBER) {
        int i = lua_tointeger(L, 2);
        if (i < 1 || i > 5) return luaL_error(L, "ground index %d out of range [1,5]", i);

        const uint16_t* values = &d->delta.g0;
        lua_pushinteger(L, values[i - 1]);
        return 1;
    }

    const char* key = luaL_checkstring(L, 2);
    if (strcmp(key, "delta") == 0) {
        lua_rawgeti(L, LUA_REGISTRYINDEX, delta_view_ref);
        return 1;
    }
    if (strcmp(key, "ambient") == 0) {
        lua_rawgeti(L, LUA_REGISTRYINDEX, ambient_view_ref);
        return 1;
    }

    ESP_LOGW(TAG, "Lua called unknown key: %s", key);
    return 0;
}

static int l_grounddata_len(lua_State* L) {
    lua_pushinteger(L, 5);  // 3 ground + 2 cliff sensors
    return 1;
}

static const luaL_Reg grounddata_mt[] = {
    {"__index", l_grounddata_index},
    {"__len", l_grounddata_len},
    {NULL, NULL},
};

static int ground_data_ref = LUA_NOREF;

void ground_type_init(lua_State* L) {
    // Register the metatables
    luaL_newmetatable(L, "GroundArray");
    luaL_register(L, NULL, ground_array_mt);
    lua_pop(L, 1);

    luaL_newmetatable(L, "GroundData");
    luaL_register(L, NULL, grounddata_mt);
    lua_pop(L, 1);
    ESP_LOGI(TAG, "Registered both metatables.");

    // Create the persistant GroundData instance
    GroundData* g = (GroundData*)lua_newuserdata(L, sizeof(GroundData));
    memset(g, 0, sizeof(*g));
    luaL_getmetatable(L, "GroundData");
    lua_setmetatable(L, -2);
    ground_data_ref = luaL_ref(L, LUA_REGISTRYINDEX);
    vm_ground = g;
    ESP_LOGI(TAG, "Created GroundData in lua registry..");

    GroundArrayView* gvd = (GroundArrayView*)lua_newuserdata(L, sizeof(GroundArrayView));
    gvd->base = &g->delta.g0;
    luaL_getmetatable(L, "GroundArray");
    lua_setmetatable(L, -2);
    delta_view_ref = luaL_ref(L, LUA_REGISTRYINDEX);
    ESP_LOGI(TAG, "Created delta GroundArray in lua registry..");

    GroundArrayView* gva = (GroundArrayView*)lua_newuserdata(L, sizeof(GroundArrayView));
    gva->base = &g->ambient.g0;
    luaL_getmetatable(L, "GroundArray");
    lua_setmetatable(L, -2);
    ambient_view_ref = luaL_ref(L, LUA_REGISTRYINDEX);
    ESP_LOGI(TAG, "Created ambiant GroundArray in lua registry..");
}

// Push the persistent GroundData userdata from the registry.
int push_ground_data(lua_State* L) {
    if (!ground_has_data) {
        lua_pushnil(L);
        return 1;
    }
    lua_rawgeti(L, LUA_REGISTRYINDEX, ground_data_ref);
    return 1;
}

static int ground_lua_func_ref = LUA_NOREF;

/** An event for this hook was dropped by a full queue; run it on the next pass. */
volatile bool ground_event_pending = false;

/**
 * Call this function after having parsed arguemnt 1 (the hook name), meaning the lua function is in argument 2.
 * If the funciton is instead nil, it unregisters the function.
 */
int register_ground_hook(lua_State* L, int narg) {
    // Unregister function if is nil.
    if (lua_type(L, narg) == LUA_TNIL) {
        luaL_unref(L, LUA_REGISTRYINDEX, ground_lua_func_ref);
        ground_lua_func_ref = LUA_NOREF;
        ESP_LOGI(TAG, "Unregistered vm_ground hook successfully.");
        return 0;
    }

    if (lua_type(L, narg) != LUA_TFUNCTION) {
        return 1;
    }

    lua_pushvalue(L, narg);

    // Store the function in the registry, releasing a previous registration first
    // (otherwise every re-registration leaks a registry slot).
    if (ground_lua_func_ref != LUA_NOREF) luaL_unref(L, LUA_REGISTRYINDEX, ground_lua_func_ref);
    ground_lua_func_ref = luaL_ref(L, LUA_REGISTRYINDEX);
    ESP_LOGI(TAG, "Registered vm_ground hook successfully.");
    return 0;
}

extern QueueHandle_t lua_event_queue;

void trigger_ground_hook(const FripuckProtocol_Sensors_GroundData_t* new_value) {
    if (vm_ground == NULL) return;  // VM was not initialized, prevent useless work.

    update_ground_c_state(new_value);
    ground_has_data = true;

    if (lua_event_queue == NULL) return;

    // No function registered: the value is already stored (update_*_c_state above)
    // and is read directly by `robot.<sensor>`, so there is nothing to run. Do not
    // queue an event: at 50 Hz that fills the queue faster than the VM empties it.
    if (ground_lua_func_ref == LUA_NOREF) return;

    lua_event_t evt = {.type = HOOK_TELEMETRY_GROUND};
    if (xQueueSend(lua_event_queue, &evt, 0) != pdTRUE) {
        // The queue is momentarily full: remember that this sensor has an event
        // pending instead of losing the sample. The VM runs the hook as soon as
        // it drains the queue (see lua_vm()).
        ground_event_pending = true;
    }
}

void execute_ground_hook(lua_State* L) {
    // Here, we are sure that the lua vm is not currently reading data. We can safely update the internal value.
    *vm_ground = *get_current_ground_data();

    if (ground_lua_func_ref == LUA_NOREF) return;  // don't execute if no function was saved

    lua_rawgeti(L, LUA_REGISTRYINDEX, ground_lua_func_ref);  // push the function to the stack
    lua_rawgeti(L, LUA_REGISTRYINDEX, ground_data_ref);      // push the argument, the vm_ground data, to the stack

    lua_vm_call(L, 1, "hook telemetry:ground");
}