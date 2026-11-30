#include "esp_log.h"
#include <freertos/FreeRTOS.h>
#include <string.h>

#include "vm.h"
#include "proximity.h"

static const char* TAG = "PROX LTYPE";

/**
 * Lua datatype for the proximity sensors.
 *
 * An object (`robot.prox` or the hook parameter) behaves like an array of the eight
 * reflected readings, and exposes the raw ambient light and the timestamps:
 *
 * | Expression | Value |
 * |---|---|
 * | `prox[1]` .. `prox[8]` | reflected (IR on) ADC value of sensor 1..8 |
 * | `prox.reflected[1..8]` | same as the index accessor |
 * | `prox.ambient[1..8]` | ambient (IR off) ADC value of sensor 1..8 |
 * | `prox.delta[1..8]` | `ambient - reflected`, grows as an obstacle gets closer |
 * | `prox.timestamp` | sample time, in milliseconds since boot (wraps) |
 * | `#prox` | 8 |
 *
 * Sensor 1 is the front-left one, then clockwise.
 */

typedef FripuckProtocol_Sensors_ProximityData_t ProximityData;

// Double buffering to safely pass data between the SPI context and the Lua VM context
static ProximityData double_proximity_buffers[2] = {0};
static volatile int active_buffer = 0;

static void update_proximity_c_state(const ProximityData* new_data) {
    int inactive = 1 - active_buffer;
    double_proximity_buffers[inactive] = *new_data;
    active_buffer = inactive;
}

static const ProximityData* get_current_proximity_data(void) { return &double_proximity_buffers[active_buffer]; }

/** Which field of the sample a view exposes. */
enum prox_field { PROX_FIELD_REFLECTED, PROX_FIELD_AMBIENT, PROX_FIELD_DELTA };

/** A view on one of the three arrays of a proximity sample. */
typedef struct {
    enum prox_field field;
} ProximityArrayView;

static const luaL_Reg proximity_array_mt[];  // forward declaration

static uint16_t prox_value(const ProximityData* d, enum prox_field field, int index) {
    const uint16_t* reflected = &d->proximity.a0;
    const uint16_t* ambient = &d->ambient_light.a0;

    int delta = (int)ambient[index] - (int)reflected[index];
    if (field == PROX_FIELD_DELTA) return (uint16_t)(delta < 0 ? 0 : delta);
    return (field == PROX_FIELD_REFLECTED) ? reflected[index] : ambient[index];
}

static int l_prox_array_index(lua_State* L) {
    ProximityArrayView* view = (ProximityArrayView*)luaL_checkudata(L, 1, "ProximityArray");
    if (lua_type(L, 2) != LUA_TNUMBER) {
        ESP_LOGW(TAG, "Lua called unknown key on a proximity array.");
        return 0;
    }

    int i = (int)lua_tointeger(L, 2);
    if (i < 1 || i > 8) return luaL_error(L, "proximity index %d out of range [1,8]", i);

    lua_pushinteger(L, prox_value(get_current_proximity_data(), view->field, i - 1));
    return 1;
}

static int l_prox_array_len(lua_State* L) {
    lua_pushinteger(L, 8);
    return 1;
}

static const luaL_Reg proximity_array_mt[] = {
    {"__index", l_prox_array_index},
    {"__len", l_prox_array_len},
    {NULL, NULL},
};

static int l_prox_index(lua_State* L) {
    luaL_checkudata(L, 1, "ProximityData");

    // Sequential access returns the reflected readings, the value users care about.
    if (lua_type(L, 2) == LUA_TNUMBER) {
        int i = (int)lua_tointeger(L, 2);
        if (i < 1 || i > 8) return luaL_error(L, "proximity index %d out of range [1,8]", i);
        lua_pushinteger(L, prox_value(get_current_proximity_data(), PROX_FIELD_REFLECTED, i - 1));
        return 1;
    }

    const char* key = luaL_checkstring(L, 2);
    if (strcmp(key, "timestamp") == 0) {
        lua_pushinteger(L, get_current_proximity_data()->timestamp_offset);
        return 1;
    }

    enum prox_field field;
    if (strcmp(key, "reflected") == 0) {
        field = PROX_FIELD_REFLECTED;
    } else if (strcmp(key, "ambient") == 0) {
        field = PROX_FIELD_AMBIENT;
    } else if (strcmp(key, "delta") == 0) {
        field = PROX_FIELD_DELTA;
    } else {
        ESP_LOGW(TAG, "Lua called unknown key: %s", key);
        return 0;
    }

    // A fresh view per access: it only holds which array to read.
    ProximityArrayView* view = (ProximityArrayView*)lua_newuserdata(L, sizeof(ProximityArrayView));
    view->field = field;
    luaL_getmetatable(L, "ProximityArray");
    lua_setmetatable(L, -2);
    return 1;
}

static int l_prox_len(lua_State* L) {
    lua_pushinteger(L, 8);
    return 1;
}

static const luaL_Reg proximity_mt[] = {
    {"__index", l_prox_index},
    {"__len", l_prox_len},
    {NULL, NULL},
};

static int proximity_data_ref = LUA_NOREF;
static int proximity_lua_func_ref = LUA_NOREF;

void proximity_type_init(lua_State* L) {
    luaL_newmetatable(L, "ProximityArray");
    luaL_register(L, NULL, proximity_array_mt);
    lua_pop(L, 1);

    luaL_newmetatable(L, "ProximityData");
    luaL_register(L, NULL, proximity_mt);
    lua_pop(L, 1);
    ESP_LOGI(TAG, "Registered proximity metatables.");

    // Persistent instance used by `robot.prox`, refreshed by the hook executor.
    ProximityData* p = (ProximityData*)lua_newuserdata(L, sizeof(ProximityData));
    memset(p, 0, sizeof(*p));
    luaL_getmetatable(L, "ProximityData");
    lua_setmetatable(L, -2);
    proximity_data_ref = luaL_ref(L, LUA_REGISTRYINDEX);
    ESP_LOGI(TAG, "Created ProximityData in the lua registry.");
}

int push_proximity_data(lua_State* L) {
    if (proximity_data_ref == LUA_NOREF) {
        lua_pushnil(L);
        return 1;
    }
    lua_rawgeti(L, LUA_REGISTRYINDEX, proximity_data_ref);
    return 1;
}

int register_proximity_hook(lua_State* L, int narg) {
    if (lua_type(L, narg) == LUA_TNIL) {
        if (proximity_lua_func_ref != LUA_NOREF) {
            luaL_unref(L, LUA_REGISTRYINDEX, proximity_lua_func_ref);
            proximity_lua_func_ref = LUA_NOREF;
        }
        ESP_LOGI(TAG, "Unregistered proximity hook.");
        return 0;
    }

    if (lua_type(L, narg) != LUA_TFUNCTION) return 1;

    lua_pushvalue(L, narg);
    if (proximity_lua_func_ref != LUA_NOREF) luaL_unref(L, LUA_REGISTRYINDEX, proximity_lua_func_ref);
    proximity_lua_func_ref = luaL_ref(L, LUA_REGISTRYINDEX);
    ESP_LOGI(TAG, "Registered proximity hook.");
    return 0;
}

extern QueueHandle_t lua_event_queue;

void trigger_proximity_hook(const ProximityData* new_value) {
    update_proximity_c_state(new_value);

    if (lua_event_queue == NULL) return;

    lua_event_t evt = {.type = HOOK_TELEMETRY_PROXIMITY};
    xQueueSend(lua_event_queue, &evt, 0);
}

void execute_proximity_hook(lua_State* L) {
    // Refresh the persistent instance before anyone can read it.
    if (proximity_data_ref != LUA_NOREF) {
        lua_rawgeti(L, LUA_REGISTRYINDEX, proximity_data_ref);
        ProximityData* vm_prox = (ProximityData*)lua_touserdata(L, -1);
        *vm_prox = *get_current_proximity_data();
        lua_pop(L, 1);
    }

    if (proximity_lua_func_ref == LUA_NOREF) return;

    lua_rawgeti(L, LUA_REGISTRYINDEX, proximity_lua_func_ref);
    lua_rawgeti(L, LUA_REGISTRYINDEX, proximity_data_ref);

    if (lua_pcall(L, 1, 0, 0) != 0) {
        ESP_LOGE(TAG, "Error executing proximity hook: %s", lua_tostring(L, -1));
        lua_pop(L, 1);
    }
}
