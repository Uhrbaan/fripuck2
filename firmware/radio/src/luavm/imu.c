#include "esp_log.h"
#include <freertos/FreeRTOS.h>
#include <string.h>

#include "vm.h"
#include "imu.h"

static const char* TAG = "IMU LTYPE";

/**
 * Lua datatype for the inertial measurement unit.
 *
 * An object (`robot.imu` or the hook parameter) exposes:
 *
 * | Expression | Value |
 * |---|---|
 * | `imu.acc[1..3]` | acceleration x, y, z in m/s^2 |
 * | `imu.gyro[1..3]` | angular rate x, y, z in rad/s |
 * | `imu.mag[1..3]` | magnetic field x, y, z in uT (always 0 on this board) |
 * | `imu.acc.x` / `.y` / `.z` | same values, by name |
 * | `imu.temperature` | degrees Celsius |
 * | `imu.timestamp` | sample time in milliseconds since boot (wraps) |
 *
 * A 3D vector is a table `{x = ..., y = ..., z = ...}` that also supports
 * `v[1]`, `v[2]`, `v[3]`.
 */

typedef FripuckProtocol_Sensors_ImuData_t ImuData;

// Double buffering to safely pass data between the SPI context and the Lua VM context
static ImuData double_imu_buffers[2] = {0};
static volatile int active_buffer = 0;

static void update_imu_c_state(const ImuData* new_data) {
    int inactive = 1 - active_buffer;
    double_imu_buffers[inactive] = *new_data;
    active_buffer = inactive;
}

static const ImuData* get_current_imu_data(void) { return &double_imu_buffers[active_buffer]; }

/** Reads a Vector3f field that may be unaligned inside the flatbuffer struct. */
static float vector_component(const FripuckProtocol_Sensors_Vector3f_t* v, int axis) {
    const uint8_t* raw = (const uint8_t*)v;
    uint32_t bits;
    memcpy(&bits, raw + 4 * axis, sizeof(bits));  // memcpy: the field can be unaligned
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

/** Pushes a Vector3f as a Lua table with both named and indexed access. */
static void push_vector(lua_State* L, const FripuckProtocol_Sensors_Vector3f_t* v) {
    if (v == NULL) {
        lua_pushnil(L);
        return;
    }

    const float x = vector_component(v, 0);
    const float y = vector_component(v, 1);
    const float z = vector_component(v, 2);

    lua_createtable(L, 3, 3);
    lua_pushnumber(L, x);
    lua_setfield(L, -2, "x");
    lua_pushnumber(L, y);
    lua_setfield(L, -2, "y");
    lua_pushnumber(L, z);
    lua_setfield(L, -2, "z");

    lua_pushnumber(L, x);
    lua_rawseti(L, -2, 1);
    lua_pushnumber(L, y);
    lua_rawseti(L, -2, 2);
    lua_pushnumber(L, z);
    lua_rawseti(L, -2, 3);
}

static int l_imu_index(lua_State* L) {
    (void)luaL_checkudata(L, 1, "ImuData");
    const char* key = luaL_checkstring(L, 2);
    const ImuData* d = get_current_imu_data();

    if (strcmp(key, "acc") == 0 || strcmp(key, "accelerometer") == 0) {
        push_vector(L, &d->accelerometer);
        return 1;
    }
    if (strcmp(key, "gyro") == 0 || strcmp(key, "gyroscope") == 0) {
        push_vector(L, &d->gyroscope);
        return 1;
    }
    if (strcmp(key, "mag") == 0 || strcmp(key, "magnetometer") == 0) {
        push_vector(L, &d->magnetometer);
        return 1;
    }
    if (strcmp(key, "temperature") == 0 || strcmp(key, "temp") == 0) {
        float temperature;
        memcpy(&temperature, &d->temperature, sizeof(temperature));  // possibly unaligned
        lua_pushnumber(L, temperature);
        return 1;
    }
    if (strcmp(key, "timestamp") == 0) {
        lua_pushinteger(L, d->timestamp_offset);
        return 1;
    }

    ESP_LOGW(TAG, "Lua called unknown key: %s", key);
    return 0;
}

static int l_imu_len(lua_State* L) {
    luaL_checkudata(L, 1, "ImuData");
    lua_pushinteger(L, 3);  // acc / gyro / mag vectors have x, y, z
    return 1;
}

static const luaL_Reg imu_mt[] = {{"__index", l_imu_index}, {"__len", l_imu_len}, {NULL, NULL}};

static int imu_data_ref = LUA_NOREF;
static int imu_lua_func_ref = LUA_NOREF;

/** An event for this hook was dropped by a full queue; run it on the next pass. */
volatile bool imu_event_pending = false;

void imu_type_init(lua_State* L) {
    luaL_newmetatable(L, "ImuData");
    luaL_register(L, NULL, imu_mt);
    lua_pop(L, 1);

    ImuData* imu = (ImuData*)lua_newuserdata(L, sizeof(ImuData));
    memset(imu, 0, sizeof(*imu));
    luaL_getmetatable(L, "ImuData");
    lua_setmetatable(L, -2);
    imu_data_ref = luaL_ref(L, LUA_REGISTRYINDEX);
    ESP_LOGI(TAG, "Created ImuData in the lua registry.");
}

int push_imu_data(lua_State* L) {
    if (!imu_has_data || imu_data_ref == LUA_NOREF) {
        lua_pushnil(L);
        return 1;
    }
    lua_rawgeti(L, LUA_REGISTRYINDEX, imu_data_ref);
    return 1;
}

int register_imu_hook(lua_State* L, int narg) {
    if (lua_type(L, narg) == LUA_TNIL) {
        if (imu_lua_func_ref != LUA_NOREF) {
            luaL_unref(L, LUA_REGISTRYINDEX, imu_lua_func_ref);
            imu_lua_func_ref = LUA_NOREF;
        }
        ESP_LOGI(TAG, "Unregistered IMU hook.");
        return 0;
    }

    if (lua_type(L, narg) != LUA_TFUNCTION) return 1;

    lua_pushvalue(L, narg);
    if (imu_lua_func_ref != LUA_NOREF) luaL_unref(L, LUA_REGISTRYINDEX, imu_lua_func_ref);
    imu_lua_func_ref = luaL_ref(L, LUA_REGISTRYINDEX);
    ESP_LOGI(TAG, "Registered IMU hook.");
    return 0;
}

extern QueueHandle_t lua_event_queue;

void trigger_imu_hook(const ImuData* new_value) {
    update_imu_c_state(new_value);
    imu_has_data = true;

    if (lua_event_queue == NULL) return;

    // No function registered: the value is already stored (update_*_c_state above)
    // and is read directly by `robot.<sensor>`, so there is nothing to run. Do not
    // queue an event: at 50 Hz that fills the queue faster than the VM empties it.
    if (imu_lua_func_ref == LUA_NOREF) return;

    lua_event_t evt = {.type = HOOK_TELEMETRY_IMU};
    if (xQueueSend(lua_event_queue, &evt, 0) != pdTRUE) {
        // The queue is momentarily full: remember that this sensor has an event
        // pending instead of losing the sample. The VM runs the hook as soon as
        // it drains the queue (see lua_vm()).
        imu_event_pending = true;
    }
}

void execute_imu_hook(lua_State* L) {
    if (imu_data_ref != LUA_NOREF) {
        lua_rawgeti(L, LUA_REGISTRYINDEX, imu_data_ref);
        ImuData* vm_imu = (ImuData*)lua_touserdata(L, -1);
        *vm_imu = *get_current_imu_data();
        lua_pop(L, 1);
    }

    if (imu_lua_func_ref == LUA_NOREF) return;

    lua_rawgeti(L, LUA_REGISTRYINDEX, imu_lua_func_ref);
    lua_rawgeti(L, LUA_REGISTRYINDEX, imu_data_ref);

    lua_vm_call(L, 1, "hook telemetry:imu");
}
