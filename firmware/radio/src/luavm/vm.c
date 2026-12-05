#include <stdbool.h>
#include <string.h>

#include "esp_log.h"

#include <lua.h>
#include <lualib.h>
#include <lauxlib.h>
#include <freertos/FreeRTOS.h>

#include "vm.h"
#include "console.h"
#include "opcodes.h"
#include "ground.h"
#include "tof.h"
#include "selector.h"
#include "encoder.h"
#include "proximity.h"
#include "imu.h"
#include "custom.h"

#include "commands/notify.h"
#include "fs/slots.h"

// Room for every sensor's event at once, plus a little slack: each enabled sensor
// now pushes at most one event per sample, and the VM drains the queue 20 times a
// second (a sensor at 50 Hz can therefore queue two or three between two passes).
// An event that does not fit is dropped, and dropped is invisible to the script.
#define LUA_EVENT_POOL_SIZE 32

#include "example-script.h"

#include "robot_api.h"
#include "api/movement.h"
#include "api/sound.h"
#include "api/leds.h"

QueueHandle_t lua_event_queue = NULL;

static const char* TAG = "LUA";
lua_State* L = NULL;
static int update_func_ref = LUA_NOREF;

/* Set by the sensor triggers, cleared when the module is enabled or disabled. */
volatile bool proximity_has_data = false;
volatile bool tof_has_data = false;
volatile bool ground_has_data = false;
volatile bool imu_has_data = false;
volatile bool encoder_has_data = false;

void lua_sensor_state_reset(uint32_t changed_mask) {
    if (changed_mask & MASK_PROXIMITY) proximity_has_data = false;
    if (changed_mask & MASK_TOF) tof_has_data = false;
    if (changed_mask & MASK_GROUND) ground_has_data = false;
    if (changed_mask & MASK_IMU) imu_has_data = false;
    if (changed_mask & MASK_ENCODERS) encoder_has_data = false;
}

/** Last context that reported an error, and how many times in a row. */
static const char* last_error_context = NULL;
static unsigned last_error_repeats = 0;

/** Repeats of the same error allowed per second before the VM goes quiet on it. */
#define LUA_ERROR_REPEATS_BEFORE_QUIET 3

bool lua_vm_call(lua_State* state, int nargs, const char* context) {
    if (lua_pcall(state, nargs, 0, 0) == 0) {
        return true;
    }

    const char* error = lua_tostring(state, -1);
    if (error == NULL) error = "(error object is not a string)";

    // A hook firing at 100 Hz would repeat the same error 100 times a second. The
    // first few go through (so the host sees what is wrong), then the VM stays
    // quiet on that context. A *different* context is always reported: following
    // calls with the same text are what would flood the link.
    if (context != NULL && last_error_context != NULL && strcmp(context, last_error_context) == 0) {
        last_error_repeats++;
    } else {
        last_error_context = context;
        last_error_repeats = 1;
    }

    if (last_error_repeats <= LUA_ERROR_REPEATS_BEFORE_QUIET) {
        ESP_LOGE(TAG, "Error in %s: %s", context ? context : "a Lua call", error);

        // The host gets the raw message, with the script and line Lua prefixes
        // ("init.lua:42: ..."), so Python can print it as if it ran locally.
        char text[CONSOLE_LINE_MAX];
        int written = snprintf(text, sizeof(text), "%s", error);
        if (written > 0) {
            lua_console_write(FripuckProtocol_Commands_Stream_Stderr, text, (size_t)written);
            lua_console_flush(FripuckProtocol_Commands_Stream_Stderr);
        }
    } else if (last_error_repeats == LUA_ERROR_REPEATS_BEFORE_QUIET + 1) {
        ESP_LOGW(TAG, "Error in %s keeps repeating, further errors will be silent", context ? context : "a Lua call");
    }

    lua_pop(state, 1);  // Remove error message from stack
    return false;
}

/**
 * @brief Runs the hook of every sensor whose event was dropped by a full queue.
 *
 * Each trigger function sets its `<sensor>_event_pending` flag when xQueueSend
 * fails. The stored value is refreshed by every sample, so a single call here is
 * enough to run the hook on what is current; no sample is lost from the script's
 * point of view, only merged with the next one.
 */
static void run_pending_hooks(lua_State* L) {
    for (int i = 0; i < HOOK_NUM; i++) {
        volatile bool* pending = NULL;
        void (*execute)(lua_State*) = NULL;

        switch ((enum hooks)i) {
            case HOOK_TELEMETRY_PROXIMITY:
                pending = &proximity_event_pending;
                execute = execute_proximity_hook;
                break;
            case HOOK_TELEMETRY_GROUND:
                pending = &ground_event_pending;
                execute = execute_ground_hook;
                break;
            case HOOK_TELEMETRY_TOF:
                pending = &tof_event_pending;
                execute = execute_tof_hook;
                break;
            case HOOK_TELEMETRY_ENCODER:
                pending = &encoder_event_pending;
                execute = execute_encoder_hook;
                break;
            case HOOK_TELEMETRY_IMU:
                pending = &imu_event_pending;
                execute = execute_imu_hook;
                break;
            default:
                continue;
        }

        if (pending != NULL && *pending) {
            *pending = false;
            execute(L);
        }
    }
}

void lua_script_init(lua_State* L) {
    lua_getglobal(L, "init");

    if (lua_isfunction(L, -1)) {
        if (!lua_vm_call(L, 0, "init()")) {
            notify_printf(FripuckProtocol_Commands_ErrorCode_LuaSyntax, "init()", -1, "%s", "runtime error in init()");
        }
    } else {
        lua_pop(L, 1);
    }
}

int lua_vm_get_update_ref(lua_State* L) {
    lua_getglobal(L, "update");
    if (lua_isfunction(L, -1)) {
        // Pops 'update' and stores reference in the registry
        return luaL_ref(L, LUA_REGISTRYINDEX);
    } else {
        lua_pop(L, 1);  // Pop nil/non-function
        return LUA_NOREF;
    }
}

void lua_script_update(lua_State* L, float dt) {
    if (update_func_ref == LUA_NOREF) {
        update_func_ref = lua_vm_get_update_ref(L);
        return;
    }

    // push the update function to the stack
    lua_rawgeti(L, LUA_REGISTRYINDEX, update_func_ref);

    // Push parameter dt
    lua_pushnumber(L, dt);

    // Call update(dt)
    if (!lua_vm_call(L, 1, "update()")) {
        // The error itself already reached the host as an Stderr line; the
        // Notification is what upload_file()/wait_notification() look for.
        static bool update_error_reported = false;
        if (!update_error_reported) {
            notify_printf(FripuckProtocol_Commands_ErrorCode_LuaSyntax, "update()", -1, "%s",
                          "runtime error in update()");
            update_error_reported = true;
        }
    }
}

/**
 * This function needs to manage different parts of the code that need to run.
 * 1. It needs to call the `init` function at startup.
 * 2. It needs to call the `update` function every []ms.
 * 3. It needs to keep track of the REPL commands to execute.
 * 4. It needs to update the internal robot state.
 */
void lua_vm(void* argument) {
    int8_t current_slot = -1;
    current_slot = *((int8_t*)argument);

    L = luaL_newstate();
    if (L == NULL) {
        ESP_LOGE(TAG, "Failed to allocate Lua state");
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "Initialized lua state.");
    luaL_openlibs(L);
    ESP_LOGI(TAG, "Loaded default lua libraries.");
    // From here on, print() and runtime errors go to the host over TCP instead of
    // the ESP console.
    lua_console_install(L);

    // lua_getglobal(L, "package");
    // lua_pushstring(L, "/lfs/?.lua;/lfs/?/init.lua");
    // lua_setfield(L, -2, "path");
    // lua_pop(L, 1);
    // ESP_LOGI(TAG, "Loaded ability to load packages");

    // Initialize types
    ground_type_init(L);
    encoder_type_init(L);
    proximity_type_init(L);
    imu_type_init(L);
    custom_type_init(L);
    ESP_LOGI(TAG, "Initialized lua ground-related types.");

    // Register our api under the 'robot' table.
    luaL_register(L, "robot", robot_lib);
    lua_pop(L, 1);
    luaL_register(L, "robot", robot_movement_lib);
    lua_pop(L, 1);
    luaL_register(L, "robot", robot_sound_lib);
    lua_pop(L, 1);
    luaL_register(L, "robot", robot_leds_lib);
    lua_pop(L, 1);
    ESP_LOGI(TAG, "Registered robot libraries.");

    // Attach metatable so robot.proximity, robot.tof, etc. trigger l_robot_index
    lua_getglobal(L, "robot");
    lua_newtable(L);
    lua_pushcfunction(L, L_robot_index);
    lua_setfield(L, -2, "__index");
    lua_setmetatable(L, -2);
    lua_pop(L, 1);

    char boot_script[64];
    slot_boot_script((uint8_t)current_slot, boot_script, sizeof(boot_script));

    ESP_LOGI(TAG, "Booting selector slot %u -> %s", (unsigned)current_slot, boot_script);

    // Attempt to load the slot's init.lua
    int load_ret = luaL_loadfile(L, boot_script);
    if (load_ret == 0) lua_vm_call(L, 0, boot_script);
    if (load_ret != 0) {
        const char* error = lua_tostring(L, -1);
        ESP_LOGW(TAG, "Failed to load %s: %s. Falling back to default.", boot_script, error ? error : "(unknown)");
        // Tell the host why its script did not run (syntax error or runtime error).
        // The full message also goes to the console as an Stderr line.
        if (error != NULL) lua_console_write(FripuckProtocol_Commands_Stream_Stderr, error, strlen(error));
        lua_console_flush(FripuckProtocol_Commands_Stream_Stderr);
        notify_printf(FripuckProtocol_Commands_ErrorCode_LuaSyntax, "init.lua", current_slot, "%s",
                      error ? error : "script failed to load");
        lua_pop(L, 1);

        // Optional fallback
        if (luaL_loadfile(L, "/lfs/default.lua") == 0) {
            lua_vm_call(L, 0, "default.lua");
        } else {
            ESP_LOGE(TAG, "Failed to load any lua script. Loading buffer.");
            if (luaL_loadbuffer(L, (const char*)src_luavm_example_script_lua, src_luavm_example_script_lua_len,
                                "script") == 0) {
                lua_vm_call(L, 0, "example script");
            } else {
                ESP_LOGE(TAG, "Error loading script: %s. Exiting Lua VM.", lua_tostring(L, -1));
                vTaskDelete(NULL);
            }
        }
    }

    lua_script_init(L);

    TickType_t last_time = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(50);  // 20 Hz tick
    static lua_event_t event = {0};

    for (;;) {
        TickType_t current_ticks = xTaskGetTickCount();

        // Handle all events first
        while (xQueueReceive(lua_event_queue, &event, 0) == pdTRUE) {
            switch (event.type) {
                case HOOK_TELEMETRY_PROXIMITY:
                    execute_proximity_hook(L);
                    break;
                case HOOK_TELEMETRY_GROUND:
                    execute_ground_hook(L);
                    break;
                case HOOK_TELEMETRY_TOF:
                    execute_tof_hook(L);
                    break;
                case HOOK_TELEMETRY_ENCODER:
                    execute_encoder_hook(L);
                    break;
                // case HOOK_TELEMETRY_BATTERY:
                //     break;
                case HOOK_TELEMETRY_SELECTOR:
                    execute_selector_hook(L);
                    break;
                case HOOK_TELEMETRY_IMU:
                    execute_imu_hook(L);
                    break;
                // case HOOK_TELEMETRY_VOLUME:
                //     break;
                // case HOOK_COMMAND_CUSTOM:
                //     break;
                // case HOOK_REPL:
                //     //     if (event.data != NULL) {
                //     //         execute_repl_cmd(L, (const char*)event.data);
                //     //         free(event.data);  // Free memory immediately after execution!
                //     //     }
                //     break;
                default:
                    // Events for sensors that are not wired yet (volume, commands) are
                    // ignored silently: they arrive at up to 100 Hz.
                    break;
            }
        }

        // Sensors whose event did not fit in the queue: run their hook now, on the
        // latest stored value. The queue is empty at this point, so nothing is lost.
        run_pending_hooks(L);

        // Call update function
        float dt = (float)(current_ticks - last_time) / configTICK_RATE_HZ;
        last_time = current_ticks;

        lua_script_update(L, dt);

        vTaskDelayUntil(&current_ticks, period);
    }

    lua_close(L);
    vTaskDelete(NULL);
}

int lua_vm_start(void) {
    static int8_t current_slot = -1;
    while ((current_slot = get_current_selector_data()) == -1) vTaskDelay(10);
    if (current_slot == 0) {
        ESP_LOGI(TAG, "Slot 0: don't load Lua.");
        return 0;
    }

    // Priority 2: the VM must stay above the motion task on the controller (which
    // this firmware keeps below the sensor consumers, see the uart task priority),
    // otherwise a sensor hook waiting in the event queue would be starved by a
    // robot that is continuously moving.
    int err = xTaskCreate(lua_vm, "Lua VM", 1024 * 8, (void*)&current_slot, 2, NULL);
    lua_event_queue = xQueueCreate(LUA_EVENT_POOL_SIZE, sizeof(lua_event_t));
    return (err == pdPASS) ? 0 : 1;
}
