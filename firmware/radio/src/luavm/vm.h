#ifndef LUA_VM_H
#define LUA_VM_H

#include <stdbool.h>

#include "robot_api.h"

// use the same identifiers for hooks or events
typedef enum hooks lua_event_type_t;

typedef struct {
    lua_event_type_t type;
    void* data;
    size_t data_len;
} lua_event_t;

/** The VM's Lua state; `NULL` until the VM task starts it. */
extern lua_State* L;

/*
 * One flag per telemetry hook, set by its trigger function when the event queue
 * is momentarily full. The VM runs the hook on the next pass, on the latest
 * stored value (see run_pending_hooks() in vm.c). Defined in the per-sensor file.
 */
/* True once a sample has been stored since the module was (re)enabled. While it
 * is false the matching `robot.<sensor>` accessor returns nil instead of a
 * zero-filled sample: a script must be able to tell "no data yet" from
 * "nothing detected". Cleared by update_system_state() when the module's bit
 * changes, set by the first sample after that. */
extern volatile bool proximity_has_data;
extern volatile bool tof_has_data;
extern volatile bool ground_has_data;
extern volatile bool imu_has_data;
extern volatile bool encoder_has_data;

/**
 * @brief Clears the "has data" flag of every sensor whose module bit changes.
 *
 * Called by update_system_state() (radio side) whenever the set of enabled
 * modules changes, so a re-enabled sensor never hands the script a stale sample
 * from before it was stopped.
 *
 * @param changed_mask Bits that differ from the previous module mask.
 */
void lua_sensor_state_reset(uint32_t changed_mask);

extern volatile bool proximity_event_pending;
extern volatile bool tof_event_pending;
extern volatile bool ground_event_pending;
extern volatile bool imu_event_pending;
extern volatile bool encoder_event_pending;

int lua_vm_start(void);

/**
 * @brief Calls a Lua function and reports failures to the host.
 *
 * Every `lua_pcall` in the VM goes through this so that a runtime error
 * (`attempt to index a nil value`, ...) produces the same behaviour everywhere:
 * the message is written to the console stream as an `Stderr` line (see
 * `luavm/console.h`), logged on the ESP console, and the repeated-error guard of
 * @p context rate-limits how often that happens.
 *
 * Use it exactly like `lua_pcall`: after pushing the function and its arguments.
 * The error object is always popped from the stack.
 *
 * @param nargs   Number of arguments pushed after the function.
 * @param context Short name of the caller on the host side: `"init()"`,
 *                `"update()"`, `"hook telemetry:tof"`. Used in the log and to keep
 *                one error from spamming 20 times a second.
 * @return `true` when the call succeeded, `false` when Lua raised an error.
 */
bool lua_vm_call(lua_State* state, int nargs, const char* context);

#endif
