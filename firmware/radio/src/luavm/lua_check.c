#include <stdbool.h>
#include <string.h>

#include "esp_log.h"
#include <lua.h>
#include <lauxlib.h>
#include <lualib.h>

#include "lua_check.h"
#include "commands/notify.h"

static const char* TAG = "LUA CHECK";

/** Scratch interpreter used only to compile uploads; the script VM is untouched. */
static lua_State* check_state = NULL;

static lua_State* get_check_state(void) {
    if (check_state == NULL) {
        check_state = luaL_newstate();
        if (check_state == NULL) {
            ESP_LOGE(TAG, "Could not allocate the Lua check state");
        }
    }
    return check_state;
}

/** @brief True if the file name ends in ".lua". */
static bool is_lua_file(const char* filename) {
    if (filename == NULL) return false;
    size_t len = strlen(filename);
    return len > 4 && strcmp(&filename[len - 4], ".lua") == 0;
}

int lua_source_check(const uint8_t* source, size_t length, const char* filename, int8_t slot) {
    if (source == NULL || !is_lua_file(filename)) return 0;

    lua_State* L = get_check_state();
    if (L == NULL) return -1;  // memory problem, not the script's fault: stay quiet

    // A leading "@" makes Lua report the name verbatim instead of prefixing "[string \"...\"]".
    if (luaL_loadbuffer(L, (const char*)source, length, "@lua") == 0) {
        lua_pop(L, 1);  // the compiled chunk is not used
        return 0;
    }

    // The error message is on the stack: "<filename>:<line>: <message>"
    const char* error = lua_tostring(L, -1);
    ESP_LOGE(TAG, "Syntax error in %s: %s", filename, error ? error : "(unknown)");
    notify_printf(FripuckProtocol_Commands_ErrorCode_LuaSyntax, filename, slot, "%s",
                  error ? error : "syntax error");
    lua_pop(L, 1);
    return -1;
}
