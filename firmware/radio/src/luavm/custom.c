#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "esp_log.h"
#include "custom.h"

#include "vm.h"
#include "robot_api.h"

static const char* TAG = "CUSTOM LTYPE";

struct topic_lfn_pair {
    char* topic;
    int lua_func_ref;
};

#define MAX_CUSTOM_HOOKS 20
static struct topic_lfn_pair topic_function_pairs[MAX_CUSTOM_HOOKS] = {0};

void custom_type_init(lua_State* L) {
    for (int i = 0; i < MAX_CUSTOM_HOOKS; i++) {
        topic_function_pairs[i].lua_func_ref = LUA_NOREF;
        topic_function_pairs[i].topic = NULL;
    }
}

/** The state saved by the last register_custom_hook() call: hooks run on the VM task. */
static lua_State* vm_state = NULL;

int register_custom_hook(lua_State* Lstate, int narg) {
    vm_state = Lstate;
    const char* hook_name = luaL_checkstring(Lstate, 1);
    char* colon = strchr(hook_name, ':');

    if (colon == NULL || colon[1] == '\0') {
        ESP_LOGE(TAG, "Invalid hook name format. Expected 'custom:topic'");
        return 1;
    }

    const char* topic = &colon[1];

    // Unregister logic
    if (lua_type(Lstate, narg) == LUA_TNIL) {
        for (int i = 0; i < MAX_CUSTOM_HOOKS; i++) {
            if (topic_function_pairs[i].topic != NULL && strcmp(topic_function_pairs[i].topic, topic) == 0) {
                luaL_unref(Lstate, LUA_REGISTRYINDEX, topic_function_pairs[i].lua_func_ref);
                topic_function_pairs[i].lua_func_ref = LUA_NOREF;

                free(topic_function_pairs[i].topic);
                topic_function_pairs[i].topic = NULL;

                ESP_LOGI(TAG, "Successfully unregistered custom:%s", topic);
                return 0;
            }
        }
        ESP_LOGW(TAG, "custom:%s wasn't registered in the first place", topic);
        return 0;
    }

    if (lua_type(Lstate, narg) != LUA_TFUNCTION) {
        ESP_LOGE(TAG, "Provided argument is not a function, nor nil.");
        return 1;
    }

    int empty_slot = -1;
    for (int i = 0; i < MAX_CUSTOM_HOOKS; i++) {
        if (topic_function_pairs[i].lua_func_ref != LUA_NOREF) {
            if (topic_function_pairs[i].topic != NULL && strcmp(topic_function_pairs[i].topic, topic) == 0) {
                // Topic already exists: overwrite it in place. Get a fresh reference
                // *before* releasing the old one (LUA_NOREF is a valid empty slot
                // index, so freeing first and then pushing the same function can
                // hand back the same slot and Re-f it: the entry then looks empty,
                // or points at nothing, and the hook is silently never called).
                lua_pushvalue(Lstate, narg);
                int new_ref = luaL_ref(Lstate, LUA_REGISTRYINDEX);
                luaL_unref(Lstate, LUA_REGISTRYINDEX, topic_function_pairs[i].lua_func_ref);
                topic_function_pairs[i].lua_func_ref = new_ref;
                ESP_LOGI(TAG, "Successfully registered custom:%s ! (replaced)", topic);
                return 0;
            }
        } else if (empty_slot == -1) {
            // Keep track of the first available empty slot just in case
            empty_slot = i;
        }
    }

    if (empty_slot != -1) {
        int i = empty_slot;

        // Only allocate if it's a completely new topic
        if (topic_function_pairs[i].topic == NULL || strcmp(topic_function_pairs[i].topic, topic) != 0) {
            char* p = strdup(topic);
            if (p == NULL) {
                ESP_LOGE(TAG, "Could not allocate space for topic.");
                return 1;
            }
            free(topic_function_pairs[i].topic);
            topic_function_pairs[i].topic = p;
        }

        lua_pushvalue(Lstate, narg);
        topic_function_pairs[i].lua_func_ref = luaL_ref(Lstate, LUA_REGISTRYINDEX);
        ESP_LOGI(TAG, "Successfully registered custom:%s !", topic);
        return 0;
    }

    ESP_LOGE(TAG, "There is no more space for additional hooks. Increase MAX_CUSTOM_HOOKS.");
    return 1;
}

#define CUSTOM_PAYLOAD_BUFFER_SZ 1024
static char payload_buffer[2 * 512];
static size_t payload_buffer_index = 0;

void trigger_custom_hook(const char* topic, const char* payload, size_t payload_length) {
    // Hooks run on the VM task, but the state is only known from the last
    // registration: nothing to call before the first robot.on("custom:...") .
    lua_State* L = vm_state;
    if (L == NULL || topic == NULL) return;

    bool called = false;
    for (int i = 0; i < MAX_CUSTOM_HOOKS; i++) {
        if (topic_function_pairs[i].topic == NULL || topic_function_pairs[i].lua_func_ref == LUA_NOREF) continue;
        if (strcmp(topic_function_pairs[i].topic, topic) != 0) continue;

        // An empty payload is still a message: call the hook with "". Skipping it
        // made a legitimate empty message look like an unknown topic.
        lua_rawgeti(L, LUA_REGISTRYINDEX, topic_function_pairs[i].lua_func_ref);
        if (payload != NULL && payload_length > 0) {
            lua_pushlstring(L, payload, payload_length);
        } else {
            lua_pushliteral(L, "");
        }

        // The context includes the topic so two broken custom hooks are reported
        // separately.
        char context[48];
        snprintf(context, sizeof(context), "hook custom:%s", topic);
        lua_vm_call(L, 1, context);
        called = true;
    }

    // Only complain when nothing matched: this function is otherwise called for
    // every custom command, including the ones a script did subscribe to.
    if (!called) {
        ESP_LOGE(TAG, "Could not find a hook for the topic %s.", topic);
    }
}
