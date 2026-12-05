#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"

#include <freertos/FreeRTOS.h>

#include "commands_builder.h"
#include "commands/commands.h"
#include "network/tcp.h"

#include "console.h"

#undef ns
#define ns(x) FLATBUFFERS_WRAP_NAMESPACE(FripuckProtocol_Commands, x)

static const char* TAG = "LUA CONSOLE";

/** One line being assembled; sent when it is terminated with '\n'. */
static struct {
    char text[CONSOLE_LINE_MAX];
    size_t length;
    FripuckProtocol_Commands_Stream_enum_t stream;
} line = {.length = 0, .stream = FripuckProtocol_Commands_Stream_Stdout};

/** Rate limiting state, in microseconds since boot. */
static struct {
    int64_t second_start;
    unsigned count;
    bool truncated_notice_sent;
} rate = {0, 0, false};

/**
 * @brief Reserves one line of output allowance for the current second.
 *
 * @return `false` when the budget for this second is spent; the caller must then
 *         drop the text.
 */
static bool console_take_slot(void) {
    const int64_t now = esp_timer_get_time();
    if (now - rate.second_start >= 1000000) {
        rate.second_start = now;
        rate.count = 0;
        rate.truncated_notice_sent = false;
    }

    if (rate.count >= CONSOLE_MAX_LINES_PER_SECOND) {
        if (!rate.truncated_notice_sent) {
            rate.truncated_notice_sent = true;
            ESP_LOGW(TAG, "More than %d lines in one second, dropping the rest", CONSOLE_MAX_LINES_PER_SECOND);
        }
        return false;
    }

    rate.count++;
    return true;
}

/**
 * @brief Builds a one-command CommandBatch carrying a ConsoleLine and queues it.
 */
static void console_send_line(FripuckProtocol_Commands_Stream_enum_t stream, const char* text, size_t length) {
    static flatcc_builder_t builder;
    static bool builder_ready = false;

    if (!builder_ready) {
        if (flatcc_builder_init(&builder) != 0) {
            ESP_LOGE(TAG, "Could not initialise the FlatBuffer builder");
            return;
        }
        builder_ready = true;
    }

    int err = 0;
    err |= ns(CommandBatch_start_as_root)(&builder);
    err |= ns(CommandBatch_timestamp_add)(&builder, (uint64_t)(xTaskGetTickCount() * portTICK_PERIOD_MS));

    flatbuffers_string_ref_t line_str = flatbuffers_string_create_str(&builder, text);
    if (line_str == 0) err |= 1;
    ns(ConsoleLine_ref_t) console_line = ns(ConsoleLine_create)(&builder, stream, line_str);
    if (console_line == 0) err |= 1;

    err |= ns(Command_start)(&builder);
    err |= ns(Command_command_ConsoleLine_add)(&builder, console_line);
    ns(Command_ref_t) command = ns(Command_end)(&builder);

    err |= ns(CommandBatch_commands_start)(&builder);
    if (ns(CommandBatch_commands_push)(&builder, command) == 0) err |= 1;
    err |= ns(CommandBatch_commands_end)(&builder);

    if (err != 0) {
        ESP_LOGE(TAG, "Could not build the console line");
        flatcc_builder_reset(&builder);
        return;
    }

    // tcp_send_command_batch() resets the builder on every path.
    tcp_send_command_batch(&builder, "console line");
}

/**
 * @brief Emits the current line buffer as one ConsoleLine and empties it.
 */
static void console_emit_line(void) {
    if (line.length == 0) return;

    char text[CONSOLE_LINE_MAX + 1];
    memcpy(text, line.text, line.length);
    text[line.length] = '\0';
    line.length = 0;

    // The VM task must keep running even when no host listens: the ESP log is the
    // fallback trace, and it is cheap enough at one line per print.
    ESP_LOGI(TAG, "%s %s", line.stream == FripuckProtocol_Commands_Stream_Stderr ? "stderr" : "stdout", text);

    // No queue or no host: nothing to send. Queueing while nobody is connected
    // fills the (5-slot) transmit queue, and every later line is then dropped with
    // "TCP transmit queue full": the console must stay silent until a host is
    // there to read it. The ESP log above remains the trace for that case.
    if (tcp_transmit_queue == NULL || !tcp_host_connected) return;
    if (!console_take_slot()) return;
    console_send_line(line.stream, text, strlen(text));
}

void lua_console_write(FripuckProtocol_Commands_Stream_enum_t stream, const char* text, size_t length) {
    if (text == NULL || length == 0) return;

    size_t i = 0;
    while (i < length) {
        // An empty buffer starts a line and takes the stream of whatever writes it:
        // the stream is fixed until the line is terminated, so an error reported
        // while a print() is half-written cannot repaint the print as stderr.
        if (line.length == 0) line.stream = stream;

        const char* newline = memchr(text + i, '\n', length - i);
        const size_t chunk = newline != NULL ? (size_t)(newline - (text + i)) : length - i;
        const size_t room = sizeof(line.text) - line.length;
        const size_t taken = chunk < room ? chunk : room;

        memcpy(line.text + line.length, text + i, taken);
        line.length += taken;
        i += taken;

        if (newline != NULL && taken == chunk) {
            // Complete line: the '\n' itself is not part of it, as on a terminal.
            i++;  // skip the newline
            console_emit_line();
        } else if (line.length == sizeof(line.text)) {
            // No terminator in sight: cut the line here rather than growing forever.
            console_emit_line();
        }
    }
}

void lua_console_flush(FripuckProtocol_Commands_Stream_enum_t stream) {
    if (line.length == 0) return;
    line.stream = stream;
    console_emit_line();
}

/**
 * @brief Converts the value at @p index to a string, exactly like `tostring()`.
 *
 * Lua 5.1 has no `luaL_tolstring()`, so this is its documented replacement: it
 * calls the value's `__tostring` metamethod when there is one, otherwise uses the
 * standard conversion (tables and userdata become `table: 0x...`). The result is
 * pushed on the stack and must be popped by the caller.
 *
 * @return Pointer to the pushed string, valid until it is popped.
 */
static const char* console_to_string(lua_State* L, int index) {
    lua_getglobal(L, "tostring");
    lua_pushvalue(L, index);
    if (lua_pcall(L, 1, 1, 0) != 0) {
        // A broken __tostring must not kill print(): show an error instead.
        lua_pop(L, 1);
        lua_pushfstring(L, "(error converting to string)");
    }
    return lua_tostring(L, -1);
}

/**
 * @brief `print(...)`, redirected: formats every argument and sends one line.
 *
 * Mirrors the standard library implementation: arguments are converted with
 * `tostring()` (so tables, numbers and userdata print the same way) and separated
 * by tabs.
 */
static int l_console_print(lua_State* L) {
    const int n = lua_gettop(L);

    // The line goes out through lua_console_write() at the first newline, so building
    // it incrementally in a C buffer keeps it in one call and one packet.
    char text[CONSOLE_LINE_MAX];
    size_t length = 0;

    for (int i = 1; i <= n; i++) {
        const char* s = console_to_string(L, i);
        const size_t len = s != NULL ? strlen(s) : 0;

        if (i > 1 && length < sizeof(text)) text[length++] = '\t';
        for (size_t k = 0; k < len && length < sizeof(text) - 1; k++) text[length++] = s[k];
        lua_pop(L, 1);  // the converted string
    }

    text[length++] = '\n';
    lua_console_write(FripuckProtocol_Commands_Stream_Stdout, text, length);

    return 0;
}

void lua_console_install(lua_State* L) {
    lua_pushcfunction(L, l_console_print);
    lua_setglobal(L, "print");
    ESP_LOGI(TAG, "Lua output redirected to the host (print and runtime errors).");
}
