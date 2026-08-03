#include "common/log.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>

#include "platform/log_uart_backend.h"

#define LOG_LINE_BUFFER_SIZE 192U

static log_level_t s_log_level;

/* The application may provide this hook from an existing monotonic time
 * source. The weak default keeps the common logger independent of robot
 * control state and avoids adding a timer solely for logging. */
__attribute__((weak)) uint32_t log_platform_timestamp_ms(void)
{
    return 0U;
}

static const char *level_name(log_level_t level)
{
    switch (level) {
    case LOG_LEVEL_ERROR: return "ERROR";
    case LOG_LEVEL_WARN:  return "WARN";
    case LOG_LEVEL_INFO:  return "INFO";
    case LOG_LEVEL_DEBUG: return "DEBUG";
    default:              return "";
    }
}

void log_init(void)
{
    s_log_level = LOG_LEVEL_INFO;
    log_uart_backend_init();
}

void log_set_level(log_level_t level)
{
    if ((level >= LOG_LEVEL_ERROR) && (level <= LOG_LEVEL_DEBUG)) {
        s_log_level = level;
    }
}

void log_printf(log_level_t level, const char *module,
                const char *format, ...)
{
    char line[LOG_LINE_BUFFER_SIZE];
    const char *name;
    int prefix_result;
    int message_result;
    size_t prefix_length;
    size_t message_capacity;
    size_t message_length;
    size_t line_length;
    bool truncated;
    va_list arguments;

    if ((level < LOG_LEVEL_ERROR) || (level > LOG_LEVEL_DEBUG) ||
        (level > s_log_level)) {
        return;
    }
    if ((module == NULL) || (module[0] == '\0') ||
        (format == NULL) || (format[0] == '\0')) {
        return;
    }

    name = level_name(level);
    prefix_result = snprintf(line, sizeof(line),
        "[%08lu ms][%-5s][%-7.7s] ",
        (unsigned long)log_platform_timestamp_ms(), name, module);
    if ((prefix_result < 0) ||
        ((size_t)prefix_result >= sizeof(line))) {
        return;
    }

    prefix_length = (size_t)prefix_result;
    if (prefix_length > (sizeof(line) - 3U)) {
        return;
    }
    message_capacity = sizeof(line) - prefix_length - 2U;
    if (message_capacity == 0U) {
        return;
    }

    va_start(arguments, format);
    message_result = vsnprintf(&line[prefix_length], message_capacity,
                               format, arguments);
    va_end(arguments);
    if (message_result < 0) {
        return;
    }

    truncated = (size_t)message_result >= message_capacity;
    message_length = truncated ? (message_capacity - 1U) :
                                 (size_t)message_result;
    if (truncated && (message_length >= 3U)) {
        line[prefix_length + message_length - 3U] = '.';
        line[prefix_length + message_length - 2U] = '.';
        line[prefix_length + message_length - 1U] = '.';
    }

    line_length = prefix_length + message_length;
    line[line_length++] = '\r';
    line[line_length++] = '\n';
    line[line_length] = '\0';

    (void)log_uart_backend_enqueue((const uint8_t *)line,
                                   (uint16_t)line_length);
}

void log_process(void)
{
    log_uart_backend_process();
}

uint32_t log_get_dropped_count(void)
{
    return log_uart_backend_get_dropped_count();
}
