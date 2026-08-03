#ifndef COMMON_LOG_H
#define COMMON_LOG_H

#include <stdint.h>

typedef enum {
    LOG_LEVEL_ERROR = 0,
    LOG_LEVEL_WARN,
    LOG_LEVEL_INFO,
    LOG_LEVEL_DEBUG
} log_level_t;

void log_init(void);
void log_set_level(log_level_t level);

void log_printf(log_level_t level, const char *module,
                const char *format, ...);

void log_process(void);
uint32_t log_get_dropped_count(void);

#define LOG_ERROR(module, ...) \
    log_printf(LOG_LEVEL_ERROR, module, __VA_ARGS__)

#define LOG_WARN(module, ...) \
    log_printf(LOG_LEVEL_WARN, module, __VA_ARGS__)

#define LOG_INFO(module, ...) \
    log_printf(LOG_LEVEL_INFO, module, __VA_ARGS__)

#if defined(ENABLE_DEBUG_LOG)
#define LOG_DEBUG(module, ...) \
    log_printf(LOG_LEVEL_DEBUG, module, __VA_ARGS__)
#else
#define LOG_DEBUG(module, ...) ((void)0)
#endif

#endif
