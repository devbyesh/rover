#ifndef MACROS_H
#define MACROS_H

#define CRITICAL_SECTION(mutex, code_block)      \
    do                                           \
    {                                            \
        if (xSemaphoreTake(mutex, 15) == pdTRUE) \
        {                                        \
            code_block                           \
                xSemaphoreGive(mutex);           \
        }                                        \
    } while (0)

#endif