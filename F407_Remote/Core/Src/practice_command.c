#include "practice_command.h"
#include "practice_settings.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

static bool parse_number(const char *text, float limit, float *result)
{
    const bool negative = *text == '-';
    if (*text == '-' || *text == '+') {
        ++text;
    }

    uint32_t whole = 0;
    uint32_t fraction = 0;
    uint32_t scale = 1;
    bool has_digit = false;
    while (*text >= '0' && *text <= '9') {
        has_digit = true;
        whole = whole * 10u + (uint32_t)(*text++ - '0');
        if (whole > (uint32_t)limit) {
            return false;
        }
    }
    if (*text == '.') {
        ++text;
        while (*text >= '0' && *text <= '9') {
            if (scale >= 10000u) {
                return false;
            }
            has_digit = true;
            fraction = fraction * 10u + (uint32_t)(*text++ - '0');
            scale *= 10u;
        }
    }
    if (!has_digit || *text != '\0' || (whole == (uint32_t)limit && fraction != 0u)) {
        return false;
    }
    const float value = (float)whole + (float)fraction / (float)scale;
    *result = negative ? -value : value;
    return true;
}

practice_command_t practice_parse_command(const char *line)
{
    practice_command_t command = {0};
    if (strcmp(line, "STOP") == 0) {
        command.kind = COMMAND_STOP;
    } else if (strcmp(line, "GET") == 0) {
        command.kind = COMMAND_GET;
    } else if (strcmp(line, "TEST") == 0) {
        command.kind = COMMAND_TEST;
    } else if (strcmp(line, "ZERO") == 0) {
        command.kind = COMMAND_ZERO;
    } else if (strncmp(line, "SPD=", 4) == 0 &&
               parse_number(line + 4, MAX_OUTPUT_RPM, &command.target)) {
        command.kind = COMMAND_SPEED;
    } else if (strncmp(line, "POS=", 4) == 0 &&
               parse_number(line + 4, MAX_POSITION_DEG, &command.target)) {
        command.kind = COMMAND_POSITION;
    }
    return command;
}
