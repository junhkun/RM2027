#ifndef PRACTICE_COMMAND_H
#define PRACTICE_COMMAND_H

typedef enum {
    COMMAND_INVALID, COMMAND_STOP, COMMAND_GET, COMMAND_SPEED, COMMAND_TEST, COMMAND_POSITION,
    COMMAND_ZERO
} command_kind_t;

typedef struct {
    command_kind_t kind;
    float target;
} practice_command_t;

practice_command_t practice_parse_command(const char *line);

#endif
