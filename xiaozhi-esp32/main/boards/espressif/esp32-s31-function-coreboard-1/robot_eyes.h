#pragma once
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef enum {
    EYES_STARTING, EYES_IDLE, EYES_CONNECTING,
    EYES_LISTENING, EYES_THINKING, EYES_SPEAKING
} robot_eyes_state_t;
void robot_eyes_start(void);
void robot_eyes_set_state(robot_eyes_state_t mode);
void robot_eyes_mark_thinking(void);
bool robot_eyes_set_emotion(const char *name);
#ifdef __cplusplus
}
#endif
