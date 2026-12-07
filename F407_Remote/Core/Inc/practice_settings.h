#ifndef PRACTICE_SETTINGS_H
#define PRACTICE_SETTINGS_H

#define CURRENT_LIMIT 16384
#define OPEN_LOOP_CURRENT 800
#define OVERSPEED_ROTOR_RPM 8000
#define MAX_OUTPUT_RPM 120.0f
#define MAX_POSITION_DEG 36000.0f
#define MOTOR_GEAR_RATIO (3591.0f / 187.0f)
#define STANDSTILL_ROTOR_RPM 60
#define STANDSTILL_MS 100u
#define KEY_DEBOUNCE_MS 20u
#define OPEN_LOOP_MS 1000u
#define REVERSE_WAIT_MS 2000u
#define TEST_STEP_MS 3000u
#define CONTROL_PERIOD_MS 1u
#define FEEDBACK_RECOVERY_MS 50u
#define REMOTE_TIMEOUT_MS 60u
#define REMOTE_DEADBAND 35
#define REMOTE_MAX_OUTPUT_RPM 150.0f

/* Commissioning defaults and accepted LinkScope ranges. */
#define SPEED_KP_DEFAULT 55.0f
#define SPEED_KI_DEFAULT 300.0f
#define SPEED_KP_MAX 200.0f
#define SPEED_KI_MAX 2000.0f
#define POSITION_KP 1.8f

#if CURRENT_LIMIT < 1 || CURRENT_LIMIT > 16384 || OPEN_LOOP_CURRENT < 1
#error Invalid C620 current setting
#endif
#if OVERSPEED_ROTOR_RPM <= STANDSTILL_ROTOR_RPM || OVERSPEED_ROTOR_RPM > 32767
#error Invalid rotor speed threshold
#endif
#if OPEN_LOOP_MS < 1 || OPEN_LOOP_MS > 1000
#error Open-loop current must last at most one second
#endif

#endif
