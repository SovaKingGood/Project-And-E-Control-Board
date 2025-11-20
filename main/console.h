#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// Start the serial console task which handles input and commands
void console_start(void);

// Console command handler (weak - can be overridden)
void console_handle_command(const char *cmd);

// Debug state functions (moved from debug_state.h)
bool is_fft_debug_enabled(void);
bool is_espnow_send_debug_enabled(void);
void set_fft_debug_enabled(bool enabled);
void set_espnow_send_debug_enabled(bool enabled);
bool is_espnow_receive_debug_enabled(void);
void set_espnow_receive_debug_enabled(bool enabled);

#ifdef __cplusplus
}
#endif


