#ifndef DEBUG_CDC_H
#define DEBUG_CDC_H

/*
 * Development-only printf over the Blackpill's USB port (USB CDC).
 * Enabled only with -DDEBUG_CDC (pio env "debug"); otherwise every call
 * compiles to nothing, so it can stay in the code.
 *
 * Never blocks for long: if the host has not opened the port, or the previous
 * line is still being sent after 20 ms, the line is dropped.
 */
#ifdef DEBUG_CDC
void debug_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
#else
static inline void debug_printf(const char *fmt, ...) { (void)fmt; }
#endif

#endif /* DEBUG_CDC_H */
