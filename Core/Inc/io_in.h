/* io_in.h - external inputs: proximity sensors, E-stop, power / sound buttons (2026-12-04) */
#ifndef IO_IN_H
#define IO_IN_H

#include <stdint.h>

void     IoIn_Init(void);
void     IoIn_Poll(void);                 /* main loop, every 10 ms tick */
void     IoIn_Print(const char *why);     /* one [IO] line now */
void     IoIn_ConsoleCmd(char *args);     /* console 'e' */
uint32_t IoIn_Bits(void);                 /* debounced levels, bit i = input i */
uint8_t  IoIn_EstopActive(void);          /* 1 while the E-stop (PB3) is held */
void     IoIn_EstopBlocked(void);         /* a motion command was forced to 0 */

#endif /* IO_IN_H */
