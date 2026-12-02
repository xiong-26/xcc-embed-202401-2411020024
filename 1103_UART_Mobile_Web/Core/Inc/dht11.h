#ifndef __DHT11_H
#define __DHT11_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* DHT11 acquisition state.
 * status: 0 = OK, 1 = no response, 2 = bad pulse width,
 *         3 = checksum error, 4 = timeout while CPU was halted (debug pause).
 * new_sample: set to 1 when a communication attempt finishes (OK or ERR);
 *             the main loop clears it after emitting ENV/ERR over USART1.
 */
typedef struct
{
  uint32_t attempts;
  uint32_t successes;
  uint32_t failures;
  uint32_t debug_timeouts;
  uint8_t  raw[5];
  uint8_t  valid;
  uint8_t  status;
  uint8_t  new_sample;
} DHT11_State;

extern volatile DHT11_State dht11;

void DHT11_Init(void);
void DHT11_Task(void);
void DHT11_EdgeIRQ(void);

#ifdef __cplusplus
}
#endif

#endif /* __DHT11_H */
