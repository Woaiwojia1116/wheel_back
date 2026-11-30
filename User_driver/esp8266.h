#ifndef __ESP8266_H
#define __ESP8266_H

#include "main.h"
#include "usart.h"

void esp8266_start(void);
uint16_t sts3032_receive_date(void);
void esp8266_receive(void);

#endif
