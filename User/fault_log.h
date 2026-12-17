#ifndef FAULT_LOG_H
#define FAULT_LOG_H
#include <stdint.h>
void Fault_Boot(uint32_t reset);
void Fault_Scan(void);
void Fault_Switch(void);
void Fault_Irq(uint32_t entering);
#endif
