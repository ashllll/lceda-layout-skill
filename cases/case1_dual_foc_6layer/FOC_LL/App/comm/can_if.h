#ifndef CAN_IF_H
#define CAN_IF_H

#include <stdbool.h>

void CanIf_Init(void);
bool CanIf_ApplyConfig(void);
void CanIf_Poll(void);

#endif
