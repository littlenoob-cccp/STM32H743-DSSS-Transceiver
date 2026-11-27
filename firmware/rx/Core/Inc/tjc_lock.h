#ifndef TJC_LOCK_H
#define TJC_LOCK_H

#include <stdbool.h>

void TJC_LockInit(void);
void TJC_LockService(bool carrier_locked, bool code_locked);

#endif
