/* 偽の TOPPERS kernel.h。app.cpp をそのままPCでビルドするための最小限。 */
#pragma once
#include <stdint.h>

typedef int ER;
typedef int ID;
typedef int ER_UINT;
typedef unsigned int uint_t;
typedef uint32_t RELTIM;
#define E_OK 0

ER dly_tsk(RELTIM dlytim);
ER sta_cyc(ID cycid);
ER ext_tsk(void);
