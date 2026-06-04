#include "app.h"
#include "kernel_cfg.h"
#include <t_syslog.h>

#include "Orchestrator.hpp"

namespace  {

kait::Orchestrator g_orchestrator;

}

void main_task(intptr_t unused) {
  g_orchestrator.start();
  sta_cyc(TEST_TASK_CYC);
  ext_tsk();
}

void test_task(intptr_t unused) {
  g_orchestrator.update();
}
