#ifndef FAULT_MANAGER_H
#define FAULT_MANAGER_H

#include <stdbool.h>

#include "config/robot_types.h"

void fault_manager_init(void);
void fault_manager_raise(robot_fault_t fault);
bool fault_manager_clear(void);
robot_fault_t fault_manager_get(void);
bool fault_manager_has_fault(void);

#endif
