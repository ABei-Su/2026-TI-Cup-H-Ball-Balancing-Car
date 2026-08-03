#include "system/fault_manager.h"

static volatile robot_fault_t s_fault;

void fault_manager_init(void)
{
    s_fault = ROBOT_FAULT_NONE;
}

void fault_manager_raise(robot_fault_t fault)
{
    if ((fault != ROBOT_FAULT_NONE) && (s_fault == ROBOT_FAULT_NONE)) {
        s_fault = fault;
    }
}

bool fault_manager_clear(void)
{
    s_fault = ROBOT_FAULT_NONE;
    return true;
}

robot_fault_t fault_manager_get(void)
{
    return s_fault;
}

bool fault_manager_has_fault(void)
{
    return s_fault != ROBOT_FAULT_NONE;
}
