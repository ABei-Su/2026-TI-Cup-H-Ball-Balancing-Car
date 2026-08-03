#include "app/app.h"
#include "ti_msp_dl_config.h"

int main(void)
{
    uint32_t reset_cause = (uint32_t)DL_SYSCTL_getResetCause();

    SYSCFG_DL_init();
    app_init(reset_cause);

    while (1) {
        app_process();
    }
}
