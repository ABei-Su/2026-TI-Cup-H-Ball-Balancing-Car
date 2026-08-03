#include "app/app.h"
#include "ti_msp_dl_config.h"

int main(void)
{
    SYSCFG_DL_init();
    app_init();

    while (1) {
        app_process();
        __WFI();
    }
}
