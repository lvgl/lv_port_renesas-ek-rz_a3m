#include "board_init.h"

#include "lvgl.h"
#include "port/lv_port_indev.h"
#include "common_data.h"
#include "LVGL_thread.h"
#include "touch_GT911.h"
#include "ili9881.h"

#if (BSP_CFG_RTOS == 0)
volatile uint8_t g_mipi_flag;
#endif

void mipi_dsi0_callback (mipi_dsi_callback_args_t * p_args)
{
#if (BSP_CFG_RTOS == 2)
    BaseType_t xHigherPriorityTaskWoken;
    BaseType_t xResult;
#endif

    if (p_args->event == MIPI_DSI_EVENT_SEQUENCE_0)
    {
#if (BSP_CFG_RTOS == 2)
        if ((p_args->tx_status & MIPI_DSI_SEQUENCE_STATUS_DESCRIPTORS_FINISHED) ==
            MIPI_DSI_SEQUENCE_STATUS_DESCRIPTORS_FINISHED)
        {
            xResult = xSemaphoreGiveFromISR(g_mipi_binary_semaphore, &xHigherPriorityTaskWoken);
            if (pdFAIL != xResult)
            {
                portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
            }
        }

#else
        g_mipi_flag = 1;
#endif
    }
    else
    {
        // do nothing
    }
}

void board_init (void)
{
    fsp_err_t err;

    err = RM_LVGL_PORT_Open(&g_lvgl_port_ctrl, &g_lvgl_port_cfg);
    if (FSP_SUCCESS != err)
    {
        __BKPT(0);
    }

    /* MIPI-DSI setup */
    R_MIPI_DSI_B_Open(g_mipi_dsi0.p_ctrl, g_mipi_dsi0.p_cfg);
    ili9881_init(g_mipi_dsi0.p_ctrl);
    R_MIPI_DSI_B_Start(g_mipi_dsi0.p_ctrl);

    lv_display_set_default(g_lvgl_port_ctrl.p_lv_display);

    lv_port_indev_init();
}
