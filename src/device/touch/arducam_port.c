#include "hal_data.h"
#include <stdarg.h>
#include "arducam.h"

fsp_err_t i2c_cam_cb_wait(void);

#define I2C_TRANSFER_COMPLETE    (1 << 0)
#define I2C_TRANSFER_ABORT       (1 << 1)

#if (BSP_CFG_RTOS == 2)
 #define I2C_TIMEOUT_MS          (1000 / portTICK_PERIOD_MS)
#else
 #define I2C_TIMEOUT_MS          (0xFFFFFFFFULL)
#endif

volatile i2c_master_event_t g_i2c_event;

/* Called from touch i2c isr routine */
void g_i2c_master1_cb (i2c_master_callback_args_t * p_args)
{
#if (BSP_CFG_RTOS == 2)
    BaseType_t xHigherPriorityTaskWoken;
    BaseType_t xResult = pdFAIL;

    /* xHigherPriorityTaskWoken must be initialised to pdFALSE. */
    xHigherPriorityTaskWoken = pdFALSE;

    if ((I2C_MASTER_EVENT_TX_COMPLETE == p_args->event) || (I2C_MASTER_EVENT_RX_COMPLETE == p_args->event))
    {
        xResult = xEventGroupSetBitsFromISR(g_i2c_event_group, I2C_TRANSFER_COMPLETE, &xHigherPriorityTaskWoken);
    }
    else if (I2C_MASTER_EVENT_ABORTED == p_args->event)
    {
        xResult = xEventGroupSetBitsFromISR(g_i2c_event_group, I2C_TRANSFER_ABORT, &xHigherPriorityTaskWoken);
    }
    else
    {
        // should never get here.
    }

    /* Was the message posted successfully? */
    if (pdFAIL != xResult)
    {
        /* If xHigherPriorityTaskWoken is now set to pdTRUE then a context
         * switch should be requested.  The macro used is port specific and will
         * be either portYIELD_FROM_ISR() or portEND_SWITCHING_ISR() - refer to
         * the documentation page for the port being used. */
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
#else
    if (NULL != p_args)
    {
        g_i2c_event = p_args->event;
    }
#endif
}

fsp_err_t i2c_cam_cb_wait (void)
{
#if (BSP_CFG_RTOS == 2)
    fsp_err_t   ret = FSP_SUCCESS;
    EventBits_t uxBits;

    uxBits = xEventGroupWaitBits(g_i2c_event_group,
                                 I2C_TRANSFER_COMPLETE | I2C_TRANSFER_ABORT,
                                 pdTRUE,  // Clearbits before returning
                                 pdFALSE, // either bit will do
                                 I2C_TIMEOUT_MS);

    if ((I2C_TRANSFER_COMPLETE & uxBits) == I2C_TRANSFER_COMPLETE)
    {
        ret = FSP_SUCCESS;
    }
    else if ((I2C_TRANSFER_ABORT & uxBits) == I2C_TRANSFER_ABORT)
    {
        ret = FSP_ERR_ABORTED;
    }
    else
    {
        /* xEventGroupWaitBits() returned because of timeout */
        ret = FSP_ERR_TIMEOUT;
    }

    return ret;
#else
    uint32_t timeout = I2C_TIMEOUT_MS;
    do
    {
        --timeout;
        if (0 == timeout)
        {
            return FSP_ERR_TIMEOUT;
        }
    } while (g_i2c_event == 0);

    if (g_i2c_event != I2C_MASTER_EVENT_ABORTED)
    {
        g_i2c_event = (i2c_master_event_t) 0; // Make sure this is always Reset before return
        return FSP_SUCCESS;
    }

    g_i2c_event = (i2c_master_event_t) 0;     // Make sure this is always Reset before return

    return FSP_ERR_TRANSFER_ABORTED;
#endif
}

fsp_err_t wrSensorReg16_8 (i2c_master_ctrl_t * p_api_ctrl, uint16_t regID, uint8_t regDat)
{
    fsp_err_t err;

    uint8_t data[3] = {(uint8_t) (regID >> 8), (uint8_t) regID, regDat};

    err = R_RIIC_MASTER_Write(p_api_ctrl, data, 3, false);
    if (FSP_SUCCESS == err)
    {
        err = i2c_cam_cb_wait();
    }

    return err;
}

fsp_err_t rdSensorReg16_8 (i2c_master_ctrl_t * p_api_ctrl, uint16_t regID, uint8_t * regDat)
{
    fsp_err_t err;

    uint8_t data[2] = {(uint8_t) (regID >> 8), (uint8_t) regID};

    err = R_RIIC_MASTER_Write(p_api_ctrl, data, 2, true);
    if (FSP_SUCCESS == err)
    {
        err = i2c_cam_cb_wait();
        if (FSP_SUCCESS == err)
        {
            err = R_RIIC_MASTER_Read(p_api_ctrl, regDat, 1, false);
            if (FSP_SUCCESS == err)
            {
                err = i2c_cam_cb_wait();
            }
        }
    }

    return err;
}

fsp_err_t rdSensorReg16_Multi (i2c_master_ctrl_t * p_api_ctrl, uint16_t regID, uint8_t * regDat, uint32_t len)
{
    fsp_err_t err;

    uint8_t data[2] = {(uint8_t) (regID >> 8), (uint8_t) regID};

    err = R_RIIC_MASTER_Write(p_api_ctrl, data, 2, true);
    if (FSP_SUCCESS == err)
    {
        err = i2c_cam_cb_wait();
        if (FSP_SUCCESS == err)
        {
            err = R_RIIC_MASTER_Read(p_api_ctrl, regDat, len, false);
            if (FSP_SUCCESS == err)
            {
                err = i2c_cam_cb_wait();
            }
        }
    }

    return err;
}
