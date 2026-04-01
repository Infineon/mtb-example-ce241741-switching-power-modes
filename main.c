/*******************************************************************************
* File Name:   main.c
*
* Description: This is the source code for MCU switching between power modes 
*              application for ModusToolbox, and demonstrates how to transition
*              MCU to the following power states:
*              - Power states - Active / Sleep / Deep Sleep / Hibernate
*
* Related Document: See README.md
*
*
*******************************************************************************
 * (c) 2025, Infineon Technologies AG, or an affiliate of Infineon
 * Technologies AG. All rights reserved.
 * This software, associated documentation and materials ("Software") is
 * owned by Infineon Technologies AG or one of its affiliates ("Infineon")
 * and is protected by and subject to worldwide patent protection, worldwide
 * copyright laws, and international treaty provisions. Therefore, you may use
 * this Software only as provided in the license agreement accompanying the
 * software package from which you obtained this Software. If no license
 * agreement applies, then any use, reproduction, modification, translation, or
 * compilation of this Software is prohibited without the express written
 * permission of Infineon.
 *
 * Disclaimer: UNLESS OTHERWISE EXPRESSLY AGREED WITH INFINEON, THIS SOFTWARE
 * IS PROVIDED AS-IS, WITH NO WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
 * INCLUDING, BUT NOT LIMITED TO, ALL WARRANTIES OF NON-INFRINGEMENT OF
 * THIRD-PARTY RIGHTS AND IMPLIED WARRANTIES SUCH AS WARRANTIES OF FITNESS FOR A
 * SPECIFIC USE/PURPOSE OR MERCHANTABILITY.
 * Infineon reserves the right to make changes to the Software without notice.
 * You are responsible for properly designing, programming, and testing the
 * functionality and safety of your intended application of the Software, as
 * well as complying with any legal requirements related to its use. Infineon
 * does not guarantee that the Software will be free from intrusion, data theft
 * or loss, or other breaches ("Security Breaches"), and Infineon shall have
 * no liability arising out of any Security Breaches. Unless otherwise
 * explicitly approved by Infineon, the Software may not be used in any
 * application where a failure of the Product or any consequences of the use
 * thereof can reasonably be expected to result in personal injury.
*******************************************************************************/

/*******************************************************************************
* Header Files
*******************************************************************************/
#include "cybsp.h"
#include "cy_pdl.h"
#include "mtb_hal.h"
#include "cy_retarget_io.h"

/******************************************************************************
* Macros
*******************************************************************************/
/* Assign the user button GPIO interrupt number and priority */
#if defined(CY_DEVICE_XMC5000)
 #define GPIO_IRQ_NUM           (NvicMux0_IRQn)
 #define GPIO_INTR_NUM          (((GPIO_IRQ_NUM << CY_SYSINT_INTRSRC_MUXIRQ_SHIFT) | CYBSP_USER_BTN_IRQ))
 #define GPIO_INTR_PRIORITY     (3u)
#endif

/* Constants to define LONG and SHORT presses on User Button (x10 = ms) */
#define QUICK_PRESS_COUNT       2u      /* 20 ms < press < 200 ms */
#define SHORT_PRESS_COUNT       20u     /* 200 ms < press < 2 sec */
#define LONG_PRESS_COUNT        200u    /* press > 2 sec */

/* PWM LED frequency and duty cycles constants (in 10 KHz) */
#define PWM_FREQ_PERIOD         9999
#define PWM_FREQ_DUTY_CYCLE     4999
#define PWM_DIM_PERIOD          9
#define PWM_DIM_DUTY_CYCLE      1

/* Glitch delays */
#define SHORT_GLITCH_DELAY_MS   10u     /* in ms */
#define LONG_GLITCH_DELAY_MS    200u    /* in ms */

/* User button press delay*/
#define USER_BTN_PRESS_DELAY    10u     /* in ms */

/* Switch event definition */
typedef enum
{
    SWITCH_NO_EVENT     = 0u,
    SWITCH_QUICK_PRESS  = 1u,
    SWITCH_SHORT_PRESS  = 2u,
    SWITCH_LONG_PRESS   = 3u,
} en_switch_event_t;

/* Hibernate mode time definition: about 5 seconds */
#define HIBERNATE_MODE_TIME     (160000u)

/*******************************************************************************
* Function Prototypes
*******************************************************************************/
/* Get user button event */
en_switch_event_t get_switch_event(void);

/* GPIO interrupt handler */
void gpio_interrupt_handler(void);

/* Initialize WDT */
void initialize_wdt(void);

/* PWM Sleep mode callback */
cy_en_syspm_status_t pwm_sleep_callback(cy_stc_syspm_callback_params_t *callbackParams, cy_en_syspm_callback_mode_t mode);
/* PWM DeepSleep mode callback */
cy_en_syspm_status_t pwm_deepsleep_callback(cy_stc_syspm_callback_params_t *callbackParams, cy_en_syspm_callback_mode_t mode);
/* PWM Hibernate mode callback */
cy_en_syspm_status_t pwm_hibernate_callback(cy_stc_syspm_callback_params_t *callbackParams, cy_en_syspm_callback_mode_t mode);

/*******************************************************************************
* Global Variables
*******************************************************************************/
/* For the Retarget-IO (Debug UART) usage */
static cy_stc_scb_uart_context_t  DEBUG_UART_context;   /* Debug UART context */
static mtb_hal_uart_t DEBUG_UART_hal_obj;               /* Debug UART HAL object */

/* User button GPIO interrupt configuration */
const cy_stc_sysint_t gpioIntrCfg =
{
    .intrSrc = (cy_sysint_int_src_t)GPIO_INTR_NUM,
    .intrPriority = GPIO_INTR_PRIORITY
};

/* PWM callback parameter */
cy_stc_syspm_callback_params_t pwmCallbackParam = 
{
    NULL,
    NULL
};
/* PWM sleep callback configuration */
cy_stc_syspm_callback_t pwmSleepCallbackCfg =
{
    &pwm_sleep_callback,
    CY_SYSPM_SLEEP,
    CY_SYSPM_SKIP_CHECK_READY | CY_SYSPM_SKIP_CHECK_FAIL,
    &pwmCallbackParam,
    NULL,
    NULL,
    0
};
/* PWM sleep callback configuration */
cy_stc_syspm_callback_t pwmDeepSleepCallbackCfg =
{
    &pwm_deepsleep_callback,
    CY_SYSPM_DEEPSLEEP,
    CY_SYSPM_SKIP_CHECK_READY | CY_SYSPM_SKIP_CHECK_FAIL,
    &pwmCallbackParam,
    NULL,
    NULL,
    0
};
/* PWM sleep callback configuration */
cy_stc_syspm_callback_t pwmHibernateCallbackCfg =
{
    &pwm_hibernate_callback,
    CY_SYSPM_HIBERNATE,
    CY_SYSPM_SKIP_CHECK_READY | CY_SYSPM_SKIP_CHECK_FAIL,
    &pwmCallbackParam,
    NULL,
    NULL,
    0
};

/*******************************************************************************
* Function Definitions
*******************************************************************************/

/*******************************************************************************
* Function Name: main
*********************************************************************************
* Summary:
* This is the main function.
*
* Parameters:
*  void
*
* Return:
*  int
*
*******************************************************************************/
int main(void)
{
    cy_rslt_t result;

    /* Initialize the device and board peripherals */
    result = cybsp_init();
    /* Board init failed. Stop program execution */
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    /* Check the IO status. If current status is frozen, unfreeze the system. */
    if (Cy_SysPm_GetIoFreezeStatus())
    {
        /* Unfreeze the system */
        Cy_SysPm_IoUnfreeze();
    }

    /* Initialize the debug UART */
    result = Cy_SCB_UART_Init(DEBUG_UART_HW, &DEBUG_UART_config, &DEBUG_UART_context);
    /* UART init failed. Stop program execution */
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }
    Cy_SCB_UART_Enable(DEBUG_UART_HW);

    /* Setup the HAL UART */
    result = mtb_hal_uart_setup(&DEBUG_UART_hal_obj, &DEBUG_UART_hal_config, &DEBUG_UART_context, NULL);
    /* HAL UART init failed. Stop program execution */
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    /* Initialize retarget-io to use the debug UART port */
    result = cy_retarget_io_init(&DEBUG_UART_hal_obj);
    /* retarget-io init failed. Stop program execution */
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    /* Configure user button GPIO interrupt */
    Cy_SysInt_Init(&gpioIntrCfg, gpio_interrupt_handler);
    NVIC_ClearPendingIRQ(GPIO_IRQ_NUM);
    NVIC_EnableIRQ(GPIO_IRQ_NUM);

    /* Initialize the PWM to control LED brightness */
    if(CY_TCPWM_SUCCESS != Cy_TCPWM_PWM_Init(PWM_HW, PWM_NUM, &PWM_config))
    {
        CY_ASSERT(0);
    }
    Cy_TCPWM_PWM_Enable(PWM_HW, PWM_NUM);
    Cy_TCPWM_TriggerStart_Single(PWM_HW, PWM_NUM);

    /* Register PWM callbacks for Sleep/DeepSleep/Hibernate mode */
    Cy_SysPm_RegisterCallback(&pwmSleepCallbackCfg);
    Cy_SysPm_RegisterCallback(&pwmDeepSleepCallbackCfg);
    Cy_SysPm_RegisterCallback(&pwmHibernateCallbackCfg);

    /* \x1b[2J\x1b[;H - ANSI ESC sequence for clear screen */
    printf("\x1b[2J\x1b[;H");
    printf("********************************************************************************\r\n");
    printf("Switching between power modes\r\n");
    printf("********************************************************************************\r\n");
    printf("Quickly press the SW1 button to enter Sleep mode.\r\n");
    printf("Short press the SW1 button to enter DeepSleep mode.\r\n");
    printf("Long press the SW1 button to enter Hibernate mode.\r\n\r\n\r\n");

    /* Check the reset reason */
    if(CY_SYSLIB_RESET_HIB_WAKEUP == (Cy_SysLib_GetResetReason() & CY_SYSLIB_RESET_HIB_WAKEUP))
    {
        /* Wait a bit to avoid glitches from the button press */
        Cy_SysLib_Delay(LONG_GLITCH_DELAY_MS);
        /* The reset has occurred on a wakeup from Hibernate power mode */
        printf("Wake up from the Hibernate mode.\r\n");
    }
    Cy_SysLib_ClearResetReason();

    /* Enable global interrupts */
    __enable_irq();

    for(;;)
    {
        switch (get_switch_event())
        {
            case SWITCH_QUICK_PRESS:
                /* Print out the information, wait a bit to UART output */
                printf("Device entered into Sleep mode. Quickly press the SW1 button to return to Active mode.\r\n");
                Cy_SysLib_Delay(SHORT_GLITCH_DELAY_MS);

                /* Go to sleep */
                Cy_SysPm_CpuEnterSleep(CY_SYSPM_WAIT_FOR_INTERRUPT);

                printf("Wake up from the Sleep mode.\r\n\r\n");
                /* Wait a bit to avoid glitches from the button press */
                Cy_SysLib_Delay(LONG_GLITCH_DELAY_MS);
                break;
            
            case SWITCH_SHORT_PRESS:
                /* Print out the information, wait a bit to UART output */
                printf("Device entered into DeepSleep mode. Quickly press the SW1 button to return to Active mode.\r\n");
                Cy_SysLib_Delay(SHORT_GLITCH_DELAY_MS);

                /* Go to deep sleep */
                Cy_SysPm_CpuEnterDeepSleep(CY_SYSPM_WAIT_FOR_INTERRUPT);

                printf("Wake up from the DeepSleep mode.\r\n\r\n");
                /* Wait a bit to avoid glitches from the button press */
                Cy_SysLib_Delay(LONG_GLITCH_DELAY_MS);
                break;

            case SWITCH_LONG_PRESS:
                /* Print out the information, wait a bit to UART output */
                printf("Device entered into Hibernate mode. Automatically wake-up from Hibernate mode after 5 seconds, and then the MCU resets.\r\n");
                Cy_SysLib_Delay(SHORT_GLITCH_DELAY_MS);

                /*brief Releases the UART interface allowing it to be used for other purposes*/
                cy_retarget_io_deinit();

                /* Initialize WDT to wakeup MCU from Hibernate mode after 5 seconds */
                initialize_wdt();
                /* Configure wakeup source for Hibernate mode */
                Cy_SysPm_SetHibernateWakeupSource(CY_SYSPM_HIBERNATE_WDT);

                /* Go to Hibernate mode */
                Cy_SysPm_SystemEnterHibernate();
                break;

            default:
                break;
        }
    }
}

/*******************************************************************************
* Function Name: get_switch_event
****************************************************************************//**
* Summary:
*  Returns how the User button was pressed:
*  - SWITCH_NO_EVENT: No press 
*  - SWITCH_QUICK_PRESS: Very quick press
*  - SWITCH_SHORT_PRESS: Short press was detected
*  - SWITCH_LONG_PRESS: Long press was detected
*
* Return:
*  Switch event that occurred, if any. 
*
*******************************************************************************/
en_switch_event_t get_switch_event(void)
{
    en_switch_event_t event = SWITCH_NO_EVENT;
    uint32_t pressCount = 0;

    /* Check if User button is pressed */
    while (Cy_GPIO_Read(CYBSP_USER_BTN_PORT, CYBSP_USER_BTN_PIN) == CYBSP_BTN_PRESSED)
    {
        /* Wait for 10 ms */
        Cy_SysLib_Delay(SHORT_GLITCH_DELAY_MS);

        /* Increment counter. Each count represents 10 ms */
        pressCount++;
    }

    /* Check for how long the button was pressed */
    if (pressCount > LONG_PRESS_COUNT)
    {
        event = SWITCH_LONG_PRESS;
    }
    else if (pressCount > SHORT_PRESS_COUNT)
    {
        event = SWITCH_SHORT_PRESS;
    }
    else if (pressCount > QUICK_PRESS_COUNT)
    {
        event = SWITCH_QUICK_PRESS;
    }

    /* Add a delay to avoid glitches */
    Cy_SysLib_Delay(SHORT_GLITCH_DELAY_MS);

    return event;
}

/*******************************************************************************
* Function Name: gpio_interrupt_handler
********************************************************************************
* Summary:
* This is the interrupt handler function for the GPIO interrupt.
*
* Parameters:
*  none
*
*******************************************************************************/
void gpio_interrupt_handler(void)
{
    /* Clears the triggered pin interrupt */
    Cy_GPIO_ClearInterrupt(CYBSP_USER_BTN_PORT, CYBSP_USER_BTN_NUM);
}

/*******************************************************************************
* Function Name: InitializeWDT
********************************************************************************
* Summary:
* This function initializes the WDT block to wakeup MCU from Hibernate mode.
* WDT register must be configured under the condition of WDT register unlocked
* and disabled.
*
* Parameters:
*  void
*
* Return:
*  void
*
*******************************************************************************/
void initialize_wdt(void)
{
    /* Unlock WDT register before Initialize WDT */
    Cy_WDT_Unlock();

    /* Disable WDT before Initialize WDT */
    Cy_WDT_Disable();
    Cy_WDT_ResetCounter();
    /* Set each limit */
    Cy_WDT_SetLowerLimit(0);
    Cy_WDT_SetWarnLimit(HIBERNATE_MODE_TIME);
    Cy_WDT_SetUpperLimit(HIBERNATE_MODE_TIME);

    /* Set each action when the limit is violated */
    Cy_WDT_SetLowerAction(CY_WDT_LOW_UPPER_LIMIT_ACTION_NONE);
    Cy_WDT_SetUpperAction(CY_WDT_LOW_UPPER_LIMIT_ACTION_NONE);
    Cy_WDT_SetWarnAction(CY_WDT_WARN_ACTION_INT);
    Cy_WDT_SetHibernatePause(CY_WDT_DISABLE);

    /* Enable WDT */
    Cy_WDT_Enable();
    /* It takes up to three clk_lf cycles to enable WDT */
    while(Cy_WDT_IsEnabled() == false);

    Cy_WDT_Lock();
}

/*******************************************************************************
* Function Name: pwm_sleep_callback
********************************************************************************
* Summary:
*  Sleep callback implementation for the PWM block. It changes the blinking pattern
*  based on the power state and MCU state.
*
* Parameters:
*  callbackParams - The pointer to the callback parameters structure
*  mode  - Callback mode
*
* Return:
*  The SysPm callback status cy_en_syspm_status_t.
*
*******************************************************************************/
cy_en_syspm_status_t pwm_sleep_callback(cy_stc_syspm_callback_params_t *callbackParams, cy_en_syspm_callback_mode_t mode)
{
    (void)callbackParams;

    if(CY_SYSPM_BEFORE_TRANSITION == mode)
    {
        /* Before going to Sleep Mode, set PWM frequency to 1 KHz and duty cycle to 20% */
        Cy_TCPWM_PWM_SetPeriod1(PWM_HW, PWM_NUM, PWM_DIM_PERIOD);
        Cy_TCPWM_Counter_SetCompare0BufVal(PWM_HW, PWM_NUM, PWM_DIM_DUTY_CYCLE);
        /* Trigger swap using new period and compare values */
        Cy_TCPWM_TriggerCaptureOrSwap_Single(PWM_HW, PWM_NUM);
    }
    else if(CY_SYSPM_AFTER_TRANSITION == mode)
    {
        /* After waking up, set PWM frequency to 1 Hz and duty cycle to 50% */
        Cy_TCPWM_PWM_SetPeriod1(PWM_HW, PWM_NUM, PWM_FREQ_PERIOD);
        Cy_TCPWM_Counter_SetCompare0BufVal(PWM_HW, PWM_NUM, PWM_FREQ_DUTY_CYCLE);
        /* Trigger swap using new period and compare values */
        Cy_TCPWM_TriggerCaptureOrSwap_Single(PWM_HW, PWM_NUM);
    }

    return CY_SYSPM_SUCCESS;
}

/*******************************************************************************
* Function Name: pwm_deepsleep_callback
********************************************************************************
* Summary:
*  DeepSleep callback implementation for the PWM block.
*
* Parameters:
*  callbackParams - The pointer to the callback parameters structure
*  mode  - Callback mode
*
* Return:
*  The SysPm callback status cy_en_syspm_status_t.
*
*******************************************************************************/
cy_en_syspm_status_t pwm_deepsleep_callback(cy_stc_syspm_callback_params_t *callbackParams, cy_en_syspm_callback_mode_t mode)
{
    (void)callbackParams;

    if(CY_SYSPM_BEFORE_TRANSITION == mode)
    {
        /* Stop PWM before entering DeepSleep mode */
        Cy_TCPWM_TriggerStopOrKill_Single(PWM_HW, PWM_NUM);
    }
    else if(CY_SYSPM_AFTER_TRANSITION == mode)
    {
        /* Start PWM after wakeup from DeepSleep mode */
        Cy_TCPWM_TriggerReloadOrIndex_Single(PWM_HW, PWM_NUM);
    }

    return CY_SYSPM_SUCCESS;
}

/*******************************************************************************
* Function Name: pwm_hibernate_callback
********************************************************************************
* Summary:
*  Hibernate callback implementation for the PWM block.
*
* Parameters:
*  callbackParams - The pointer to the callback parameters structure
*  mode  - Callback mode
*
* Return:
*  the SysPm callback status cy_en_syspm_status_t.
*
*******************************************************************************/
cy_en_syspm_status_t pwm_hibernate_callback(cy_stc_syspm_callback_params_t *callbackParams, cy_en_syspm_callback_mode_t mode)
{
    (void)callbackParams;

    if(CY_SYSPM_BEFORE_TRANSITION == mode)
    {
        /* Disable PWM before entering Hibernate mode */
        Cy_TCPWM_PWM_Disable(PWM_HW, PWM_NUM);
    }

    return CY_SYSPM_SUCCESS;
}

/* [] END OF FILE */
