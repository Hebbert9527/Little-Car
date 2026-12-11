/**
  ******************************************************************************
  * @file    stm32f4xx_it.c
  * @brief   Cortex-M4 exception handlers (FreeRTOS provides SVC/PendSV/SysTick).
  ******************************************************************************
  */

#include "main.h"
#include "stm32f4xx_it.h"
#include "w4_rtos.h"

void NMI_Handler(void)
{
    W4Rtos_Fatal(0x110U, 0U);
    while (1) {
    }
}

void HardFault_Handler(void)
{
    W4Rtos_Fatal(0x111U, SCB->CFSR);
    while (1) {
    }
}

void MemManage_Handler(void)
{
    W4Rtos_Fatal(0x112U, SCB->CFSR);
    while (1) {
    }
}

void BusFault_Handler(void)
{
    W4Rtos_Fatal(0x113U, SCB->CFSR);
    while (1) {
    }
}

void UsageFault_Handler(void)
{
    W4Rtos_Fatal(0x114U, SCB->CFSR);
    while (1) {
    }
}

void DebugMon_Handler(void)
{
}
