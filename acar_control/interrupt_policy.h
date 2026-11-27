#ifndef ACAR_INTERRUPT_POLICY_H
#define ACAR_INTERRUPT_POLICY_H

/* HAL_Init selects NVIC_PRIORITYGROUP_4: these are preemption priorities.
 * LiDAR reception must remain runnable while control/shared UART state is
 * protected. Lower numerical values represent higher urgency. */
#define ACAR_LIDAR_UART_IRQ_PRIORITY 5U
#define ACAR_CONTROL_IRQ_CEILING 6U

#if ACAR_LIDAR_UART_IRQ_PRIORITY >= ACAR_CONTROL_IRQ_CEILING
#error "LiDAR UART must preempt the control interrupt ceiling"
#endif

#endif
