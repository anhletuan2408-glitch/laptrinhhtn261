#ifndef CBB_OS_CONFIG_H
#define CBB_OS_CONFIG_H

#define CBB_STACK_SENSOR_WORDS    512U
#define CBB_STACK_LOGGER_WORDS    768U
#define CBB_STACK_HMI_WORDS       512U
#define CBB_STACK_MANAGER_WORDS   512U

#define CBB_PRIO_LOGGER           (tskIDLE_PRIORITY + 3U)
#define CBB_PRIO_SENSOR           (tskIDLE_PRIORITY + 3U)
#define CBB_PRIO_MANAGER          (tskIDLE_PRIORITY + 2U)
#define CBB_PRIO_HMI              (tskIDLE_PRIORITY + 1U)

#endif
