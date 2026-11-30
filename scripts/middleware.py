"""Select STM32CubeF4's FreeRTOS Cortex-M4F port."""

Import("env")

from os.path import join

framework_dir = env.PioPlatform().get_package_dir("framework-stm32cubef4")
if not framework_dir:
    raise RuntimeError("framework-stm32cubef4 package was not found")

freertos_dir = join(framework_dir, "Middlewares", "Third_Party", "FreeRTOS", "Source")

env.Append(
    CPPPATH=[
        join(freertos_dir, "include"),
        join(freertos_dir, "portable", "GCC", "ARM_CM4F"),
    ]
)
env.Append(LINKFLAGS=["-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"])

env.BuildSources(
    join("$BUILD_DIR", "FreeRTOS"),
    freertos_dir,
    src_filter=[
        "+<*.c>",
        "+<portable/GCC/ARM_CM4F/port.c>",
        "+<portable/MemMang/heap_4.c>",
    ],
)
