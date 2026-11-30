#include "button.h"

#include <stdbool.h>
#include "../../Core/board_config.h"
#include "../../Core/reg_gpio.h"

typedef struct {
    bool raw_pressed;
    bool stable_pressed;
    uint32_t changed_ms;
} DebounceState;

static DebounceState s_start_stop;
static DebounceState s_next;
static DebounceState s_mark;

static bool pressed(uint32_t pin)
{
    return !CBB_GPIO_Read(CBB_BUTTON_GPIO, pin);
}

static bool rising_press(DebounceState *state, bool raw, uint32_t now_ms)
{
    if (raw != state->raw_pressed) {
        state->raw_pressed = raw;
        state->changed_ms = now_ms;
    }
    if ((raw != state->stable_pressed) &&
        ((uint32_t)(now_ms - state->changed_ms) >= CBB_BUTTON_DEBOUNCE_MS)) {
        state->stable_pressed = raw;
        return raw;
    }
    return false;
}

void CBB_Button_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;
    CBB_GPIO_Mode(CBB_BUTTON_GPIO, CBB_BUTTON_START_STOP_PIN, 0U);
    CBB_GPIO_Mode(CBB_BUTTON_GPIO, CBB_BUTTON_NEXT_PIN, 0U);
    CBB_GPIO_Mode(CBB_BUTTON_GPIO, CBB_BUTTON_MARK_PIN, 0U);
    CBB_GPIO_Pull(CBB_BUTTON_GPIO, CBB_BUTTON_START_STOP_PIN, 1U);
    CBB_GPIO_Pull(CBB_BUTTON_GPIO, CBB_BUTTON_NEXT_PIN, 1U);
    CBB_GPIO_Pull(CBB_BUTTON_GPIO, CBB_BUTTON_MARK_PIN, 1U);
}

CBB_CommandType CBB_Button_Poll(uint32_t now_ms, CBB_SystemState state)
{
    if (rising_press(&s_start_stop,
                     pressed(CBB_BUTTON_START_STOP_PIN), now_ms)) {
        if (state == CBB_STATE_FAULT) return CBB_CMD_CLEAR_FAULT;
        if (state == CBB_STATE_ALARM) return CBB_CMD_SILENCE_ALARM;
        return (state == CBB_STATE_RECORDING) ?
               CBB_CMD_STOP_RECORDING : CBB_CMD_START_RECORDING;
    }
    if (rising_press(&s_next, pressed(CBB_BUTTON_NEXT_PIN), now_ms)) {
        return CBB_CMD_NEXT_SCREEN;
    }
    if (rising_press(&s_mark, pressed(CBB_BUTTON_MARK_PIN), now_ms)) {
        return CBB_CMD_MARK_EVENT;
    }
    return CBB_CMD_NONE;
}
