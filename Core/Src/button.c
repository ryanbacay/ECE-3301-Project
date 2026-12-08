#include "button.h"
#include "main.h"

#define BUTTON_DEBOUNCE_MS 25U
#define CALIBRATION_HOLD_MS 5000U

static volatile uint32_t edge_tick;
static uint32_t press_tick;
static uint8_t button_down;
static uint8_t hold_handled;

void Button_OnEdge(void)
{
    edge_tick = HAL_GetTick();
}

uint8_t Button_Update(void)
{
    uint8_t events = 0;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t now = HAL_GetTick();
    uint8_t down = HAL_GPIO_ReadPin(User_Button_GPIO_Port, User_Button_Pin) == GPIO_PIN_SET;
    if ((now - edge_tick) >= BUTTON_DEBOUNCE_MS && down != button_down) {
        button_down = down;
        if (down) {
            events |= BUTTON_EVENT_PRESS;
            press_tick = now;
        } else {
            hold_handled = 0;
        }
    }
    if (!primask) __enable_irq();
    if (button_down && !hold_handled && (HAL_GetTick() - press_tick) >= CALIBRATION_HOLD_MS) {
        hold_handled = 1;
        events |= BUTTON_EVENT_HOLD;
    }
    if (!button_down) hold_handled = 0;
    return events;
}
