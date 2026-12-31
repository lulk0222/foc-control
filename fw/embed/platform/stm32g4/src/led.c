#include "led.h"
#include "config.h"
#include "platform.h"

typedef struct
{
  GPIO_InitTypeDef heart_led;
  GPIO_TypeDef *port;
  uint32_t delay;
  uint16_t pin;

  uint8_t init_flag;
} heartbeat_t;

static heartbeat_t led_drv = {0};

int led_heartbit_init(GPIO_TypeDef *port, uint16_t pin, uint16_t delay_ms)
{
  heartbeat_t *drv = &led_drv;
  if (drv->init_flag)
  {
    return 1; // driver will be init later
  }
  drv->heart_led = (GPIO_InitTypeDef){.Pin = pin,
                                      .Mode = GPIO_MODE_OUTPUT_PP,
                                      .Speed = GPIO_SPEED_FREQ_HIGH,
                                      .Pull = GPIO_NOPULL};
  /*
   * Set rcc register only known port addr
   * GPIOA_BASE_offset = 0x0000
   * GPIOD_BASE_offset = 3
   * 0x1200/0x400 = 0x3
   * 1 << 3 = GPIOD for rcc
   */
  uintptr_t gpio_addr = (uintptr_t)port;
  if (!delay_ms || (gpio_addr < GPIOA_BASE) || (gpio_addr > GPIOG_BASE))
  {
    return -1; // error
  }
  uintptr_t addr_offset = gpio_addr - (uintptr_t)GPIOA_BASE;
  if ((addr_offset % 0x400UL) != 0)
  {
    return 0; // non-valid addres
  }
  uint32_t port_idx = (uint32_t)(addr_offset / 0x400UL);
  uint32_t clock_mask = RCC_AHB2ENR_GPIOAEN << port_idx;
  RCC->AHB2ENR |= clock_mask;
  volatile uint32_t temp =
      RCC->AHB2ENR; // read for write now data when we calc add set to rcc
  UNUSED(temp);
  drv->port = port;
  drv->pin = pin;
  drv->delay = delay_ms;
  drv->init_flag = 1;
  HAL_GPIO_Init(drv->port, &drv->heart_led);
  HAL_GPIO_WritePin(drv->port, drv->pin, (GPIO_PinState)(LED_ACTIVE_LEVEL ^ 1U));
  return 1;
}

int led_toggle(void)
{
  if (!led_drv.init_flag)
    return -1;

  HAL_GPIO_TogglePin(led_drv.port, led_drv.pin);
  return 1;
}

uint32_t led_get_delay(void)
{
  return led_drv.delay;
}

int set_delay_heatbeat(uint32_t del)
{
  if (!led_drv.init_flag || !del)
    return -1;

  led_drv.delay = del;
  return 1;
}
