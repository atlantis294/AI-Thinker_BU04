#include "main.h"
#include "deca_device_api.h"

extern SPI_HandleTypeDef hspi1;

#define DW_CS_Pin       GPIO_PIN_4
#define DW_CS_GPIO_Port GPIOA

int writetospi(uint16_t headerLength, const uint8_t *headerBuffer, uint16_t bodylength, const uint8_t *bodyBuffer)
{
  HAL_GPIO_WritePin(DW_CS_GPIO_Port, DW_CS_Pin, GPIO_PIN_RESET);
  if (headerLength > 0) {
    HAL_SPI_Transmit(&hspi1, (uint8_t*)headerBuffer, headerLength, 100);
  }
  if (bodylength > 0) {
    HAL_SPI_Transmit(&hspi1, (uint8_t*)bodyBuffer, bodylength, 100);
  }
  HAL_GPIO_WritePin(DW_CS_GPIO_Port, DW_CS_Pin, GPIO_PIN_SET);
  return 0;
}

int readfromspi(uint16_t headerLength, uint8_t *headerBuffer, uint16_t readlength, uint8_t *readBuffer)
{
  HAL_GPIO_WritePin(DW_CS_GPIO_Port, DW_CS_Pin, GPIO_PIN_RESET);
  if (headerLength > 0) {
    HAL_SPI_Transmit(&hspi1, headerBuffer, headerLength, 100);
  }
  if (readlength > 0) {
    HAL_SPI_Receive(&hspi1, readBuffer, readlength, 100);
  }
  HAL_GPIO_WritePin(DW_CS_GPIO_Port, DW_CS_Pin, GPIO_PIN_SET);
  return 0;
}

void wakeup_device_with_io(void)
{
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
  HAL_Delay(2);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
}

void deca_sleep(unsigned int time_ms)
{
  HAL_Delay(time_ms);
}

void deca_usleep(unsigned long time_us)
{
  for (volatile unsigned long i = 0; i < time_us * 8; i++);
}

decaIrqStatus_t decamutexon(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return (decaIrqStatus_t)primask;
}

void decamutexoff(decaIrqStatus_t s)
{
  if (!s) {
    __enable_irq();
  }
}

void Sleep(unsigned int time_ms)
{
  HAL_Delay(time_ms);
}

void _dbg_printf(const char *fmt, ...)
{
  (void)fmt;
}
