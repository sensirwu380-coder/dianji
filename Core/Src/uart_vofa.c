#include "uart_vofa.h"
#include "motor.h"

extern UART_HandleTypeDef huart1;

static uint8_t uart_rx_byte = 0U;
static uint8_t uart_tx_buffer[48] = {0U};
static volatile uint8_t uart_tx_busy = 0U;

static uint16_t UART_AppendUint8ToBuffer(uint8_t *buffer, uint16_t index, uint8_t value)
{
  if (value >= 100U)
  {
    buffer[index++] = (uint8_t)('0' + (value / 100U));
    buffer[index++] = (uint8_t)('0' + ((value / 10U) % 10U));
    buffer[index++] = (uint8_t)('0' + (value % 10U));
  }
  else if (value >= 10U)
  {
    buffer[index++] = (uint8_t)('0' + (value / 10U));
    buffer[index++] = (uint8_t)('0' + (value % 10U));
  }
  else
  {
    buffer[index++] = (uint8_t)('0' + value);
  }

  return index;
}

static uint16_t UART_AppendUint16ToBuffer(uint8_t *buffer, uint16_t index, uint16_t value)
{
  uint16_t divisor = 10000U;
  uint8_t started = 0U;

  while (divisor > 0U)
  {
    uint8_t digit = (uint8_t)(value / divisor);

    if ((digit != 0U) || (started != 0U) || (divisor == 1U))
    {
      buffer[index++] = (uint8_t)('0' + digit);
      started = 1U;
    }

    value = (uint16_t)(value % divisor);
    divisor = (uint16_t)(divisor / 10U);
  }

  return index;
}

static uint16_t UART_AppendInt16ToBuffer(uint8_t *buffer, uint16_t index, int16_t value)
{
  uint16_t abs_value;

  if (value < 0)
  {
    buffer[index++] = '-';
    abs_value = (uint16_t)(-value);
  }
  else
  {
    abs_value = (uint16_t)value;
  }

  return UART_AppendUint16ToBuffer(buffer, index, abs_value);
}

static void UART_VOFA_StartReceiveDMA(void)
{
  if (HAL_UART_Receive_DMA(&huart1, &uart_rx_byte, 1U) != HAL_OK)
  {
    Error_Handler();
  }
}

static void UART_VOFA_ParseCommand(uint8_t command)
{
  switch (command)
  {
    case 'F':
    case 'f':
      Motor_SetDirection(&motor_a, MOTOR_DIR_FORWARD);
      Motor_SetDirection(&motor_b, MOTOR_DIR_FORWARD);
      break;

    case 'B':
    case 'b':
      Motor_SetDirection(&motor_a, MOTOR_DIR_BACKWARD);
      Motor_SetDirection(&motor_b, MOTOR_DIR_BACKWARD);
      break;

    case 'S':
    case 's':
      Motor_SetDirection(&motor_a, MOTOR_DIR_STOP);
      Motor_SetDirection(&motor_b, MOTOR_DIR_STOP);
      break;

    default:
      break;
  }
}

void UART_VOFA_Init(void)
{
  UART_VOFA_StartReceiveDMA();
}

void UART_SendByte(uint8_t data)
{
  if (HAL_UART_Transmit(&huart1, &data, 1U, HAL_MAX_DELAY) != HAL_OK)
  {
    Error_Handler();
  }
}

void UART_SendBuffer(const uint8_t *buffer, uint16_t length)
{
  uint16_t index;

  for (index = 0U; index < length; index++)
  {
    UART_SendByte(buffer[index]);
  }
}

void UART_SendString(const char *str)
{
  while (*str != '\0')
  {
    UART_SendByte((uint8_t)(*str));
    str++;
  }
}

void UART_SendUint8(uint8_t value)
{
  if (value >= 100U)
  {
    UART_SendByte((uint8_t)('0' + (value / 100U)));
    UART_SendByte((uint8_t)('0' + ((value / 10U) % 10U)));
    UART_SendByte((uint8_t)('0' + (value % 10U)));
    return;
  }

  if (value >= 10U)
  {
    UART_SendByte((uint8_t)('0' + (value / 10U)));
    UART_SendByte((uint8_t)('0' + (value % 10U)));
    return;
  }

  UART_SendByte((uint8_t)('0' + value));
}

void VOFA_SendFireWaterUint8(uint8_t value)
{
  uint16_t tx_length = 0U;

  if (uart_tx_busy != 0U)
  {
    return;
  }

  tx_length = UART_AppendUint8ToBuffer(uart_tx_buffer, tx_length, value);

  uart_tx_buffer[tx_length++] = '\r';
  uart_tx_buffer[tx_length++] = '\n';

  uart_tx_busy = 1U;
  if (HAL_UART_Transmit_DMA(&huart1, uart_tx_buffer, tx_length) != HAL_OK)
  {
    uart_tx_busy = 0U;
    Error_Handler();
  }
}

void VOFA_SendFireWaterFrame(int16_t encoder_value, int8_t direction_value, uint16_t duty_value)
{
  uint16_t tx_length = 0U;

  if (uart_tx_busy != 0U)
  {
    return;
  }

  tx_length = UART_AppendInt16ToBuffer(uart_tx_buffer, tx_length, encoder_value);
  uart_tx_buffer[tx_length++] = ',';

  if (direction_value < 0)
  {
    uart_tx_buffer[tx_length++] = '-';
    uart_tx_buffer[tx_length++] = '1';
  }
  else
  {
    tx_length = UART_AppendUint8ToBuffer(uart_tx_buffer, tx_length, (uint8_t)direction_value);
  }

  uart_tx_buffer[tx_length++] = ',';
  tx_length = UART_AppendUint16ToBuffer(uart_tx_buffer, tx_length, duty_value);

  uart_tx_buffer[tx_length++] = '\r';
  uart_tx_buffer[tx_length++] = '\n';

  uart_tx_busy = 1U;
  if (HAL_UART_Transmit_DMA(&huart1, uart_tx_buffer, tx_length) != HAL_OK)
  {
    uart_tx_busy = 0U;
    Error_Handler();
  }
}

void VOFA_SendDualMotorFrame(int16_t encoder_a_value, int8_t direction_a_value, uint16_t duty_a_value,
                             int16_t encoder_b_value, int8_t direction_b_value, uint16_t duty_b_value)
{
  uint16_t tx_length = 0U;

  if (uart_tx_busy != 0U)
  {
    return;
  }

  tx_length = UART_AppendInt16ToBuffer(uart_tx_buffer, tx_length, encoder_a_value);
  uart_tx_buffer[tx_length++] = ',';

  if (direction_a_value < 0)
  {
    uart_tx_buffer[tx_length++] = '-';
    uart_tx_buffer[tx_length++] = '1';
  }
  else
  {
    tx_length = UART_AppendUint8ToBuffer(uart_tx_buffer, tx_length, (uint8_t)direction_a_value);
  }

  uart_tx_buffer[tx_length++] = ',';
  tx_length = UART_AppendUint16ToBuffer(uart_tx_buffer, tx_length, duty_a_value);
  uart_tx_buffer[tx_length++] = ',';
  tx_length = UART_AppendInt16ToBuffer(uart_tx_buffer, tx_length, encoder_b_value);
  uart_tx_buffer[tx_length++] = ',';

  if (direction_b_value < 0)
  {
    uart_tx_buffer[tx_length++] = '-';
    uart_tx_buffer[tx_length++] = '1';
  }
  else
  {
    tx_length = UART_AppendUint8ToBuffer(uart_tx_buffer, tx_length, (uint8_t)direction_b_value);
  }

  uart_tx_buffer[tx_length++] = ',';
  tx_length = UART_AppendUint16ToBuffer(uart_tx_buffer, tx_length, duty_b_value);
  uart_tx_buffer[tx_length++] = '\r';
  uart_tx_buffer[tx_length++] = '\n';

  uart_tx_busy = 1U;
  if (HAL_UART_Transmit_DMA(&huart1, uart_tx_buffer, tx_length) != HAL_OK)
  {
    uart_tx_busy = 0U;
    Error_Handler();
  }
}

void VOFA_SendDualMotorSpeedFrame(int16_t target_a_value, int16_t actual_a_value, uint16_t duty_a_value,
                                  int16_t target_b_value, int16_t actual_b_value, uint16_t duty_b_value)
{
  uint16_t tx_length = 0U;

  if (uart_tx_busy != 0U)
  {
    return;
  }

  tx_length = UART_AppendInt16ToBuffer(uart_tx_buffer, tx_length, target_a_value);
  uart_tx_buffer[tx_length++] = ',';
  tx_length = UART_AppendInt16ToBuffer(uart_tx_buffer, tx_length, actual_a_value);
  uart_tx_buffer[tx_length++] = ',';
  tx_length = UART_AppendUint16ToBuffer(uart_tx_buffer, tx_length, duty_a_value);
  uart_tx_buffer[tx_length++] = ',';
  tx_length = UART_AppendInt16ToBuffer(uart_tx_buffer, tx_length, target_b_value);
  uart_tx_buffer[tx_length++] = ',';
  tx_length = UART_AppendInt16ToBuffer(uart_tx_buffer, tx_length, actual_b_value);
  uart_tx_buffer[tx_length++] = ',';
  tx_length = UART_AppendUint16ToBuffer(uart_tx_buffer, tx_length, duty_b_value);
  uart_tx_buffer[tx_length++] = '\r';
  uart_tx_buffer[tx_length++] = '\n';

  uart_tx_busy = 1U;
  if (HAL_UART_Transmit_DMA(&huart1, uart_tx_buffer, tx_length) != HAL_OK)
  {
    uart_tx_busy = 0U;
    Error_Handler();
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    UART_VOFA_ParseCommand(uart_rx_byte);
    UART_VOFA_StartReceiveDMA();
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    uart_tx_busy = 0U;
    UART_VOFA_StartReceiveDMA();
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    uart_tx_busy = 0U;
  }
}
