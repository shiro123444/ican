# Experiment 41 — Receiving ROS host commands over UART

> Lab sheet (student's copy), translated from the vendor courseware.
> Source: `实验四十一 串口接收ROS上位机数据代码讲解__实验文档.txt`.
> Figures from the original `.docx` are not included in the text extraction.

## Objectives

- Parse the serial commands sent by ROS
- Understand the UART receive interrupt
- Write the code
- Flash and test

## Content

Command parsing · receive interrupt · code · flash and test.

## Equipment

- PC (Windows is fine) — 1
- STM32 development board
- ST-LINK programmer

## Theory

None.

## Procedure

### 1. Parsing the ROS serial command

**Protocol.** The frame format is:

```
AA 01 01 01 01 04 55
```

**Test.** Flash the chassis firmware, then send the frame from a serial terminal. The LED toggles on every send, because the board toggles it each time a valid frame arrives.

### 2. The UART receive interrupt

```c
// UART receive-complete callback
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    // Is this the USART1 interrupt?
    if (huart->Instance == USART1)
    {
        // Are we in the middle of a frame?
        if (receiving)
        {
            // Compute the checksum
            uint8_t check = 0;
            check = ReBuff[1] + ReBuff[2] + ReBuff[3] + ReBuff[4];
            // Checksum matches
            if (check == ReBuff[5])
            {
                // Extract the PWM values from the buffer
                ESC_PWM = ReBuff[1] + ReBuff[2] * 256;
                Steer_PWM = ReBuff[3] + ReBuff[4] * 256;

                // Check the tail marker
                if (ReBuff[6] == 0x55)
                {
                    // Apply the command only in manual mode
                    if (operationMode == 0)
                    {
                        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, ESC_PWM);
                        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, Steer_PWM);
                    }
                    // Toggle the LED
                    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
                    // Echo the received frame
                    HAL_UART_Transmit_IT(&huart1, (uint8_t *)&ReBuff, 7);
                    // Clear the state and wait for the next frame
                    receiving = 0;
                    HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff, 1);
                }
                else
                {
                    // Bad tail marker: restart the frame
                    receiving = 0;
                    HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff, 1);
                }
            }
            else
            {
                // Bad checksum: restart the frame
                receiving = 0;
                HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff, 1);
            }
        }
        else
        {
            // Not receiving yet: look for the frame header
            if (ReBuff[0] == 0xAA)
            {
                // Header found: receive the remaining 6 bytes
                receiving = 1;
                HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff + 1, 6);
            }
            else
            {
                // Keep waiting for the header
                HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff, 1);
            }
        }
    }
}
```

### 3. Project configuration and code

**CubeMX.** Create the `USART_car` project and configure SYS, RCC, LED and CLOCK. Then configure the UART and the remaining options.

**Keil.**

```c
// Receive buffer for incoming data
uint8_t ReBuff[10];
// PWM values, initialised to the neutral position
uint16_t ESC_PWM = 1500;
uint16_t Steer_PWM = 1500;
// Receive state: 0 = waiting for a frame header, 1 = receiving
uint8_t receiving = 0;

// Enable the UART receive interrupt
HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff, 1);

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    // Is this the USART1 interrupt?
    if (huart->Instance == USART1)
    {
        // Are we in the middle of a frame?
        if (receiving)
        {
            // Compute the checksum
            uint8_t check = 0;
            check = ReBuff[1] + ReBuff[2] + ReBuff[3] + ReBuff[4];
            // Checksum matches
            if (check == ReBuff[5])
            {
                // Extract the PWM values from the buffer
                ESC_PWM = ReBuff[1] + ReBuff[2] * 256;
                Steer_PWM = ReBuff[3] + ReBuff[4] * 256;

                // Check the tail marker
                if (ReBuff[6] == 0x55)
                {
                    // Print the PWM values
                    char pwm_str[10];
                    sprintf(pwm_str, "ESC_PWM:%u\r\n", ESC_PWM);
                    HAL_UART_Transmit(&huart1, (uint8_t *)pwm_str, strlen(pwm_str), HAL_MAX_DELAY);

                    sprintf(pwm_str, "Steer_PWM:%u\r\n", Steer_PWM);
                    HAL_UART_Transmit(&huart1, (uint8_t *)pwm_str, strlen(pwm_str), HAL_MAX_DELAY);

                    // Toggle the LED
                    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);

                    // Echo the received frame (disabled while printing instead)
                    // HAL_UART_Transmit_IT(&huart1, (uint8_t *)&ReBuff, 7);
                    // Clear the state and wait for the next frame
                    receiving = 0;
                    HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff, 1);
                }
                else
                {
                    // Bad tail marker: restart the frame
                    receiving = 0;
                    HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff, 1);
                }
            }
            else
            {
                // Bad checksum: restart the frame
                receiving = 0;
                HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff, 1);
            }
        }
        else
        {
            // Not receiving yet: look for the frame header
            if (ReBuff[0] == 0xAA)
            {
                // Header found: receive the remaining 6 bytes
                receiving = 1;
                HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff + 1, 6);
            }
            else
            {
                // Keep waiting for the header
                HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff, 1);
            }
        }
    }
}
```

Build the project.

### 4. Flash and test

- Flash the board.
- Send frames from the serial terminal. The blue LED toggles on every valid frame. Example frame: `AA 01 08 02 02 0D 55`.
