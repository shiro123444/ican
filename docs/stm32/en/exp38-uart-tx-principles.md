# Experiment 38 — UART communication principles and examples

> Lab sheet (student's copy), translated from the vendor courseware.
> Source: `实验三十八 串口通信原理讲解，串口发送数据演示__实验原理.txt`.
> Figures from the original `.docx` are not included in the text extraction.

## Objectives

- Explain UART communication
- Configure the project
- Control an LED over UART
- Flash and test

## Content

UART communication · project configuration · LED control over UART · flash and test.

## Equipment

- PC (Windows is fine) — 1
- STM32 development board
- ST-LINK programmer

## Theory

None.

## Procedure

### 1. UART communication

STM32 UART communication means transferring data through the serial interface (USART or UART) of the STM32 microcontroller. It is widely used in embedded systems to exchange data with external devices such as sensors, displays and PCs.

UART is an **asynchronous** link. A frame consists of:

- **Start bit** — marks the beginning of the frame, usually a logic 0.
- **Data bits** — the payload, 5, 6, 7 or 8 bits long.
- **Parity bit** (optional) — error detection; odd, even or none.
- **Stop bit** — ends the frame; 1, 1.5 or 2 logic 1s.
- **Baud rate** — the transmission speed.

### 2. Configure the project

Configure USART1.

### 3. Control the LED over UART

Add the code:

```c
// Receive buffer for incoming data
uint8_t ReBuff[10];
// Receive state: 0 = waiting for a frame header, 1 = receiving
uint8_t receiving = 0;

HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff, 1);

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    // Is this the USART1 interrupt?
    if (huart->Instance == USART1)
    {
        // Are we in the middle of a frame?
        if (receiving)
        {
            // Check the tail marker
            if (ReBuff[2] == 0x55)
            {
                // Toggle the LED
                HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
                // Echo the received bytes back
                HAL_UART_Transmit_IT(&huart1, (uint8_t *)&ReBuff, 3);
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
            // Not receiving yet: look for the frame header
            if (ReBuff[0] == 0xAA)
            {
                // Header found: receive the remaining 2 bytes
                receiving = 1;
                HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff + 1, 2);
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

### 4. Flash and test

- Flash the board.
- Connect USART1 to the PC: the port is enumerated while the cable is plugged in (in the original run: `COM14`) and disappears when it is unplugged.
- Open a serial terminal, send a frame, and observe the LED toggle. Send again and it toggles back.
