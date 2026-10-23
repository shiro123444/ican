# Experiment 38 — UART communication principles and data transmission

> Lesson plan (teacher's copy), translated from the vendor courseware.
> Source: `实验三十八 串口通信原理讲解，串口发送数据演示__教案.txt`.
> Figures from the original `.docx` are not included in the text extraction.

**Teaching method:** lab session ▇ · discussion □ · lecture □ · exercises □ · other □
**Hours:** 4

**Topic:** UART communication principles and examples

## I. Learning objectives

- Explain UART communication
- Configure the project
- Control an LED over UART
- Flash and test

## II. Key points and difficulties

- Key: understand UART communication and project configuration
- Difficult: controlling the LED over UART and the flash/test cycle

## III. Teaching methods

Lab work, guided discovery.

**Equipment:** PC · STM32 development board · ST-LINK programmer

## V. Lesson procedure

### Activity 1 — UART communication

STM32 UART communication means transferring data through the serial interface (USART or UART) of the STM32 microcontroller. It is widely used in embedded systems to exchange data with external devices such as sensors, displays and PCs.

UART is an **asynchronous** link. A frame consists of:

- **Start bit** — marks the beginning of the frame, usually a logic 0.
- **Data bits** — the payload, 5, 6, 7 or 8 bits long.
- **Parity bit** (optional) — error detection; odd, even or none.
- **Stop bit** — ends the frame; 1, 1.5 or 2 logic 1s.
- **Baud rate** — the transmission speed.

### Activity 2 — Configure the project

1. Configure USART1.

### Activity 3 — Control the LED over UART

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

### Activity 4 — Flash and test

1. Flash the board.
2. Connect USART1 to the PC. With the cable plugged in, the port is enumerated (in the original run: `COM14`), and it disappears when the cable is unplugged.
3. Open a serial terminal, send a frame, and observe: the LED toggles; send again and it toggles back.

## Summary

Review the main points of the lesson and summarise them.

## VI. Board design

UART communication principles and examples

```
UART communication      Project configuration
LED over UART           Flash and test
```

## VII. Homework

Practise the flash and test procedure on your own.

## VIII. Teaching reflection

The lesson was tightly paced with plenty of content.
