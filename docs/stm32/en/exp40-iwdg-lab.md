# Experiment 40 — Independent watchdog (IWDG)

> Lab sheet (student's copy), translated from the vendor courseware.
> Source: `实验四十 独立看门狗（IWDG）讲解__实验文档.txt`.
> Figures from the original `.docx` are not included in the text extraction.

## Objectives

- Explain the independent watchdog
- Configure the project
- Write the code
- Flash and test

## Content

IWDG theory · project configuration · code · flash and test.

## Equipment

- PC (Windows is fine) — 1
- STM32 development board
- ST-LINK programmer

## Theory

None.

## Procedure

### 1. What the independent watchdog is

The independent watchdog (IWDG) is a hardware block that monitors an MCU and resets it when the system stops behaving normally, so the product stays stable and reliable.

**Concept.** The IWDG is a dedicated timer whose clock source is independent of the main processor clock and peripherals. The firmware keeps it happy by "feeding" it (writing a key to the watchdog register) at regular intervals. If the system hangs and stops feeding it, the timer expires and triggers a reset.

**How it works.**

- *Timer setup:* the IWDG has a configurable timeout, from a few seconds to minutes. It is hardware-defined and driven by an independent, stable clock such as an internal oscillator or an external crystal.
- *Feeding:* to prevent expiry, the system periodically writes the feed key to the watchdog. Each successful feed reloads the counter and the countdown restarts.
- *Timeout and reset:* if no feed arrives within the timeout window, the counter reaches zero, the watchdog raises a reset, and the system restarts in the hope of returning to normal operation.

**Independence.** The watchdog keeps counting regardless of the main system clock and the state of the processor. Even if the CPU stops or becomes unresponsive, the watchdog still times out and resets the system.

**Applications.**

- *System protection:* recover automatically from software deadlocks or crashes.
- *Safety:* in safety-critical domains such as automotive electronics and industrial control, the IWDG provides an extra layer of protection.

**Practical details.** The STM32 IWDG is driven by a dedicated internal 40 kHz low-speed clock, so it keeps working even if the main clock fails. This is an internal RC oscillator: not exactly 40 kHz, but roughly 30–60 kHz. For estimation we use 40 kHz; the watchdog does not need high timing accuracy, so this deviation is acceptable.

### 2. Configure the project

Create `IWDG_LED` starting from the LED project. Basic project setup is described in the earlier tutorial.

### 3. Write the code

**Reset time.** The reset delay depends on two parameters: the counter clock prescaler and the down-counter reload value.

- IWDG counter clock prescaler: 4
- IWDG down-counter reload value: 4095

The IWDG clock is derived from the system clock. On STM32F103 it is normally the LSI clock (typically 40 kHz); other families may differ.

```
t_reset = (reload + 1) × (prescaler + 1) / f_IWDG
```

This works out to about **0.82 s**: if the IWDG is not refreshed for longer than 0.82 s (820 ms), the system is reset.

> Note: the course text states 0.82 s for these settings. Recompute with your own LSI frequency and prescaler when you change either.

```c
MX_GPIO_Init();
MX_IWDG_Init();
HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
HAL_Delay(50);
/* USER CODE BEGIN 2 */
/* USER CODE END 2 */
/* Infinite loop */
/* USER CODE BEGIN WHILE */
while (1)
{
    // Turn the LED on
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    HAL_Delay(1000);
    // Refresh the independent watchdog
    HAL_IWDG_Refresh(&hiwdg);
}
```

### 4. Flash and test

- Flash the board.
- With a 100 ms delay the LED stays on.
- With a 1000 ms delay the LED blinks because the board keeps resetting.
