# Experiment 40 — Independent watchdog (IWDG)

> Lesson plan (teacher's copy), translated from the vendor courseware.
> Source: `实验四十 独立看门狗（IWDG）讲解__教案.txt`.
> Figures from the original `.docx` are not included in the text extraction.

**Teaching method:** lab session ▇ · discussion □ · lecture □ · exercises □ · other □
**Hours:** 4

**Topic:** the independent watchdog

## I. Learning objectives

- Explain the independent watchdog
- Configure the project
- Write the code
- Flash and test

## II. Key points and difficulties

- Key: understand the independent watchdog and project configuration
- Difficult: writing the code and the flash/test cycle

## III. Teaching methods

Lab work, guided discovery.

**Equipment:** PC · STM32 development board · ST-LINK programmer

## V. Lesson procedure

### Activity 1 — What the independent watchdog is

The independent watchdog (IWDG) is a hardware block that monitors an MCU and resets it when the system stops behaving normally, so the product stays stable and reliable.

**1. Concept.** The IWDG is a dedicated timer whose clock source is independent of the main processor clock and peripherals. The firmware keeps it happy by "feeding" it (writing a key to the watchdog register) at regular intervals. If the system hangs and stops feeding it, the timer expires and triggers a reset.

**2. How it works.**

- *Timer setup:* the IWDG has a configurable timeout, from a few seconds to minutes. It is hardware-defined and driven by an independent, stable clock such as an internal oscillator or an external crystal.
- *Feeding:* to prevent expiry, the system periodically writes the feed key to the watchdog. Each successful feed reloads the counter and the countdown restarts.
- *Timeout and reset:* if no feed arrives within the timeout window, the counter reaches zero, the watchdog raises a reset, and the system restarts in the hope of returning to normal operation.

**3. Independence.** The watchdog keeps counting regardless of the main system clock and the state of the processor. Even if the CPU stops or becomes unresponsive, the watchdog still times out and resets the system. This independence is what makes it effective when the firmware is broken.

**4. Applications.**

- *System protection:* recover automatically from software deadlocks or crashes so the system stays reliable.
- *Safety:* in safety-critical domains such as automotive electronics and industrial control, the IWDG provides an extra layer of protection against failures with safety consequences.

**5. Practical details.** The STM32 IWDG is driven by a dedicated internal 40 kHz low-speed clock, so it keeps working even if the main clock fails. Note that this is an internal RC oscillator: it is not exactly 40 kHz but varies between roughly 30 and 60 kHz. For estimation we use 40 kHz; the watchdog does not need high timing accuracy, so this deviation is acceptable.

### Activity 2 — Configure the project

Create `IWDG_LED` starting from the LED project. Basic project setup is described in the earlier tutorial:

- LED
- IWDG

### Activity 3 — Write the code

**1. Computing the reset time.** The reset delay of the IWDG depends on two parameters: the counter clock prescaler and the down-counter reload value.

Configuration used here:

- IWDG counter clock prescaler: 4
- IWDG down-counter reload value: 4095

The IWDG clock is derived from the system clock. On STM32F103 it is normally the LSI (low-speed internal) clock, typically 40 kHz; other STM32 families may differ. The reset time is:

```
t_reset = (reload + 1) × (prescaler + 1) / f_IWDG
```

This works out to about **0.82 s**: if the IWDG is not refreshed for longer than 0.82 s (820 ms), the system is reset.

> Note: the original course text states 0.82 s for these settings. Recompute with your own LSI frequency and prescaler when you change either value.

**2. The code.**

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

### Activity 4 — Flash and test

1. Flash the board.
2. With a 100 ms delay the LED stays on. With a 1000 ms delay the LED blinks because the board keeps resetting.

## Summary

Review the main points of the lesson and summarise them.

## VI. Board design

The independent watchdog

```
Independent watchdog      Project configuration
Writing the code          Flash and test
```

## VII. Homework

Write the code yourself.

## VIII. Teaching reflection

The lesson had a complete structure and a tight pace.
