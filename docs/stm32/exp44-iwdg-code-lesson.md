# Experiment 44 — Adding independent-watchdog code

> Lesson plan (teacher's copy), translated from the vendor courseware.
> Source: `实验四十四 添加独立看门狗（IWDG）代码__教案.txt`.
> Figures from the original `.docx` are not included in the text extraction.

**Teaching method:** lab session ▇ · discussion □ · lecture □ · exercises □ · other □
**Hours:** 2

**Topic:** adding the watchdog code

## I. Learning objectives

- Configure TIM3
- Add independent-watchdog functionality
- Flash and test

## II. Key points and difficulties

- Key: configuring TIM3 and adding IWDG functionality
- Difficult: the flash/test cycle

## III. Teaching methods

Lab work, guided discovery.

**Equipment:** PC · STM32 development board · ST-LINK programmer

## V. Lesson procedure

Create the `END` project. Base configuration follows the earlier experiments — UART, PWM and the other settings.

### Activity 1 — Configure TIM3

### Activity 2 — Add the independent watchdog

### Activity 3 — Flash and test

Code: see the `end` project and the code-configuration video.

Flashing is omitted here. Jack the car up, send commands from the serial terminal and watch how the car behaves.

## Summary

Review the main points of the lesson and summarise them.

## VI. Board design

Adding the watchdog code

```
Configure TIM3      Add the IWDG      Flash and test
```

## VII. Homework

Practise adding independent-watchdog functionality.

## VIII. Teaching reflection

The lesson was tightly paced and concise.
