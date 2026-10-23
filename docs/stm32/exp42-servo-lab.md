# Experiment 42 — Servo control

> Lab sheet (student's copy), translated from the vendor courseware.
> Source: `实验四十二 舵机控制代码实现与解析__实验文档.txt`.
> Figures from the original `.docx` are not included in the text extraction.

## Objectives

- Understand servos
- Configure the project
- Write the code
- Flash and test

## Content

Servo basics · project configuration · code · flash and test.

## Equipment

- PC (Windows is fine) — 1
- STM32 development board
- ST-LINK programmer

## Theory

None.

## Procedure

### 1. Understanding servos

A servo is a motor system that continuously changes the output-shaft angle within a limited range and holds it there under program control. Unlike an ordinary DC motor it cannot spin continuously; it rotates within a fixed angular range and holds position — used for robot joints and steering mechanisms, wherever the position must change often and then stay put.

**Construction.** Housing, horn (output arm), DC motor, reduction gear train, position feedback device and control circuit.

**Control principle.** The shaft angle varies linearly with pulse width over the 0.5 ms – 2.5 ms range. Servos come with maximum travels of 90°, 180°, 270° or 360°; taking the 180° servo as the example, with a 20 ms period the pulse width maps to angle as shown in the original figure. Refer to the datasheet for other variants.

**Wiring.**

### 2. Configure the project

- Create the `PWM_SERVO` project.
- Basic configuration is omitted here; see Experiment 43.
- Configure the PWM pin.

### 3. Write the code

```c
// PWM value, initialised to the neutral position
uint16_t Steer_PWM = 1500;

// Start TIM2 channel 2 in PWM mode
HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);

__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, Steer_PWM);
/* USER CODE END 2 */

/* Infinite loop */
/* USER CODE BEGIN WHILE */
while (1)
{
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, Steer_PWM + 500);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    HAL_Delay(2000);
    // __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, Steer_PWM);
    // HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
    // HAL_Delay(2000);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, Steer_PWM - 500);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
    HAL_Delay(2000);

    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
}
```

### 4. Flash and test

Flashing is omitted here.

Connect the servo's EMC lead, jack the car up, power the vehicle and watch the front-wheel steering.
