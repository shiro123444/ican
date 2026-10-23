# Experiment 42 — Servo control

> Lesson plan (teacher's copy), translated from the vendor courseware.
> Source: `实验四十二 舵机控制代码实现与解析__教案.txt`.
> Figures from the original `.docx` are not included in the text extraction.

**Teaching method:** lab session ▇ · discussion □ · lecture □ · exercises □ · other □
**Hours:** 4

**Topic:** implementing servo control

## I. Learning objectives

- Understand servos
- Configure the project
- Write the code
- Flash and test

## II. Key points and difficulties

- Key: understand servos and project configuration
- Difficult: writing the code and the flash/test cycle

## III. Teaching methods

Lab work, guided discovery.

**Equipment:** PC · STM32 development board · ST-LINK programmer

## V. Lesson procedure

### Activity 1 — Understanding servos

A servo is a motor system that continuously changes the output-shaft angle within a limited range and holds it there under program control. Unlike an ordinary DC motor it cannot spin continuously; it rotates within a fixed angular range and holds position — used for robot joints and steering mechanisms, wherever the position must change often and then stay put.

**1. Construction.** Housing, horn (output arm), DC motor, reduction gear train, position feedback device and control circuit.

**2. Control principle.** The shaft angle varies linearly with pulse width over the 0.5 ms – 2.5 ms range. Servos come with maximum travels of 90°, 180°, 270° or 360°; taking the 180° servo as the example, with a 20 ms period the pulse width maps to angle as shown in the original figure. Refer to the datasheet for other variants.

**3. Wiring.**

### Activity 2 — Configure the project

1. Create the `PWM_SERVO` project.
2. Basic configuration is omitted here; see Experiment 43.
3. Configure the PWM pin.

### Activity 3 — Write the code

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

### Activity 4 — Flash and test

Flashing is omitted here.

Connect the servo's EMC lead, jack the car up, power the vehicle and watch the front-wheel steering.

## Summary

Review the main points of the lesson and summarise them.

## VI. Board design

Servo control

```
Understanding servos      Project configuration
Writing the code          Flash and test
```

## VII. Homework

Practise writing the code and configuring the project yourself.

## VIII. Teaching reflection

The lesson was well organised and tightly paced.
