# Experiment 43 — Motor control (BLDC + ESC)

> Lab sheet (student's copy), translated from the vendor courseware.
> Source: `实验四十三 电机控制代码实现和讲解__实验文档.txt`.
> Figures from the original `.docx` are not included in the text extraction.

## Objectives

- Understand brushless motors and ESCs
- Configure the project
- Write the code
- Flash and test

## Content

Brushless motors and ESCs · project configuration · code · flash and test.

## Equipment

- PC (Windows is fine) — 1
- STM32 development board
- ST-LINK programmer

## Theory

None.

## Procedure

### 1. Brushless motors and ESCs

**Brushless DC motor (BLDC).** Compared with a conventional brushed motor, a BLDC motor offers higher efficiency, a longer service life and lower maintenance cost.

*Operating principle*

- *Construction:* the motor consists of a stator (coil windings), a rotor (permanent magnets) and position sensors (Hall sensors or an encoder). The stator produces a rotating field and the rotor turns with it.
- *Electronic commutation:* the controller reads the rotor-position feedback and switches the current direction electronically — no brushes and no mechanical commutator.
- *Control method:* BLDC motors are normally driven with PWM; changing the duty cycle changes speed and torque.

*Advantages*

- High efficiency: no losses from brushes and a commutator.
- Long life: no brushes to wear out.
- Low noise: no brush friction.
- High reliability: electronic commutation is more dependable than mechanical commutation.

**ESC (electronic speed controller).** The ESC is the companion unit of a BLDC motor. Its main functions are:

- *PWM control:* the ESC drives speed and torque from the PWM duty cycle; the duty cycle sets the rpm.
- *Protection:* over-current, over-voltage, under-voltage and over-temperature protection.
- *Current sensing:* monitoring motor current allows more precise speed and torque control.
- *Communication interface:* some ESCs expose CAN, I²C or similar for higher-level control strategies.
- *Fault diagnosis:* on failure the ESC can report fault codes or signals to help diagnose the problem.

When a BLDC motor is used, the ESC acts as the motor's "brain": it receives the external control signal and turns it into the appropriate PWM drive. It also processes feedback such as position-sensor signals so the motor behaves as expected.

### 2. Configure the project

- Create the `PWM_ESC` project.
- Basic configuration is omitted here; see the previous experiment.
- Configure the PWM pin.

### 3. Write the code

```c
// PWM value, initialised to the neutral position
uint16_t ESC_PWM = 1500;

/* USER CODE BEGIN 2 */
HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, ESC_PWM);
/* USER CODE END 2 */

/* Infinite loop */
/* USER CODE BEGIN WHILE */
while (1)
{
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, ESC_PWM + 30);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    HAL_Delay(1000);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, ESC_PWM);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
    HAL_Delay(1000);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, ESC_PWM - 30);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
    HAL_Delay(1000);

    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
}
```

### 4. Flash and test

Flashing is omitted here.

Connect the ESC's EMC lead, jack the car up, power the vehicle and watch the brushless motor.
