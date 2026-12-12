/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "pasqualo-firmware/drivers/imu.h"
#include "pasqualo-firmware/drivers/tof.h"

#include "debug_cdc.h"    /* debug_printf: no-op unless built with -DDEBUG_CDC */
#include "pasqualo-firmware/port/stm32/i2c_bus_stm32.h"

#include "frame.h"        /* uart-lib: frame_encode, ImuMsg, MSG_ID_IMU */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
#define IMU_I2C_ADDR    0x68   /* 7-bit, AD0 low */
#define IMU_PERIOD_MS   5      /* 200 Hz */

static i2c_bus_t imu_bus;          /* must outlive imu (imu keeps a pointer to it) */
static imu_t imu;

/* DMA reads from this buffer after Transmit_DMA returns: must be static */
static uint8_t tx_buf[FRAME_ENCODED_MAX_SIZE];
static uint8_t tx_seq;

/* Globals so they are easy to inspect in the debugger */
static i2c_bus_status_t imu_init_status;
static imu_sample_t imu_sample;
static uint32_t imu_read_errors;
static uint32_t tx_sent;
static uint32_t tx_dropped;        /* previous DMA transfer still running */

#define TOF_COUNT          3
#define TOF_DEFAULT_ADDR   0x29    /* every VL53L0X boots here */
#define TOF_FIRST_ADDR     0x30    /* tofs[0] -> 0x30, [1] -> 0x31, [2] -> 0x32 */
#define TOF_BOOT_MS        2       /* datasheet tBOOT max 1.2 ms */

/* XSHUT pin of each sensor, same order as tofs[].
 * The CubeMX labels TOF1/2/3 do NOT match the physical position (checked on
 * the robot by covering each sensor): the mapping below is the real one. */
static const struct {
  GPIO_TypeDef *port;
  uint16_t pin;
} tof_xshut[TOF_COUNT] = {
  { TOF2_XSHUT_GPIO_Port, TOF2_XSHUT_Pin },   /* [0] left   (PB14) */
  { TOF1_XSHUT_GPIO_Port, TOF1_XSHUT_Pin },   /* [1] front  (PB13) */
  { TOF3_XSHUT_GPIO_Port, TOF3_XSHUT_Pin },   /* [2] right  (PB15) */
};

static i2c_bus_t tof_bus;          /* must outlive tofs[] (they keep a pointer to it) */
static tof_t tofs[TOF_COUNT];

/* Debugger: both must be I2C_BUS_OK (0) for every sensor */
static i2c_bus_status_t tof_init_status[TOF_COUNT];
static i2c_bus_status_t tof_addr_status[TOF_COUNT];
static i2c_bus_status_t tof_start_status[TOF_COUNT];
static i2c_bus_status_t tof_read_status[TOF_COUNT];
static uint16_t tof_mm[TOF_COUNT];  /* last valid sample of each sensor */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/*
 * All VL53L0X boot at the same address (0x29): power them one at a time
 * and move each one to its own address before powering the next.
 * The new address is lost on power-off, so this runs at every boot.
 */
static void tofs_bring_up(void)
{
  /* 1. All off (MX_GPIO_Init already does it: repeated so this does not depend on it) */
  for (int i = 0; i < TOF_COUNT; i++) {
    HAL_GPIO_WritePin(tof_xshut[i].port, tof_xshut[i].pin, GPIO_PIN_RESET);
  }
  HAL_Delay(TOF_BOOT_MS);

  for (int i = 0; i < TOF_COUNT; i++) {
    /* 2. Power only this one: it is now the only device at 0x29 */
    HAL_GPIO_WritePin(tof_xshut[i].port, tof_xshut[i].pin, GPIO_PIN_SET);
    HAL_Delay(TOF_BOOT_MS);

    /* 3. Check it is really there, at the default address */
    tof_init_status[i] = tof_init(&tofs[i], &tof_bus, TOF_DEFAULT_ADDR, HAL_GetTick, HAL_Delay);
    if (tof_init_status[i] != I2C_BUS_OK) {
      /* Power it off again: left on at 0x29 it would clash with the next sensor */
      HAL_GPIO_WritePin(tof_xshut[i].port, tof_xshut[i].pin, GPIO_PIN_RESET);
      tof_addr_status[i] = I2C_BUS_ERR;   /* not attempted: do not leave it at 0 = OK */
      tof_start_status[i] = I2C_BUS_ERR;
      continue;
    }

    /* 4. Move it away from 0x29, freeing that address for the next sensor */
    tof_addr_status[i] = tof_set_address(&tofs[i], (uint8_t)(TOF_FIRST_ADDR + i));
    if (tof_addr_status[i] != I2C_BUS_OK) {
      tof_start_status[i] = I2C_BUS_ERR;
      continue;
    }

    /* 5. Start measuring: from now on tof_read_mm just picks up the samples */
    tof_start_status[i] = tof_start_continuous(&tofs[i]);
  }
}

/* Status codes: 0 = OK, 1 = ERR (NACK / wrong ID), 2 = TIMEOUT */
static void tofs_debug_print(void)
{
  debug_printf("[%lu ms] TOF init=%d,%d,%d  set_addr=%d,%d,%d  addr=0x%02X,0x%02X,0x%02X  api_err=%d,%d,%d\r\n",
               (unsigned long)HAL_GetTick(),
               tof_init_status[0], tof_init_status[1], tof_init_status[2],
               tof_addr_status[0], tof_addr_status[1], tof_addr_status[2],
               tofs[0].st.I2cDevAddr, tofs[1].st.I2cDevAddr, tofs[2].st.I2cDevAddr,
               tofs[0].last_error, tofs[1].last_error, tofs[2].last_error);
  debug_printf("TOF start=%d,%d,%d  read=%d,%d,%d\r\n",
               tof_start_status[0], tof_start_status[1], tof_start_status[2],
               tof_read_status[0], tof_read_status[1], tof_read_status[2]);
  debug_printf("  left  (0x%02X): %4u mm\r\n", tofs[0].st.I2cDevAddr, tof_mm[0]);
  debug_printf("  front (0x%02X): %4u mm\r\n", tofs[1].st.I2cDevAddr, tof_mm[1]);
  debug_printf("  right (0x%02X): %4u mm\r\n", tofs[2].st.I2cDevAddr, tof_mm[2]);
}

/* Poll every running sensor: one I2C read each when no sample is ready */
static void tofs_poll(void)
{
  for (int i = 0; i < TOF_COUNT; i++) {
    if (tof_start_status[i] != I2C_BUS_OK) {
      continue;
    }
    bool fresh = false;
    tof_read_status[i] = tof_read_mm(&tofs[i], &tof_mm[i], &fresh);
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_I2C2_Init();
  MX_USART2_UART_Init();
  MX_USB_DEVICE_Init();
  MX_USART1_UART_Init();
  MX_I2C1_Init();
  MX_TIM5_Init();
  MX_TIM10_Init();
  /* USER CODE BEGIN 2 */
  imu_bus = i2c_bus_stm32_make(&hi2c1);
  imu_init_status = imu_init(&imu, &imu_bus, IMU_I2C_ADDR);

  tof_bus = i2c_bus_stm32_make(&hi2c2);
  tofs_bring_up();

  HAL_TIM_Base_Start(&htim5);      /* free-running 1 MHz counter = µs timestamp */

  uint32_t next_tick = HAL_GetTick();
  uint32_t next_debug = next_tick;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* Fixed-rate pacing: HAL_Delay(5) would drift by the loop's own duration */
    while ((int32_t)(HAL_GetTick() - next_tick) < 0) {
    }
    next_tick += IMU_PERIOD_MS;

    /* Once a second, so it shows up even if the monitor is opened late */
    if ((int32_t)(HAL_GetTick() - next_debug) >= 0) {
      next_debug += 1000;
      tofs_debug_print();
    }

    tofs_poll();

    if (imu_init_status != I2C_BUS_OK) {
      continue;   /* <-- breakpoint here if nothing arrives on the Pi */
    }

    const uint32_t t_us = __HAL_TIM_GET_COUNTER(&htim5);
    if (imu_read(&imu, &imu_sample) != I2C_BUS_OK) {
      imu_read_errors++;
      continue;
    }

    /* Previous frame (~22 B at 921600 = ~0.25 ms) still in flight: drop this one */
    if (huart1.gState != HAL_UART_STATE_READY) {
      tx_dropped++;
      continue;
    }

    const ImuMsg msg = {
      .timestamp = t_us,
      .ax = imu_sample.ax, .ay = imu_sample.ay, .az = imu_sample.az,
      .gx = imu_sample.gx, .gy = imu_sample.gy, .gz = imu_sample.gz,
    };
    const size_t n = frame_encode(MSG_ID_IMU, tx_seq++, &msg, sizeof msg, tx_buf);
    if (n > 0 && HAL_UART_Transmit_DMA(&huart1, tx_buf, (uint16_t)n) == HAL_OK) {
      tx_sent++;
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
