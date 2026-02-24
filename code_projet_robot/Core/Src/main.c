/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2024 STMicroelectronics.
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
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "stdio.h"
#include "string.h"
#include "stdlib.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define Kp_D  100
#define Kp_G  100
#define Ki_D  80
#define Ki_G  80
#define Kd_D  0
#define Kd_G  0
#define SEUIL_PWM 77154
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// bouton d'arret et de demarrage
volatile uint8_t GO = 0;
// surveillance batterie
volatile uint8_t T_batt;
volatile uint8_t Watchdog_value;

//sonar
volatile uint8_t now_trigg_sonar = 1;
volatile uint8_t get_sonar = 0;
volatile uint32_t ICValue = 0;
volatile uint32_t T_trigger = 0;
volatile uint8_t trigger_active = 0;
volatile uint32_t distance = 0;

//partie moteur et déplacement
int cible_x = 30; //ordre en x
int cible_y = 300; //ordre en y
int phase = 0; //on traville sur X (phase=1 on travaille avec Y)
int cible = 0; //variable qui vaut soit cible_x soit cible_y
int SEUIL_DISTANCE = 5; //seuil de tolérance dans la mesure etr le placeement du robot p/r au mur
int tps_tourner_gauche = 30; //temps necessaire pour tourner à gauche (à modifier en fonction dui robot)
int tps_tourner_droite = 35;
volatile uint8_t T_moteur = 0;
volatile uint8_t moteur_activated = 0;
volatile uint8_t moteur_tournant = 0;
int je_tourne = 0;
int je_recule = 0;
int tps1 = 0;

//asservissement
volatile uint8_t enc_activated = 0;
int DistD = 0;
int DistG = 0;
int Var_distD = 0;
int Var_distG = 0;
int DistD_old = 0;
int DistG_old = 0;
int ErreurD = 0;
int ErreurG = 0;
int Sum_errD = 0;
int Sum_errG = 0;
int Var_errD = 0;
int Var_errG = 0;
int ErreurD_old = 0;
int ErreurG_old = 0;
int CVdistG = 117;
int CVdistD = 117;
int Cmde_VitD = SEUIL_PWM;
int Cmde_VitG = SEUIL_PWM;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void Start_Motors();
void Start_Motors_Recul();
void Stop_Motors();
void Tourner_gauche();
void Tourner_droite();
int valeurAbsolue(int nombre);
void read_encodeur();
void calcul_erreur();
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#define NB_CHAR 30
char msg[NB_CHAR];
char msg2[NB_CHAR];
/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {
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
	MX_USART2_UART_Init();
	MX_TIM2_Init();
	MX_TIM3_Init();
	MX_TIM4_Init();
	MX_TIM6_Init();
	MX_ADC1_Init();
	MX_TIM1_Init();
	MX_TIM7_Init();
	/* USER CODE BEGIN 2 */
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_ALL, 0);
	HAL_GPIO_WritePin(Cmde_DirD_GPIO_Port, Cmde_DirD_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(Cmde_DirG_GPIO_Port, Cmde_DirG_Pin, GPIO_PIN_RESET);
	HAL_TIM_Base_Start_IT(&htim6);
	HAL_ADC_Start_IT(&hadc1); //surveillance batterie

	// sonar
	HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_2);
	HAL_TIM_Base_Start_IT(&htim7);
	//encodeurs
	HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
	//MX_TIM6_Init();

	/* USER CODE END 2 */

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */
	while (1) {
		if (GO == 0) {
			Stop_Motors();
		} else {
			// surveillance batterie
			if (T_batt > 50) {
				T_batt = 0;
				Watchdog_value = HAL_ADC_GetValue(&hadc1);
				sprintf(msg, "Tension batterie %d\r\n", Watchdog_value);
				HAL_UART_Transmit(&huart2, (uint8_t*) msg, strlen(msg),
				HAL_MAX_DELAY);
			}
			//sonar
			if (now_trigg_sonar == 1 && trigger_active == 0) {
				HAL_GPIO_WritePin(TRIG_SONAR_GPIO_Port, TRIG_SONAR_Pin, SET);
				trigger_active = 1; // Trigger est actif
			}
			if (get_sonar == 1) {
				distance = ICValue / 101; //conversion en cm
				sprintf(msg2, "Distance: %lu cm\r\n", distance);
				HAL_UART_Transmit(&huart2, (uint8_t*) msg2, strlen(msg2),
				HAL_MAX_DELAY);
				get_sonar = 0;
				now_trigg_sonar = 1; // pret pour prochain trigger
			}
			if (phase == 0) { //on est en phase_x
				cible = cible_x;

			} else { //à checker
				cible = cible_y;
			}

			if (valeurAbsolue(distance - cible) > SEUIL_DISTANCE
					&& je_tourne == 0) { //si le robot est devant ou derrière la cible

					///théroquement
				if (distance > cible) {	//si le robot est plus loin que la cible (ici oui) il avance si nn il recule
					//avancer de distance-cible

					moteur_activated = 1;
					enc_activated = 1;

				} else {
					//ici le robot doit reculer
					//reculer de cible-distance
					je_recule = 1;
					moteur_activated = 1;
					enc_activated = 2;
				}

			} else {	//le robot est bien p/r au seuil de tolérence définit
				if (je_tourne == 0) {
					moteur_activated = 0;
					enc_activated = 0;
					Stop_Motors();
				}
				if (phase != 1) {
					je_tourne = 1;
					moteur_tournant = 1;
					Tourner_gauche();
					if (T_moteur > tps_tourner_gauche) {
						T_moteur = 0;
						Stop_Motors();
						phase = 1;
						je_tourne = 0;
						moteur_tournant = 0;
						T_moteur = 0;
					}

				} else {
					je_tourne = 1;
					moteur_tournant = 1;
					Tourner_droite();
					if (T_moteur > tps_tourner_droite) {
						je_tourne = 0;
						Stop_Motors(); //fin de partie
						T_moteur = 0;
						moteur_tournant = 0;
						phase = 0;
						GO = 0;
					}
				}

			}
		}
	}
	/* USER CODE END WHILE */

	/* USER CODE BEGIN 3 */
}
/* USER CODE END 3 */

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
	RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
	RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };

	/** Configure the main internal regulator output voltage
	 */
	if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1)
			!= HAL_OK) {
		Error_Handler();
	}

	/** Initializes the RCC Oscillators according to the specified parameters
	 * in the RCC_OscInitTypeDef structure.
	 */
	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
	RCC_OscInitStruct.HSIState = RCC_HSI_ON;
	RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
	RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
	RCC_OscInitStruct.PLL.PLLM = 1;
	RCC_OscInitStruct.PLL.PLLN = 10;
	RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
	RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
	RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
			| RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
		Error_Handler();
	}
}

/* USER CODE BEGIN 4 */

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
	if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2) {
		HAL_GPIO_WritePin(TRIG_SONAR_GPIO_Port, TRIG_SONAR_Pin, RESET);
		ICValue = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
		get_sonar = 1;
	}
}

void HAL_ADC_LevelOutOfWindowCallback(ADC_HandleTypeDef *hadc) {
	HAL_GPIO_WritePin(Alert_batt_GPIO_Port, Alert_batt_Pin, SET); //surveillance batterie
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	if (htim->Instance == TIM6) { //tim6 configuré pour 1s de période
		T_batt++;
		if (moteur_tournant == 1) {
			T_moteur++;
		}
		if (enc_activated == 1 && moteur_activated == 1) {
			read_encodeur();
			calcul_erreur();
			Start_Motors();
		}

		if (enc_activated == 2 && moteur_activated == 1) {
			read_encodeur();
			calcul_erreur();
			Start_Motors_Recul();
		}
	}

	if (htim->Instance == TIM7) //trigger
	{
		if (trigger_active) {
			T_trigger++;
			if (T_trigger >= 5) {
				trigger_active = 0;
				T_trigger = 0;
			}
		}
	}
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
	/* Prevent unused argument(s) compilation warning */
	if (GPIO_Pin == B1_Pin) {
		GO = !GO;
	}

}

void read_encodeur() {
	DistD = __HAL_TIM_GET_COUNTER(&htim3);
	DistG = __HAL_TIM_GET_COUNTER(&htim4);
	Var_distD = abs(DistD - DistD_old);
	Var_distG = abs(DistG - DistG_old);
	DistD_old = DistD;
	DistG_old = DistG;
}

void calcul_erreur() {
	ErreurD = CVdistD - Var_distD;
	ErreurG = CVdistG - Var_distG;
	Sum_errD += ErreurD;
	Sum_errG += ErreurG;
	Var_errD = ErreurD - ErreurD_old;
	Var_errG = ErreurG - ErreurG_old;
	ErreurD_old = ErreurD;
	ErreurG_old = ErreurG;
	Cmde_VitD = Kp_D * ErreurD + Ki_D * Sum_errD + Kd_D * Var_errD;
	Cmde_VitG = Kp_D * ErreurG + Ki_D * Sum_errG + Kd_D * Var_errG;

	if (Cmde_VitD < 0) {
		Cmde_VitD = abs(Cmde_VitD);
	}

	if (Cmde_VitG < 0) {
		Cmde_VitG = abs(Cmde_VitG);
	}

	if (Cmde_VitD > SEUIL_PWM) {
		Cmde_VitD = SEUIL_PWM;
	}

	if (Cmde_VitG > SEUIL_PWM) {
		Cmde_VitG = SEUIL_PWM;
	}
}

void Start_Motors() {
	HAL_GPIO_WritePin(Cmde_DirD_GPIO_Port, Cmde_DirD_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(Cmde_DirG_GPIO_Port, Cmde_DirG_Pin, GPIO_PIN_SET);
	TIM2->CCR1 = Cmde_VitG;
	TIM2->CCR4 = Cmde_VitD;
}

void Start_Motors_Recul() {
	HAL_GPIO_WritePin(Cmde_DirD_GPIO_Port, Cmde_DirD_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(Cmde_DirG_GPIO_Port, Cmde_DirG_Pin, GPIO_PIN_RESET);
	TIM2->CCR1 = Cmde_VitG;
	TIM2->CCR4 = Cmde_VitD;
}

void Stop_Motors() {
	TIM2->CCR1 = 0;
	TIM2->CCR4 = 0;
}

void Tourner_gauche() {
	HAL_GPIO_WritePin(Cmde_DirD_GPIO_Port, Cmde_DirD_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(Cmde_DirG_GPIO_Port, Cmde_DirG_Pin, GPIO_PIN_RESET);
	TIM2->CCR1 = 30000;
	TIM2->CCR4 = 30000;
}

void Tourner_droite() {
	HAL_GPIO_WritePin(Cmde_DirD_GPIO_Port, Cmde_DirD_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(Cmde_DirG_GPIO_Port, Cmde_DirG_Pin, GPIO_PIN_SET);
	TIM2->CCR1 = 30000;
	TIM2->CCR4 = 30000;
}

int valeurAbsolue(int nombre) {
	if (nombre < 0) {
		return -nombre; // Renvoie l'opposé si le nombre est négatif
	} else {
		return nombre; // Renvoie le nombre s'il est déjà positif
	}
}
/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
	/* USER CODE BEGIN Error_Handler_Debug */
	/* User can add his own implementation to report the HAL error return state */
	__disable_irq();
	while (1) {
	}
	/* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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
