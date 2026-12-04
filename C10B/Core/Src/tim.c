/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.c
  * @brief   This file provides code for the configuration
  *          of the TIM instances.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "tim.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;      //���嶨ʱ�����
TIM_HandleTypeDef htim7;

/* TIM1 CH1: PA8 servo PWM, 50 Hz, 1 us timer tick */
void MX_TIM1_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  __HAL_RCC_TIM1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 71;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 19999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}
/* TIM2 init function */
void MX_TIM2_Init(void)      //TIM2��ʼ��������CubeMX�Զ����ɣ�����TIM2ȫ������
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */
  //��ģʽͬ�����ò������ſ�/˫ͨ�����벶��ʽ���Բ�Ҫ
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};  //��ʱ��ʱ��Դ���ýṹ�壬�����ʼ��
  //TIM_MasterConfigTypeDef sMasterConfig = {0};    //��ʱ����ģʽͬ�����ýṹ�壬�����ʼ��
  TIM_IC_InitTypeDef sConfigIC = {0};               //���벶��ͨ�����ýṹ�壬�����ʼ��

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;                //�����Ӳ�����裺ָ����������ӦоƬ�ڲ�TIM2��ʱ��  
  htim2.Init.Prescaler = 71;            //Ԥ��ƵPSC=71��TIM2ʱ��72MHz��72/(71+1)=1MHz��1��������=1΢��
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP; //����ģʽ�����ϼ�������0�ۼӵ�ARR���������
  htim2.Init.Period = 65535;            //�Զ���װ��ֵARR=0xFFFF��16λ��ʱ�����ֵ���������ʱ65535us
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;  //��ʱ����Ƶ���ӣ�����/����ʱ�Ӳ���Ƶ�����벶��Ĭ��DIV1
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE; //�Զ���װ��Ԥװ�عرգ�д��ARR�Ĵ���������Ч�����õȸ����¼�
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)   //�Զ����ã�`HAL_TIM_Base_MspInit(&htim2)` ��ʱ�ӡ�����PA1��������ʱ���жϡ������ж����ȼ�
  {
    Error_Handler();            //��ʼ��ʧ�ܽ��������ѭ��
  }
	
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;  //ʱ��Դѡ���ڲ�ʱ�ӣ�оƬϵͳ����ʱ�ӣ������ⲿ���壩
  //���ö�ʱ��ʱ��Դ
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
	
  // ��ʼ����ʱ�����벶������ģ�飬ʹ��IC��ؼĴ���  
  if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
	
  /*sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;    //��ģʽ��������ź�TRGO������������ʱ�����λ�ź�
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;//�ر�����ͬ��ģʽ����ʱ������������ʱ����������
  // д����ģʽͬ������
	if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }*/
	
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;   //�����ԣ������ش�������
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;         // CH2ֱ�Ӷ�ȡPA1����echo�ź�
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;                   //���벶��Ԥ��Ƶ�������ź�ÿ1�����ش���һ�β��񣬲���Ƶ
  sConfigIC.ICFilter = 0; //�����˲�ϵ��0�����������˲������ŵ�ƽֱ�Ӳ���
	// �����沶��������õ�TIM2ͨ��2
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}
/* TIM7 init function */
void MX_TIM7_Init(void)
{

  /* USER CODE BEGIN TIM7_Init 0 */

  /* USER CODE END TIM7_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM7_Init 1 */

  /* USER CODE END TIM7_Init 1 */
  htim7.Instance = TIM7;
  htim7.Init.Prescaler = 71;
  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim7.Init.Period = 9999;
  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM7_Init 2 */

  /* USER CODE END TIM7_Init 2 */

}

//���û��޸ĵ������庯��
void HAL_TIM_Base_MspInit(TIM_HandleTypeDef* tim_baseHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(tim_baseHandle->Instance==TIM2)
  {
  /* USER CODE BEGIN TIM2_MspInit 0 */

  /* USER CODE END TIM2_MspInit 0 */
    /* TIM2 clock enable */
    __HAL_RCC_TIM2_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**TIM2 GPIO Configuration
    PA1     ------> TIM2_CH2
    */
    GPIO_InitStruct.Pin = GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* TIM2 interrupt Init */
    HAL_NVIC_SetPriority(TIM2_IRQn, 4, 0);//�� TIM2 �����ж�����������ռ���ȼ� 4�������ȼ� 0������ TIM2 �жϺ����������ж�˭��ִ�С�
    HAL_NVIC_EnableIRQ(TIM2_IRQn);        //���� CPU ������ TIM2 �����ж����󲢽����жϷ�������
			                                    //����2��ֻ�� CPU �ܲ����յ� TIM2 ���ж��źţ����� TIM2 �ڲ���һ���жϣ����� / ���� / �Ƚϣ�
  /* USER CODE BEGIN TIM2_MspInit 1 */

  /* USER CODE END TIM2_MspInit 1 */
  }
  else if(tim_baseHandle->Instance==TIM7)
  {
  /* USER CODE BEGIN TIM7_MspInit 0 */

  /* USER CODE END TIM7_MspInit 0 */
    /* TIM7 clock enable */
    __HAL_RCC_TIM7_CLK_ENABLE();

    /* TIM7 interrupt Init */
    HAL_NVIC_SetPriority(TIM7_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);
  /* USER CODE BEGIN TIM7_MspInit 1 */

  /* USER CODE END TIM7_MspInit 1 */
  }
}

void HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef* tim_baseHandle)
{

  if(tim_baseHandle->Instance==TIM2)
  {
  /* USER CODE BEGIN TIM2_MspDeInit 0 */

  /* USER CODE END TIM2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM2_CLK_DISABLE();

    /**TIM2 GPIO Configuration
    PA1     ------> TIM2_CH2
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_1);

    /* TIM2 interrupt Deinit */
    HAL_NVIC_DisableIRQ(TIM2_IRQn);
  /* USER CODE BEGIN TIM2_MspDeInit 1 */

  /* USER CODE END TIM2_MspDeInit 1 */
  }
  else if(tim_baseHandle->Instance==TIM7)
  {
  /* USER CODE BEGIN TIM7_MspDeInit 0 */

  /* USER CODE END TIM7_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM7_CLK_DISABLE();

    /* TIM7 interrupt Deinit */
    HAL_NVIC_DisableIRQ(TIM7_IRQn);
  /* USER CODE BEGIN TIM7_MspDeInit 1 */

  /* USER CODE END TIM7_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
