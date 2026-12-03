/**
  ******************************************************************************
  * @file    vga_test.c
  * @brief   Implementação do módulo de teste de linearidade VGA (640x480 @ 60Hz)
  *          para validação dos 16 bits do DAC R-2R (5R + 6G + 5B) no STM32H750.
  ******************************************************************************
  */

#include "vga_test.h"
#include "dcmi.h"
#include <string.h>

#if ENABLE_VGA_TEST

extern volatile uint8_t g_hsi_fallback;

/* Framebuffer na AXI SRAM (512 KB, 0x24000000) */
uint8_t vga_framebuffer[VGA_WIDTH * VGA_HEIGHT] __attribute__((section(".axi_sram"), aligned(32)));

/* Tabela de 192 entradas de cores para teste de linearidade dos 4 canais */
static uint32_t vga_linearity_clut[192];

LTDC_HandleTypeDef hltdc;

/**
  * @brief Inicializa a tabela de linearidade CLUT:
  *        - Degraus 0..63:   Escada Cinza (R: 5b, G: 6b, B: 5b)
  *        - Degraus 64..95:  Escada Vermelha isolada (32 degraus)
  *        - Degraus 96..159: Escada Verde isolada (64 degraus nativos RGB565)
  *        - Degraus 160..191:Escada Azul isolada (32 degraus)
  */
static void VGA_InitLinearityCLUT(void)
{
  /* Rampa 0 (0..63): Escada de Cinza sintetizada */
  for (uint32_t s = 0; s < 64; s++)
  {
    uint32_t s_32 = s / 2; // 0..31 para R e B
    /* Vermelho em 5 bits nativos (RGB565): R7(PE15), R6(PB1), R5(PC0), R4(PA5), R3(PB0) */
    uint8_t r = (uint8_t)(s_32 << 3);
    /* Verde em 6 bits (RGB565):
     * s bit 0 -> bit 2 (PE9  - LTDC_G2, LSB, peso 1)
     * s bit 1 -> bit 3 (PE11 - LTDC_G3, peso 2)
     * s bit 2 -> bit 4 (PB10 - LTDC_G4, peso 4)
     * s bit 3 -> bit 5 (PB11 - LTDC_G5, peso 8)
     * s bit 4 -> bit 6 (PC7  - LTDC_G6, peso 16)
     * s bit 5 -> bit 7 (PD3  - LTDC_G7, MSB, peso 32)
     */
    uint8_t g = (uint8_t)(s << 2);
    uint8_t b = (uint8_t)(s_32 << 3);

    vga_linearity_clut[s] = ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
  }

  /* Rampa 1 (64..95): Escada Vermelha isolada (32 degraus nativos R7..R3) */
  for (uint32_t s = 0; s < 32; s++)
  {
    uint8_t r = (uint8_t)(s << 3);
    vga_linearity_clut[64 + s] = ((uint32_t)r << 16);
  }

  /* Rampa 2 (96..159): Escada Verde isolada de 64 degraus */
  for (uint32_t s = 0; s < 64; s++)
  {
    uint8_t g = (uint8_t)(s << 2);
    vga_linearity_clut[96 + s] = ((uint32_t)g << 8);
  }

  /* Rampa 3 (160..191): Escada Azul isolada (32 degraus) */
  for (uint32_t s = 0; s < 32; s++)
  {
    uint8_t b = (uint8_t)(s << 3);
    vga_linearity_clut[160 + s] = (uint32_t)b;
  }
}

/**
  * @brief Preenche o buffer com o padrão das 4 rampas horizontais:
  *        Linhas   0 a 119: Cinza (64 degraus, 10 px cada)
  *        Linhas 120 a 239: Vermelho (32 degraus, 20 px cada)
  *        Linhas 240 a 359: Verde (64 degraus, 10 px cada)
  *        Linhas 360 a 479: Azul (32 degraus, 20 px cada)
  */
static void VGA_GenerateLinearityPattern(uint8_t *fb, uint32_t width, uint32_t height)
{
  uint32_t band_height = height / 4;  // 120 linhas por rampa

  for (uint32_t y = 0; y < height; y++)
  {
    uint8_t ramp_idx = (uint8_t)(y / band_height);
    if (ramp_idx > 3) ramp_idx = 3;
    uint8_t *line = fb + (y * width);

    if (ramp_idx == 0) /* Rampa 0: Cinza */
    {
      for (uint32_t x = 0; x < width; x++)
      {
        uint8_t step = (uint8_t)(x / 10);
        if (step > 63) step = 63;
        line[x] = step;
      }
    }
    else if (ramp_idx == 1) /* Rampa 1: Vermelho */
    {
      for (uint32_t x = 0; x < width; x++)
      {
        uint8_t step = (uint8_t)(x / 20);
        if (step > 31) step = 31;
        line[x] = (uint8_t)(64 + step);
      }
    }
    else if (ramp_idx == 2) /* Rampa 2: Verde */
    {
      for (uint32_t x = 0; x < width; x++)
      {
        uint8_t step = (uint8_t)(x / 10);
        if (step > 63) step = 63;
        line[x] = (uint8_t)(96 + step);
      }
    }
    else /* Rampa 3: Azul */
    {
      for (uint32_t x = 0; x < width; x++)
      {
        uint8_t step = (uint8_t)(x / 20);
        if (step > 31) step = 31;
        line[x] = (uint8_t)(160 + step);
      }
    }
  }
}

/**
  * @brief Rotaciona dinamicamente a paleta de cores (efeito animado de deslocamento)
  */
void VGA_Test_Rotate(void)
{
  static uint8_t shift = 0;
  shift = (shift + 1) & 0x3F; // modulo 64

  uint32_t rotated_clut[192];

  /* Rampa 0: Cinza (64 degraus) */
  for (uint32_t s = 0; s < 64; s++)
  {
    rotated_clut[s] = vga_linearity_clut[(s + shift) & 0x3F];
  }

  /* Rampa 1: Vermelho (32 degraus) */
  for (uint32_t s = 0; s < 32; s++)
  {
    rotated_clut[64 + s] = vga_linearity_clut[64 + ((s + (shift / 2)) & 0x1F)];
  }

  /* Rampa 2: Verde (64 degraus) */
  for (uint32_t s = 0; s < 64; s++)
  {
    rotated_clut[96 + s] = vga_linearity_clut[96 + ((s + shift) & 0x3F)];
  }

  /* Rampa 3: Azul (32 degraus) */
  for (uint32_t s = 0; s < 32; s++)
  {
    rotated_clut[160 + s] = vga_linearity_clut[160 + ((s + (shift / 2)) & 0x1F)];
  }

  HAL_LTDC_ConfigCLUT(&hltdc, rotated_clut, 192, LTDC_LAYER_1);
}

/**
  * @brief Inicialização do periférico LTDC para saída VGA 640x480 @ 60Hz
  */
void VGA_Test_Init(void)
{
  LTDC_LayerCfgTypeDef pLayerCfg = {0};

  /* Interrompe captura DCMI apenas se o periférico já tiver sido inicializado */
  if (hdcmi.Instance == DCMI)
  {
    HAL_DCMI_Stop(&hdcmi);
  }

  /* Inicializa toda a seção .axi_sram (NOLOAD) com escritas alinhadas de 64 bits
   * para gravar síndromes ECC válidos de 64 bits antes de escritas byte-a-byte (STRB) */
  uint64_t *fb64 = (uint64_t *)vga_framebuffer;
  for (uint32_t i = 0; i < (sizeof(vga_framebuffer) / sizeof(uint64_t)); i++)
  {
    fb64[i] = 0ULL;
  }
  __DSB();

  /* Preenche framebuffer com o padrão de teste */
  VGA_GenerateLinearityPattern(vga_framebuffer, VGA_WIDTH, VGA_HEIGHT);

  /* Garante consistência de cache */
  SCB_CleanDCache_by_Addr((uint32_t *)vga_framebuffer, sizeof(vga_framebuffer));

  /* Configuração dos parâmetros de sincronismo VGA 640x480 @ 60Hz */
  hltdc.Instance = LTDC;
  hltdc.Init.HSPolarity = LTDC_HSPOLARITY_AL;
  hltdc.Init.VSPolarity = LTDC_VSPOLARITY_AL;
  hltdc.Init.DEPolarity = LTDC_DEPOLARITY_AL;
  hltdc.Init.PCPolarity = LTDC_PCPOLARITY_IPC;

  /* VGA Timings: HSW=96, HBP=48, Active=640, HFP=16 (Total=800)
   *              VSW=2,  VBP=33, Active=480, VFP=10 (Total=525) */
  hltdc.Init.HorizontalSync = 96 - 1;
  hltdc.Init.AccumulatedHBP = 96 + 48 - 1;
  hltdc.Init.AccumulatedActiveW = 96 + 48 + 640 - 1;
  hltdc.Init.TotalWidth = 96 + 48 + 640 + 16 - 1;

  hltdc.Init.VerticalSync = 2 - 1;
  hltdc.Init.AccumulatedVBP = 2 + 33 - 1;
  hltdc.Init.AccumulatedActiveH = 2 + 33 + 480 - 1;
  hltdc.Init.TotalHeigh = 2 + 33 + 480 + 10 - 1;

  hltdc.Init.Backcolor.Red = 0;
  hltdc.Init.Backcolor.Green = 0;
  hltdc.Init.Backcolor.Blue = 0;

  if (HAL_LTDC_Init(&hltdc) != HAL_OK)
  {
    Error_Handler();
  }

  /* Configuração da Camada 1: Modo L8 (Indexado 8 bits) */
  pLayerCfg.WindowX0 = 0;
  pLayerCfg.WindowX1 = 640;
  pLayerCfg.WindowY0 = 0;
  pLayerCfg.WindowY1 = 480;
  pLayerCfg.PixelFormat = LTDC_PIXEL_FORMAT_L8;
  pLayerCfg.Alpha = 255;
  pLayerCfg.Alpha0 = 0;
  pLayerCfg.BlendingFactor1 = LTDC_BLENDING_FACTOR1_CA;
  pLayerCfg.BlendingFactor2 = LTDC_BLENDING_FACTOR2_CA;
  pLayerCfg.FBStartAdress = (uint32_t)vga_framebuffer;
  pLayerCfg.ImageWidth = 640;
  pLayerCfg.ImageHeight = 480;
  pLayerCfg.Backcolor.Red = 0;
  pLayerCfg.Backcolor.Green = 0;
  pLayerCfg.Backcolor.Blue = 0;

  if (HAL_LTDC_ConfigLayer(&hltdc, &pLayerCfg, LTDC_LAYER_1) != HAL_OK)
  {
    Error_Handler();
  }

  /* Configuração da CLUT (192 cores) */
  VGA_InitLinearityCLUT();
  if (HAL_LTDC_ConfigCLUT(&hltdc, vga_linearity_clut, 192, LTDC_LAYER_1) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_LTDC_EnableCLUT(&hltdc, LTDC_LAYER_1) != HAL_OK)
  {
    Error_Handler();
  }

  /* Acende o LED azul onboard E3 (PE3) confirmando LTDC inicializado e ativo */
  HAL_GPIO_WritePin(E3_GPIO_Port, E3_Pin, GPIO_PIN_SET);
}

/**
  * @brief Executa um ciclo de teste com temporização, heartbeat no LED E3 (PE3) e rotação da paleta
  */
void VGA_Test_Run(void)
{
  if (g_hsi_fallback == 0)
  {
    /* HSE 25 MHz OK: piscada lenta constante (500 ms por estado = 1 Hz, rotação a cada 1.5s) */
    for (int step = 0; step < 3; step++)
    {
      HAL_Delay(500);
      HAL_GPIO_TogglePin(E3_GPIO_Port, E3_Pin);
    }
  }
  else
  {
    /* Fallback HSI 64 MHz ativo: pulso duplo no LED E3 a cada 1.5s */
    HAL_GPIO_WritePin(E3_GPIO_Port, E3_Pin, GPIO_PIN_SET);
    HAL_Delay(150);
    HAL_GPIO_WritePin(E3_GPIO_Port, E3_Pin, GPIO_PIN_RESET);
    HAL_Delay(150);
    HAL_GPIO_WritePin(E3_GPIO_Port, E3_Pin, GPIO_PIN_SET);
    HAL_Delay(150);
    HAL_GPIO_WritePin(E3_GPIO_Port, E3_Pin, GPIO_PIN_RESET);
    HAL_Delay(1050);
  }
  VGA_Test_Rotate();
}

/**
  * @brief Inicialização do hardware de baixo nível (MSP) para o LTDC:
  *        - Clock PLL3R configurado para 25.200 MHz
  *        - Habilitação de clocks dos barramentos e GPIOs
  *        - Mapeamento completo dos pinos da rede R-2R e sincronismos
  */
void HAL_LTDC_MspInit(LTDC_HandleTypeDef* ltdcHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  if (ltdcHandle->Instance == LTDC)
  {
    /* 1. Clock do Pixel LTDC via PLL3R = 25.200 MHz exatos (VGA 640x480 @ 60Hz VESA):
     * - Modo normal (HSE 25 MHz): 25 MHz / M(5) * N(126) / R(25) = 25.200 MHz
     * - Fallback (HSI 64 MHz):    64 MHz / M(16) * N(126) / R(20) = 25.200 MHz */
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_LTDC;
    if (g_hsi_fallback == 0)
    {
      PeriphClkInitStruct.PLL3.PLL3M = 5;
      PeriphClkInitStruct.PLL3.PLL3N = 126;
      PeriphClkInitStruct.PLL3.PLL3P = 2;
      PeriphClkInitStruct.PLL3.PLL3Q = 2;
      PeriphClkInitStruct.PLL3.PLL3R = 25;
    }
    else
    {
      PeriphClkInitStruct.PLL3.PLL3M = 16;
      PeriphClkInitStruct.PLL3.PLL3N = 126;
      PeriphClkInitStruct.PLL3.PLL3P = 2;
      PeriphClkInitStruct.PLL3.PLL3Q = 2;
      PeriphClkInitStruct.PLL3.PLL3R = 20;
    }
    PeriphClkInitStruct.PLL3.PLL3RGE = RCC_PLL3VCIRANGE_2;
    PeriphClkInitStruct.PLL3.PLL3VCOSEL = RCC_PLL3VCOWIDE;
    PeriphClkInitStruct.PLL3.PLL3FRACN = 0;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
    {
      Error_Handler();
    }

    /* 2. Habilitação dos Clocks de Periféricos e Portas */
    __HAL_RCC_LTDC_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    /* Configuração comum de saída em velocidade MEDIUM (folga para 25.2 MHz com menos EMI/crosstalk) */
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
    GPIO_InitStruct.Alternate = GPIO_AF14_LTDC;

    /* PORTA A: PA3 (B5), PA4 (VSYNC), PA5 (R4) */
    GPIO_InitStruct.Pin = GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PORTA B em AF14: PB8 (B6), PB9 (B7), PB10 (G4), PB11 (G5) — PB15 livre para TVP5150 SCL */
    GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11;
    GPIO_InitStruct.Alternate = GPIO_AF14_LTDC;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* PORTA B em AF9:
     * PB0 (LTDC_R3) e PB1 (LTDC_R6) exigem estritamente AF9 no STM32H750 LQFP100! */
    GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    GPIO_InitStruct.Alternate = GPIO_AF9_LTDC;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* Restaura AF14 para as demais portas */
    GPIO_InitStruct.Alternate = GPIO_AF14_LTDC;

    /* PORTA C: PC0 (R5), PC6 (HSYNC), PC7 (G6) */
    GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_6 | GPIO_PIN_7;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /* PORTA D: PD3 (LTDC_G7 MSB — único pino G7 no STM32H750 LQFP100) e PD10 (B3) */
    GPIO_InitStruct.Pin = GPIO_PIN_3 | GPIO_PIN_10;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    /* PORTA E: PE9 (G2), PE11 (G3), PE12 (B4), PE15 (R7) */
    GPIO_InitStruct.Pin = GPIO_PIN_9 | GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_15;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
  }
}

void HAL_LTDC_MspDeInit(LTDC_HandleTypeDef* ltdcHandle)
{
  if (ltdcHandle->Instance == LTDC)
  {
    __HAL_RCC_LTDC_CLK_DISABLE();

    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5);
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11);
    HAL_GPIO_DeInit(GPIOC, GPIO_PIN_0 | GPIO_PIN_6 | GPIO_PIN_7);
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_3 | GPIO_PIN_10);
    HAL_GPIO_DeInit(GPIOE, GPIO_PIN_9 | GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_15);
  }
}

#else

/* Stubs se teste estiver desativado */
void VGA_Test_Init(void) {}
void VGA_Test_Run(void) {}
void VGA_Test_Rotate(void) {}

#endif
