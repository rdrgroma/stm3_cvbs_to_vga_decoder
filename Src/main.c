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
#include "dcmi.h"
#include "dma.h"
#include "dma2d.h"
#include "i2c.h"
#include "rtc.h"
#include "spi.h"
#include "tim.h"
#include "gpio.h"
#include <stdio.h>
#include <string.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "lcd.h" // Substitua pelo nome correto da sua biblioteca (ex: ssd1306.h)
#include <string.h>
#include "vga_test.h"
#include "vga_converter.h"
// #include "font.h"   // Muitas bibliotecas exigem o include de fontes separadamente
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
/* O display LCD ST7735 SPI foi removido do circuito; buffers legados desativados (0 bytes de RAM) */
#define ENABLE_LEGACY_LCD 0

#if ENABLE_LEGACY_LCD
#define LCD_WIDTH 160
#define LCD_HEIGHT 80
#define PIXELS (LCD_WIDTH * LCD_HEIGHT)
#define FRAME_SIZE_YUV (LCD_WIDTH * LCD_HEIGHT * 2) // YUV422 exige 2 bytes por pixel
#define FRAME_SIZE_RGB (LCD_WIDTH * LCD_HEIGHT)     // Matriz tipo uint16_t (2 bytes por slot)

uint8_t yuv_buffer[2][FRAME_SIZE_YUV] __attribute__((section(".axi_sram"), aligned(32)));
uint16_t rgb565_buffer[2][FRAME_SIZE_RGB] __attribute__((section(".axi_sram"), aligned(32)));

#define BT656_LINES_TO_CAPTURE 200
#define BT656_FRAME_BYTES      (720 * BT656_LINES_TO_CAPTURE * 2)
uint8_t yuv_full_frame[BT656_FRAME_BYTES] __attribute__((section(".axi_sram"), aligned(32)));
#endif

volatile uint32_t dcmi_frame_count = 0; // variável para teste do DCMI
volatile uint8_t write_idx = 0;         // Buffer que o DCMI está preenchendo
volatile uint8_t read_idx = 1;          // Buffer que o DMA2D/SPI está processando
volatile uint8_t frame_ready = 0;

// Variáveis externas geradas pelo CubeMX que usaremos nas funções
extern DMA2D_HandleTypeDef hdma2d;
extern DCMI_HandleTypeDef hdcmi;
extern SPI_HandleTypeDef hspi4;
extern I2C_HandleTypeDef hi2c1;

extern ST7735_Object_t st7735_pObj;
extern ST7735_IO_t st7735_pIO;
extern ST7735_Ctx_t ST7735Ctx;

// Endereços 8-bit do TVP5150
#define TVP5150_ADDR_PRIMARY (0xBA)
#define TVP5150_ADDR_SECONDARY (0xB8)

#define TVP5150_REG_MSB_ID 0x80
#define TVP5150_REG_LSB_ID 0x81
#define TVP5150_REG_REV_ID 0x82
#define TVP5150_REG_STATUS_1 0x88

uint8_t tvp5150_i2c_addr = 0;
volatile uint8_t g_hsi_fallback = 0;
volatile uint8_t g_vos0_active = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void MPU_Config(void)
{
    MPU_Region_InitTypeDef MPU_InitStruct = {0};

    // 1. Desativa a MPU para reconfigurar
    HAL_MPU_Disable();

    // 2. Região 0: Proteção especulativa padrão Cortex-M7 (4 GB, SubRegionDisable 0x87)
    // Impede prefetches especulativos em barramentos externos não mapeados
    MPU_InitStruct.Enable           = MPU_REGION_ENABLE;
    MPU_InitStruct.Number           = MPU_REGION_NUMBER0;
    MPU_InitStruct.BaseAddress      = 0x0;
    MPU_InitStruct.Size             = MPU_REGION_SIZE_4GB;
    MPU_InitStruct.SubRegionDisable = 0x87;
    MPU_InitStruct.TypeExtField     = MPU_TEX_LEVEL0;
    MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
    MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
    MPU_InitStruct.IsShareable      = MPU_ACCESS_SHAREABLE;
    MPU_InitStruct.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
    MPU_InitStruct.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
    HAL_MPU_ConfigRegion(&MPU_InitStruct);

    // 3. Região 1: AXI SRAM (0x24000000 - 512 KB) Non-Cacheable
    // Aloca vga_fb_top (Layer 1 LTDC) e dcmi_ring_buf (DMA1_Stream1 do DCMI)
    MPU_InitStruct.Enable           = MPU_REGION_ENABLE;
    MPU_InitStruct.Number           = MPU_REGION_NUMBER1;
    MPU_InitStruct.BaseAddress      = 0x24000000;
    MPU_InitStruct.Size             = MPU_REGION_SIZE_512KB;
    MPU_InitStruct.SubRegionDisable = 0x00;
    MPU_InitStruct.TypeExtField     = MPU_TEX_LEVEL1;
    MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
    MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
    MPU_InitStruct.IsShareable      = MPU_ACCESS_SHAREABLE;
    MPU_InitStruct.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
    MPU_InitStruct.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
    HAL_MPU_ConfigRegion(&MPU_InitStruct);

    // 4. Região 2: RAM_D2 SRAM1 + SRAM2 (0x30000000 - 256 KB) Non-Cacheable
    // Aloca vga_fb_bot (Layer 2 LTDC)
    MPU_InitStruct.Enable           = MPU_REGION_ENABLE;
    MPU_InitStruct.Number           = MPU_REGION_NUMBER2;
    MPU_InitStruct.BaseAddress      = 0x30000000;
    MPU_InitStruct.Size             = MPU_REGION_SIZE_256KB;
    MPU_InitStruct.SubRegionDisable = 0x00;
    MPU_InitStruct.TypeExtField     = MPU_TEX_LEVEL1;
    MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
    MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
    MPU_InitStruct.IsShareable      = MPU_ACCESS_SHAREABLE;
    MPU_InitStruct.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
    MPU_InitStruct.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
    HAL_MPU_ConfigRegion(&MPU_InitStruct);

    // 5. Região 3: RAM_D2 SRAM3 (0x30040000 - 32 KB) Non-Cacheable (completa os 288 KB de RAM_D2)
    MPU_InitStruct.Enable           = MPU_REGION_ENABLE;
    MPU_InitStruct.Number           = MPU_REGION_NUMBER3;
    MPU_InitStruct.BaseAddress      = 0x30040000;
    MPU_InitStruct.Size             = MPU_REGION_SIZE_32KB;
    MPU_InitStruct.SubRegionDisable = 0x00;
    MPU_InitStruct.TypeExtField     = MPU_TEX_LEVEL1;
    MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
    MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
    MPU_InitStruct.IsShareable      = MPU_ACCESS_SHAREABLE;
    MPU_InitStruct.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
    MPU_InitStruct.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
    HAL_MPU_ConfigRegion(&MPU_InitStruct);

    // 6. Reativa a MPU mantendo a proteção padrão para o resto do mapa
    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void MX_I2C1_Init(void);
void MX_DMA2D_Init(void);

HAL_StatusTypeDef TVP5150_WriteReg(uint8_t reg, uint8_t val)
{
    return SoftI2C_Mem_Write8(tvp5150_i2c_addr, reg, val);
}

HAL_StatusTypeDef TVP5150_ReadReg(uint8_t reg, uint8_t *val)
{
    return SoftI2C_Mem_Read8(tvp5150_i2c_addr, reg, val);
}

#if ENABLE_LEGACY_LCD

/**
 * @brief Converte um pixel individual YUV para o formato RGB565 (16 bits)
 *        com ajuste de saturação e ordem de bytes para o ST7735 (SPI MSB first).
 */
static inline uint16_t YUV_To_RGB565_Pixel(int y, int u, int v)
{
    // Coeficientes inteiros padrão ITU-R BT.601
    int c = y - 16;
    int d = u - 128;
    int e = v - 128;
    int r = (298 * c + 409 * e + 128) >> 8;
    int g = (298 * c - 100 * d - 208 * e + 128) >> 8;
    int b = (298 * c + 516 * d + 128) >> 8;
    // Saturação entre 0 e 255
    if (r < 0) r = 0; else if (r > 255) r = 255;
    if (g < 0) g = 0; else if (g > 255) g = 255;
    if (b < 0) b = 0; else if (b > 255) b = 255;
    // Formato RGB565: 5 bits R, 6 bits G, 5 bits B
    uint16_t rgb = (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
    // Inverte os bytes (Big Endian para envio direto pela SPI do ST7735)
    return (uint16_t)((rgb >> 8) | (rgb << 8));
}
/**
 * @brief Exibe o frame YUV capturado na tela do LCD ST7735 (160x80)
 * @param yuv_src Ponteiro para o buffer YUV422 na AXI SRAM
 * @param src_line_width Largura da linha original (720 para BT.656 padrão ou 160 se recortado)
 * @param total_lines Número de linhas capturadas
 */

// Exibe a imagem redimensionada (squeeze)

void LCD_Display_YUV422_Frame(uint8_t *yuv_src, uint32_t src_line_width, uint32_t total_lines)
{
    uint16_t *lcd_dst = rgb565_buffer[0]; // Buffer temporário RGB565 (160x80)
    uint32_t stride_bytes = src_line_width * 2; // Cada pixel YUV422 ocupa 2 bytes
    // 1. Converte e redimensiona para 160x80 pixels
    uint32_t x_scale = (src_line_width << 16) / LCD_WIDTH;
    for (uint32_t y = 0; y < LCD_HEIGHT; y++)
    {
        // Mapeamento vertical: se houver mais linhas que 80, subamostra
        uint32_t src_y = (total_lines > LCD_HEIGHT) ? ((y * total_lines) / LCD_HEIGHT) : y;
        uint8_t *line_ptr = yuv_src + (src_y * stride_bytes);
        for (uint32_t x = 0; x < LCD_WIDTH; x++)
        {
            // Mapeamento horizontal: mapeia 160 colunas a partir da largura de entrada
            uint32_t src_x = (x * x_scale) >> 16;
            // No YUV422 (Cb0, Y0, Cr0, Y1), cada par de pixels (2 pixels = 4 bytes) compartilha U e V
            uint32_t pair_idx = (src_x & ~1) * 2;
            
            int u = line_ptr[pair_idx + 0]; // U correto (Cb)
            int v = line_ptr[pair_idx + 2]; // V correto (Cr)
            int luma = (src_x & 1) ? line_ptr[pair_idx + 3] : line_ptr[pair_idx + 1];

            lcd_dst[y * LCD_WIDTH + x] = YUV_To_RGB565_Pixel(luma, u, v);
        }
    }
    // 2. Transfere os 160x80 pixels convertidos para o display LCD
    ST7735_FillRGBRect(&st7735_pObj, 0, 0, (uint8_t *)lcd_dst, LCD_WIDTH, LCD_HEIGHT);
}

/**
 * @brief Gera barras de cores sintéticas em YUV422 na memória para testar o display
 */
void Generate_Synthetic_ColorBars(uint8_t *dst, uint32_t width, uint32_t height)
{
    // Cores padrão (Y, U, V): Branco, Amarelo, Ciano, Verde, Magenta, Vermelho, Azul, Preto
    const uint8_t bars[8][3] = {
        {235, 128, 128}, // Branco
        {210,  16, 146}, // Amarelo
        {170, 166,  16}, // Ciano
        {145,  54,  34}, // Verde
        {106, 202, 222}, // Magenta
        { 81,  90, 240}, // Vermelho
        { 41, 240, 110}, // Azul
        { 16, 128, 128}  // Preto
    };
    uint32_t bar_width = width / 8;
    for (uint32_t y = 0; y < height; y++)
    {
        uint8_t *line = dst + (y * width * 2);
        for (uint32_t x = 0; x < width; x += 2)
        {
            uint32_t bar_idx = (x / bar_width) % 8;
            uint8_t luma = bars[bar_idx][0];
            uint8_t u    = bars[bar_idx][1];
            uint8_t v    = bars[bar_idx][2];
            // Sequência YUV422: U0, Y0, V0, Y1
            line[x * 2 + 0] = u;
            line[x * 2 + 1] = luma;
            line[x * 2 + 2] = v;
            line[x * 2 + 3] = luma;
        }
    }
}

void Test_Capture_And_Display_On_LCD(void)
{
    // =========================================================================
    // ETAPA 1: PINTAR BARRAS DE COR SINTÉTICAS (3 SEGUNDOS)
    // Valida o display LCD e a rotina de conversão YUV422 -> RGB565
    // =========================================================================
    // Generate_Synthetic_ColorBars(yuv_full_frame, 720, 80);
    // LCD_Display_YUV422_Frame(yuv_full_frame, 720, 80);
    //HAL_Delay(3000);

    // =========================================================================
    // ETAPA 2: RESOLVER O ENDEREÇO I2C DO TVP5150 (ESSENCIAL!)
    // =========================================================================

    if (tvp5150_i2c_addr == 0)
    {
        if (SoftI2C_IsDeviceReady(TVP5150_ADDR_PRIMARY, 2) == HAL_OK)
        {
            tvp5150_i2c_addr = TVP5150_ADDR_PRIMARY;
        }
        else if (SoftI2C_IsDeviceReady(TVP5150_ADDR_SECONDARY, 2) == HAL_OK)
        {
            tvp5150_i2c_addr = TVP5150_ADDR_SECONDARY;
        }
        else
        {
            LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)"ERRO: TVP SEM I2C");
            return;
        }
    }

    // =========================================================================
    // ETAPA 3: CONFIGURAR O TVP5150 PARA OPERAÇÃO COM A CÂMERA
    // =========================================================================
    static uint8_t tvp_configured = 0;
    if (!tvp_configured)
    {
        TVP5150_WriteReg(0x02, 0x00); // 0x00 = Operação normal
        TVP5150_WriteReg(0x03, 0x2D); // Ativa PCLK e YOUT[7:0]
        TVP5150_WriteReg(0x0D, 0x47); // 0x47 = ITU-R BT.656 padrão (8-bit YCbCr 27MHz sync embutido)
        TVP5150_WriteReg(0x0F, 0x02); // Saídas ativas (desabilita High-Z)
        TVP5150_WriteReg(0x06, 0x11); // Threshold minimo pro Color Killer (evita piscar P&B)
        TVP5150_WriteReg(0x01, 0x05); // AGC padrao do driver Linux
        TVP5150_WriteReg(0x03, 0x2D); // MISC CTL
        
        // ATENÇÃO: Força o padrão para NTSC (0x02). Se a imagem ficar P&B, tente PAL-M (0x06) ou PAL (0x04)
        TVP5150_WriteReg(0x28, 0x02); // NTSC 

        // Força a entrada para AIP1A (geralmente onde o RCA amarelo está ligado no módulo verde/azul)
        TVP5150_WriteReg(0x00, 0x00); // AIP1A CORRETO 
        
        tvp_configured = 1;
        
        // Aguarda 1 segundo na PRIMEIRA VEZ para o AGC (Controle de Ganho) e o PLL estabilizarem o sinal
        HAL_Delay(1000);
    }

    uint8_t reg88 = 0, reg8c = 0;
    TVP5150_ReadReg(TVP5150_REG_STATUS_1, &reg88);
    TVP5150_ReadReg(0x8C, &reg8c);
    //char status_msg[32];
    //sprintf(status_msg, "L:%d H:%d V:%d S:%d", (reg88 & 1), (reg88 >> 1) & 1, (reg88 >> 2) & 1, reg8c & 0x07);
    //LCD_ShowString(2, 20, 150, 16, 16, (uint8_t *)status_msg);


    // =========================================================================
    // ETAPA 4: CONFIGURAÇÃO DO DCMI (BT.656 COM MÁSCARA 0xB0B0B0B0)
    // =========================================================================
    HAL_DCMI_Stop(&hdcmi);

    hdcmi.Init.SynchroMode      = DCMI_SYNCHRO_EMBEDDED;
    hdcmi.Init.PCKPolarity      = DCMI_PCKPOLARITY_FALLING;
    hdcmi.Init.ExtendedDataMode = DCMI_EXTEND_DATA_8B;
    hdcmi.Init.CaptureRate      = DCMI_CR_ALL_FRAME; // Descarta 1 field para remover o tremor (de-interlace 240p)
    hdcmi.Init.JPEGMode         = DCMI_JPEG_DISABLE;

    // Códigos ITU-R BT.656 canônicos
    hdcmi.Init.SyncroCode.FrameStartCode = 0xAB; // VBLANK SAV (Início de campo)
    hdcmi.Init.SyncroCode.FrameEndCode   = 0xB6; // VBLANK EAV (Fim de campo)
    hdcmi.Init.SyncroCode.LineStartCode  = 0x80; // SAV de linha ativa
    hdcmi.Init.SyncroCode.LineEndCode    = 0x9D; // EAV de linha ativa

    // FORCE RESET do hardware DCMI para garantir que o FIFO interno (32-bits)
    // seja completamente esvaziado. Se sobrarem 1 ou 2 bytes de um frame anterior,
    // todo o YUV do próximo frame sofre um "shift", invertendo brilho e cor (psicodélico)!
    __HAL_RCC_DCMI_FORCE_RESET();
    __HAL_RCC_DCMI_RELEASE_RESET();
    HAL_DCMI_Init(&hdcmi);

    // MÁSCARA 0xB0B0B0B0: Ignora o bit de Campo 'F' e bits de paridade.
    hdcmi.Instance->ESUR = 0xB0B0B0B0;

    // Limpa o buffer de vídeo antes da captura
    memset(yuv_full_frame, 0x10, sizeof(yuv_full_frame));

    // Limpa flags pendentes do periférico DCMI
    __HAL_DCMI_CLEAR_FLAG(&hdcmi, DCMI_FLAG_FRAMERI | DCMI_FLAG_OVFRI | DCMI_FLAG_ERRRI);


    // =========================================================================
    // ETAPA 5: DISPARAR CAPTURA E AGUARDAR TÉRMINO VIA DMA
    // =========================================================================
    // Ativa o CROP para evitar OVERRUN. 
    // Y0 = 80 para pular as 80 linhas pretas (overscan/vblank) no topo do sinal do Wii.
    HAL_DCMI_ConfigCrop(&hdcmi, 0, 20, (720 * 2) - 1, BT656_LINES_TO_CAPTURE - 1);
    HAL_DCMI_EnableCrop(&hdcmi);

    // Dispara captura em MODO CONTINUOUS. Como o DMA está em modo NORMAL, 
    // ele vai parar sozinho após capturar exatos 6400 words (1 frame cortado).
    // Isso simula um Snapshot sem depender da máquina de estados do DCMI que pode falhar.
    if (HAL_DCMI_Start_DMA(&hdcmi, DCMI_MODE_CONTINUOUS, (uint32_t)yuv_full_frame, (720 * BT656_LINES_TO_CAPTURE * 2) / 4) != HAL_OK)
    {
        LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)"ERRO: Start DMA");
        return;
    }

    // Aguarda o DMA completar as 80 linhas (NDTR chega a 0) em até 500ms
    uint32_t timeout = HAL_GetTick() + 300;
    while ((__HAL_DMA_GET_COUNTER(hdcmi.DMA_Handle) > 0) && (HAL_GetTick() < timeout))
        ;

    HAL_DCMI_Stop(&hdcmi);

    // Valida se o DMA completou ou parou na metade
    uint32_t ndtr = __HAL_DMA_GET_COUNTER(hdcmi.DMA_Handle);
    char err[32];
    if (ndtr > 0) {
        // Verifica se houve Overrun ou Erro de Sincronismo (lendo diretamente o registrador para evitar o bug da macro do HAL)
        uint8_t ovr = (hdcmi.Instance->RISR & DCMI_FLAG_OVFRI) ? 1 : 0;
        uint8_t sync_err = (hdcmi.Instance->RISR & DCMI_FLAG_ERRRI) ? 1 : 0;
        sprintf(err, "PARC %lu %s%s", (unsigned long)(((720 * BT656_LINES_TO_CAPTURE * 2) / 4) - ndtr), ovr ? "OVR" : "", sync_err ? "ERR" : "");
        // Removido o print para não poluir a tela
    } else {
        sprintf(err, "FRAME COMPLETO!");
        // Removido o print para não poluir a tela
    }

    // Apenas copiamos o RAW para um buffer debug se precisar depois
    char debug_msg[32];
    sprintf(debug_msg, "RAW: %02X %02X %02X %02X", 
            yuv_full_frame[0], yuv_full_frame[1], 
            yuv_full_frame[2], yuv_full_frame[3]);
    // Removido o print do RAW

    // =========================================================================
    // ETAPA 6: EXIBIR O FRAME REAL CAPTURADO NO DISPLAY LCD
    // =========================================================================
    // Como ativamos o CROP para 160x80, a largura da linha fonte agora é 160 (LCD_WIDTH)
    LCD_Display_YUV422_Frame(yuv_full_frame, 720, BT656_LINES_TO_CAPTURE);
    // HAL_Delay(2000);
}

// função que verifica o barramento I2C e lê o ID do TVP5150, exibindo o resultado na tela LCD
void TVP5150_Init_Test(void)
{
    uint8_t msb = 0, lsb = 0;
    char msg[32];

    if (SoftI2C_IsDeviceReady(TVP5150_ADDR_PRIMARY, 2) == HAL_OK)
    {
        tvp5150_i2c_addr = TVP5150_ADDR_PRIMARY;
    }
    else if (SoftI2C_IsDeviceReady(TVP5150_ADDR_SECONDARY, 2) == HAL_OK)
    {
        tvp5150_i2c_addr = TVP5150_ADDR_SECONDARY;
    }
    else
    {
        // Falha: TVP5150 não respondeu a nenhum dos endereços I2C
        LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)"TVP: NAO ENCONTRADO");
        return;
    }

    // 2. Lê os registadores de ID 0x80 (MSB) e 0x81 (LSB)
    if (TVP5150_ReadReg(TVP5150_REG_MSB_ID, &msb) == HAL_OK &&
        TVP5150_ReadReg(TVP5150_REG_LSB_ID, &lsb) == HAL_OK)
    {
        uint16_t device_id = ((uint16_t)msb << 8) | lsb;

        if (device_id == 0x5150)
        {
            // Sucesso
            sprintf(msg, "TVP OK: 0x%04X", device_id);
        }
        else
        {
            // Respondeu no I2C mas retorno foi diferente de 0x5150
            sprintf(msg, "TVP ERR: 0x%04X", device_id);
        }
    }
    else
    {
        sprintf(msg, "ERRO LEITURA I2C");
    }

    // 3. Exibe a mensagem resultante na tela LCD
    LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)msg);
}

// função que lê o registador de status 0x88 do TVP5150 e exibe o resultado na tela LCD
void TVP5150_CheckStatus_LCD(void)
{
    uint8_t status = 0;
    char msg1[32];
    char msg2[32];

    // Garante que o endereço I2C do TVP5150 está resolvido
    if (tvp5150_i2c_addr == 0)
    {
        if (SoftI2C_IsDeviceReady(TVP5150_ADDR_PRIMARY, 2) == HAL_OK)
            tvp5150_i2c_addr = TVP5150_ADDR_PRIMARY;
        else if (SoftI2C_IsDeviceReady(TVP5150_ADDR_SECONDARY, 2) == HAL_OK)
            tvp5150_i2c_addr = TVP5150_ADDR_SECONDARY;
        else
        {
            LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)"I2C ERR: NO TVP");
            return;
        }
    }

    // Lê o registador de Status 1 (0x88)
    if (TVP5150_ReadReg(TVP5150_REG_STATUS_1, &status) == HAL_OK)
    {
        uint8_t video_present = (status & (1 << 0)) ? 1 : 0; // Bit 0
        uint8_t color_lock = (status & (1 << 1)) ? 1 : 0;    // Bit 1
        uint8_t is_50hz = (status & (1 << 2)) ? 1 : 0;       // Bit 2 (0=60Hz/NTSC, 1=50Hz/PAL)

        // Exibe o valor do registador em Hexadecimal
        sprintf(msg1, "REG 0x88: 0x%02X", status);
        LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)msg1);

        // Analisa e exibe o estado do sinal
        if (video_present)
        {
            sprintf(msg2, "VID:OK %s CLK:%s",
                    is_50hz ? "PAL" : "NTSC",
                    color_lock ? "OK" : "NO");
        }
        else
        {
            sprintf(msg2, "VID: SEM SINAL!");
        }

        LCD_ShowString(2, 20, 150, 16, 16, (uint8_t *)msg2);
    }
    else
    {
        LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)"ERRO LER REG 0x88");
    }
}

// função que lê o registrador 0x08 do TVP5150 e exibe o resultado na tela LCD
void TVP5150_CheckReg08_LCD(void)
{
    uint8_t orig_val = 0;
    uint8_t read_val = 0;
    uint8_t reg88_val = 0;
    const uint8_t test_val = 0x04; // Valor de teste (Ex: Peaking filter enabled)
    char msg1[32];
    char msg2[32];

    // 1. Resolve o endereço I2C se ainda estiver a 0
    if (tvp5150_i2c_addr == 0)
    {
        if (SoftI2C_IsDeviceReady(TVP5150_ADDR_PRIMARY, 2) == HAL_OK)
        {
            tvp5150_i2c_addr = TVP5150_ADDR_PRIMARY;
        }
        else if (SoftI2C_IsDeviceReady(TVP5150_ADDR_SECONDARY, 2) == HAL_OK)
        {
            tvp5150_i2c_addr = TVP5150_ADDR_SECONDARY;
        }
        else
        {
            LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)"I2C ERR: SEM TVP");
            return;
        }
    }

    // 2. Configura a entrada AIP1A, sai do modo Power Down e ativa autodetecção
    TVP5150_WriteReg(0x00, 0x00); // AIP1A CORRETO // Tente 0x00 (AIP1A) ou mude para 0x01 (AIP1B)
    TVP5150_WriteReg(0x02, 0x00); // Normal Operation
    TVP5150_WriteReg(0x03, 0x2D); // Activa Clocks e Saídas
    TVP5150_WriteReg(0x28, 0x02); // Auto-detect NTSC/PAL
    HAL_Delay(100);

    // 3. --- TESTE DE ESCRITA E LEITURA (R/W) NO REG 0x08 ---

    // Passo A: Lê o valor original
    if (TVP5150_ReadReg(0x08, &orig_val) != HAL_OK)
    {
        LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)"ERR LER REG 0x08");
        return;
    }

    // Passo B: Escreve o valor de teste
    if (TVP5150_WriteReg(0x08, test_val) != HAL_OK)
    {
        LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)"ERR ESCREVER 0x08");
        return;
    }

    // Passo C: Lê de volta e valida
    if (TVP5150_ReadReg(0x08, &read_val) == HAL_OK)
    {
        if (read_val == test_val)
        {
            // O valor gravado é exatamente igual ao valor lido!
            sprintf(msg1, "R/W 0x08: OK (0x%02X)", read_val);
        }
        else
        {
            // A gravação falhou ou o registrador não aceitou os dados
            sprintf(msg1, "R/W 0x08: ERR (0x%02X)", read_val);
        }
        LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)msg1);
    }
    else
    {
        LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)"ERR VERIF 0x08");
        return;
    }

    // Passo D: Restaura o valor original
    TVP5150_WriteReg(0x08, orig_val);

    // 4. Lê o Registador 0x88 (Status 1) para verificar presença de vídeo
    if (TVP5150_ReadReg(TVP5150_REG_STATUS_1, &reg88_val) == HAL_OK)
    {
        uint8_t vid_present = (reg88_val & (1 << 0)) ? 1 : 0;
        sprintf(msg2, "ST:0x%02X VID:%s", reg88_val, vid_present ? "OK" : "NO");
        LCD_ShowString(2, 20, 150, 16, 16, (uint8_t *)msg2);
    }
}

// função para configurar o TVP5150 para saída BT.656 (YUV422) com sincronismo embutido
void TVP5150_Config_BT656(void)
{
    // 1. Garante que o endereço I2C do TVP5150 foi descoberto
    if (tvp5150_i2c_addr == 0)
    {
        if (SoftI2C_IsDeviceReady(TVP5150_ADDR_PRIMARY, 2) == HAL_OK)
            tvp5150_i2c_addr = TVP5150_ADDR_PRIMARY;
        else if (SoftI2C_IsDeviceReady(TVP5150_ADDR_SECONDARY, 2) == HAL_OK)
            tvp5150_i2c_addr = TVP5150_ADDR_SECONDARY;
        else
            return;
    }

    TVP5150_WriteReg(0x00, 0x00); // AIP1A CORRETO // Seleciona Entrada AIP1A   
    // REG 0x02: O TVP5150 NÃO possui gerador de barras de cor! 
    // O valor 0x08 gravado aqui antes forçava um padrão de vídeo inválido (ou SECAM) 
    // em vez de NTSC, o que causava a distorção completa das cores (psicodélicas).
    // O valor 0x00 é AUTO-DETECT (NTSC/PAL).
    TVP5150_WriteReg(0x02, 0x00); // Auto-detect video standard
    TVP5150_WriteReg(0x03, 0x2D); // Ativa PCLK e YOUT[7:0]
    TVP5150_WriteReg(0x0D, 0x47); // Modo ITU-R BT.656 (sincronismo embutido)
    TVP5150_WriteReg(0x0F, 0x02); // Força saída ativa nos pinos (Sai do High-Z)
        TVP5150_WriteReg(0x06, 0x11); // Threshold minimo pro Color Killer (evita piscar P&B)
        TVP5150_WriteReg(0x01, 0x05); // AGC padrao do driver Linux
        TVP5150_WriteReg(0x03, 0x2D); // MISC CTL
    // REG 0x28: Força o padrão NTSC (M) em vez de Auto-detect (0x00).
    // Sinais analógicos podem ter flutuações e o Auto-detect do TVP5150 às vezes
    // perde o "lock" da subportadora de cor, fazendo a imagem piscar ou ficar preto/branco.
    TVP5150_WriteReg(0x28, 0x02); // 0x02 = NTSC M/J
}

void Start_DCMI_LCD_Capture(void)
{
    HAL_DCMI_ConfigCrop(&hdcmi, 280 * 2, 200, LCD_WIDTH * 2, LCD_HEIGHT);
    HAL_DCMI_EnableCrop(&hdcmi);
    HAL_DCMI_Start_DMA(&hdcmi, DCMI_MODE_SNAPSHOT, (uint32_t)yuv_buffer[write_idx], sizeof(yuv_buffer[write_idx]) / 4);
}

// função para testar a captura do DCMI e exibir o resultado no LCD
void Test_DCMI_Capture_LCD(void)
{
    char msg1[32];
    char msg2[32];

    TVP5150_Config_BT656(); // Configura o TVP5150 para saída BT.656 (YUV422) com sincronismo embutido

    // Valida se o TVP5150 respondeu no I2C
    if (tvp5150_i2c_addr == 0)
    {
        LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)"I2C ERR: SEM TVP");
        return;
    }

    // Tempo para estabilização do PLL e do gerador de barras interno
    HAL_Delay(100);

    // 2. Reseta o contador de frames
    dcmi_frame_count = 0;
    frame_ready = 0;

    // CORREÇÃO: Habilita o CROP para capturar exatamente 160x80 e evitar estouro do DMA/FIFO
    // Teste: Y0=0 para verificar se o Crop estava travando a captura
    HAL_DCMI_ConfigCrop(&hdcmi, 280 * 2, 0, (LCD_WIDTH * 2) - 1, LCD_HEIGHT - 1);
    HAL_DCMI_EnableCrop(&hdcmi);

    // 3. Inicia uma captura sem Crop (captura pura por DMA) para teste
    // HAL_DCMI_DisableCrop(&hdcmi);

    // Inicia a captura DMA para o buffer de 25.600 bytes
    HAL_DCMI_Start_DMA(&hdcmi, DCMI_MODE_SNAPSHOT, (uint32_t)yuv_buffer[0], sizeof(yuv_buffer[0]) / 4);

    // 4. Aguarda até 500ms pelo disparo da interrupção do DCMI
    uint32_t timeout = HAL_GetTick() + 300;
    while (!frame_ready && (HAL_GetTick() < timeout))
        ;

    // Desativa a captura DCMI após o teste
    HAL_DCMI_Stop(&hdcmi);

    // 5. Analisa o resultado
    if (dcmi_frame_count == 0)
    {
        // O DCMI não gerou nenhuma interrupção de término de frame
        // sprintf(msg1, "DCMI: SEM INT/CLK");
        // sprintf(msg2, "CHECAR CUBEMX 656");

        // Lê os registradores de erro brutos do DCMI
        uint32_t risr = hdcmi.Instance->RISR;
        uint32_t sr   = hdcmi.Instance->SR;

        // RISR: Bit 1 = NAV (No Sync Code), Bit 2 = ERR (Sync Error), Bit 4 = OVR (Overrun)
        sprintf(msg1, "RISR:0x%02X SR:0x%02X", (unsigned int)(risr & 0x1F), (unsigned int)(sr & 0x03));
        sprintf(msg2, "OVR:%d ERR:%d SYNC:%d", 
                (risr & DCMI_RIS_OVR_RIS) ? 1 : 0,
                (risr & DCMI_RIS_ERR_RIS) ? 1 : 0,
                (risr & DCMI_RIS_VSYNC_RIS) ? 1 : 0);
    }
    else
    {

        uint8_t b0 = yuv_buffer[0][0];
        uint8_t b1 = yuv_buffer[0][1];
        uint8_t b2 = yuv_buffer[0][2];
        uint8_t b3 = yuv_buffer[0][3];

        sprintf(msg1, "DCMI OK! FRAMES:%lu", dcmi_frame_count);
        sprintf(msg2, "RAW: %02X %02X %02X %02X", b0, b1, b2, b3);
    }

    // Exibe o resultado no LCD
    LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)msg1);
    LCD_ShowString(2, 20, 150, 16, 16, (uint8_t *)msg2);
}

extern uint16_t POINT_COLOR; // Cor do texto
extern uint16_t BACK_COLOR;  // Cor de fundo do texto

void TVP5150_Inspect_BT656_Raw_Codes(void)
{
    char msg[32];

    // Configura texto Branco sobre fundo Azul Escuro
    POINT_COLOR = 0xFFFF;
    BACK_COLOR  = 0x000F;

    ST7735_LCD_Driver.FillRect(&st7735_pObj, 0, 0, ST7735Ctx.Width, ST7735Ctx.Height, BACK_COLOR);
    LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)"--- DIAGNOSTICO ---");

    // 1. Diagnostico de Memoria RAM (Verifica se esta em 0x24xxxxxx)
    //uint32_t buf_addr = (uint32_t)raw_dcmi_buffer;
    //sprintf(msg, "ADDR: 0x%08X", (unsigned int)buf_addr);
    //LCD_ShowString(2, 18, 150, 16, 12, (uint8_t *)msg);

    // O endereço impresso DEVE começar com 0x24 (Ex: 0x24000000)
    uint32_t buf_addr = (uint32_t)yuv_buffer[0];
    sprintf(msg, "YUV ADDR: 0x%08X", (unsigned int)yuv_buffer[0]);
    LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)msg);

    if ((buf_addr & 0xFF000000) == 0x20000000)
    {
        LCD_ShowString(2, 34, 150, 16, 12, (uint8_t *)"ERRO: RAM em DTCM!");
        LCD_ShowString(2, 50, 150, 16, 12, (uint8_t *)"Mova p/ AXI SRAM");
        return;
    }
    HAL_Delay(50);

    ST7735_LCD_Driver.FillRect(&st7735_pObj, 0, 0, ST7735Ctx.Width, ST7735Ctx.Height, 0x000F);
    HAL_Delay(50);

    // --- PASSO 1: Teste de Barramento I2C ---
    LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)"1. CHECANDO I2C...");
    HAL_Delay(100);

    if (tvp5150_i2c_addr == 0)
    {
        if (SoftI2C_IsDeviceReady(TVP5150_ADDR_PRIMARY, 2) == HAL_OK)
        {
            tvp5150_i2c_addr = TVP5150_ADDR_PRIMARY;
        }
        else if (SoftI2C_IsDeviceReady(TVP5150_ADDR_SECONDARY, 2) == HAL_OK)
        {
            tvp5150_i2c_addr = TVP5150_ADDR_SECONDARY;
        }
        else
        {
            LCD_ShowString(2, 20, 150, 16, 16, (uint8_t *)"I2C: TVP AUSENTE!");
            return;
        }
    }

    // --- PASSO 2: Configuração dos Registradores ---
    LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)"2. GRAVANDO REGS..");
    HAL_Delay(100);

    if (TVP5150_WriteReg(0x00, 0x00) != HAL_OK || // Entrada AIP1A
        TVP5150_WriteReg(0x02, 0x00) != HAL_OK || // Ativa Gerador de Barras de Cor interno
        TVP5150_WriteReg(0x03, 0x0D) != HAL_OK || // Ativa saídas YOUT[7:0] e PCLK - Bit0=0 (Power Down OFF), Bit2=1 (PCLK ON), Bit3=1 (YOUT ON)
        TVP5150_WriteReg(0x0D, 0x47) != HAL_OK || // Ativa Modo ITU-R BT.656 (Sincronismo Embutido)
        TVP5150_WriteReg(0x0F, 0x02) != HAL_OK || // Habilita condução ativa nas saídas (Sai de High-Z)
        TVP5150_WriteReg(0x28, 0x02) != HAL_OK)   // Seleção automática NTSC/PAL
    {
        LCD_ShowString(2, 20, 150, 16, 16, (uint8_t *)"ERRO ESCRITA I2C");
        return;
    }

    // 3. Teste Rapido de Hardware: Verifica se o pino PA6 (PCLK) altera de estado
    uint32_t pclk_changes = 0;
    uint8_t last_state = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6);
    for (int i = 0; i < 5000; i++)
    {
        uint8_t curr_state = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6);
        if (curr_state != last_state)
        {
            pclk_changes++;
            last_state = curr_state;
        }
    }

    if (pclk_changes == 0)
    {
        LCD_ShowString(2, 34, 150, 16, 12, (uint8_t *)"FALHA: SEM PCLK PA6!");
        LCD_ShowString(2, 50, 150, 16, 12, (uint8_t *)"Verifique cabo PA6");
        LCD_ShowString(2, 66, 150, 16, 12, (uint8_t *)"ou XTAL do TVP5150");
        return;
    }

    // --- PASSO 3: Re-inicialização Segura do DCMI ---
    LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)"3. INIT DCMI...   ");

    HAL_DCMI_Stop(&hdcmi);
    // HAL_DCMI_DeInit(&hdcmi); // Desinicializa antes para evitar travamento da HAL
    
    // CONFIGURAÇÃO BRUTA: Captura direta sem decodificação de hardware
    hdcmi.Init.SynchroMode      = DCMI_SYNCHRO_EMBEDDED;
    hdcmi.Init.PCKPolarity       = DCMI_PCKPOLARITY_FALLING; // ou RISING;
    hdcmi.Init.ExtendedDataMode  = DCMI_EXTEND_DATA_8B;
    hdcmi.Init.CaptureRate       = DCMI_CR_ALL_FRAME; // Descarta 1 field para remover o tremor (de-interlace 240p)
    hdcmi.Init.JPEGMode          = DCMI_JPEG_DISABLE;

    // Definição dos códigos de sincronismo BT.656 para o DCMI do STM32
    hdcmi.Init.SyncroCode.FrameStartCode = 0x80; // Início do frame na primeira linha ativa (V=0)
    hdcmi.Init.SyncroCode.FrameEndCode   = 0xAB; // Fim do frame no início do VBLANK (V=1)
    hdcmi.Init.SyncroCode.LineStartCode  = 0x80; // SAV de linha ativa
    hdcmi.Init.SyncroCode.LineEndCode    = 0x9D; // EAV de linha ativa

    if (HAL_DCMI_Init(&hdcmi) != HAL_OK)
    {
        LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)"ERRO: HAL DCMI Init");
        return;
    }

     HAL_DCMI_Init(&hdcmi);
    // Máscara ESUR para validar os códigos exatos
    hdcmi.Instance->ESUR = 0xFFFFFFFF; // ou hdcmi.Instance->ESUR = 0xB0B0B0B0;
   

    // 4. Dispara a Captura DMA no modo SNAPSHOT (1 Frame)
    // Nota: O tamanho do buffer em palavras de 32 bits (Length / 4)
    if (HAL_DCMI_Start_DMA(&hdcmi, DCMI_MODE_SNAPSHOT, (uint32_t)yuv_buffer[0], FRAME_SIZE_YUV / 4) != HAL_OK)
    {
        LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)"ERRO: Start DMA");
        return;
    }

    // 5. Aguarda o status do registrador RISR por até 500ms
    uint32_t timeout = HAL_GetTick() + 300;
    uint32_t flags = 0;

    while (HAL_GetTick() < timeout)
    {
        flags = hdcmi.Instance->RISR;
        if (flags != 0) break; // Detectou atividade no DCMI!
    }

    sprintf(msg, "RISR: 0x%08lX", flags);
    LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)msg);

    if (flags & DCMI_RIS_FRAME_RIS) {
        LCD_ShowString(2, 20, 150, 16, 16, (uint8_t *)"FRAME CAPTURADO!");
    } else if (flags == 0) {
        LCD_ShowString(2, 20, 150, 16, 16, (uint8_t *)"RISR Zerado (Sem PCLK/AF)");
    }
}

void TVP5150_Diagnose_Data_Bus(void)
{
    char msg[32];
    uint32_t bit_changes[8] = {0};

    // 1. Configura o TVP5150 para emitir o Gerador de Barras Interno no modo BT.656
    if (tvp5150_i2c_addr == 0)
    {
        if (SoftI2C_IsDeviceReady(TVP5150_ADDR_PRIMARY, 2) == HAL_OK)
            tvp5150_i2c_addr = TVP5150_ADDR_PRIMARY;
        else if (SoftI2C_IsDeviceReady(TVP5150_ADDR_SECONDARY, 2) == HAL_OK)
            tvp5150_i2c_addr = TVP5150_ADDR_SECONDARY;
    }

    TVP5150_WriteReg(0x00, 0x00); // AIP1A CORRETO
    TVP5150_WriteReg(0x02, 0x00); // Barras de cor (Garante alternância intensa nos bits)
    TVP5150_WriteReg(0x03, 0x2D); // Ativa PCLK e YOUT[7:0]
    TVP5150_WriteReg(0x0D, 0x01); // Modo BT.656
    TVP5150_WriteReg(0x0F, 0x02); // Habilita saídas ativas
        TVP5150_WriteReg(0x06, 0x11); // Threshold minimo pro Color Killer (evita piscar P&B)
        TVP5150_WriteReg(0x01, 0x05); // AGC padrao do driver Linux
        TVP5150_WriteReg(0x03, 0x2D); // MISC CTL
    HAL_Delay(50);

    // =========================================================================
    // AJUSTE ABAIXO OS PORTOS E PINOS EXATOS DO SEU DCMI (D0 a D7) NO STM32H7
    // =========================================================================
    // Portos das GPIOs (GPIOA, GPIOC, GPIOD, GPIOE...)
    GPIO_TypeDef* data_ports[8] = {
        GPIOA, // D0 -> PA9
        GPIOA, // D1 -> PA10
        GPIOC, // D2 -> PC8
        GPIOC, // D3 -> PC9
        GPIOE, // D4 -> PE4
        GPIOB, // D5 -> PB6
        GPIOE, // D6 -> PE5
        GPIOE  // D7 -> PE6
    };

    // Pinos específicos dentro de cada porto
    uint16_t data_pins[8] = {
        GPIO_PIN_9,  // D0 -> PA9
        GPIO_PIN_10, // D1 -> PA10
        GPIO_PIN_8,  // D2 -> PC8
        GPIO_PIN_9,  // D3 -> PC9
        GPIO_PIN_4,  // D4 -> PE4
        GPIO_PIN_6,  // D5 -> PB6
        GPIO_PIN_5,  // D6 -> PE5
        GPIO_PIN_6   // D7 -> PE6
    };
    // =========================================================================

    uint8_t last_states[8];
    for (int b = 0; b < 8; b++) {
        last_states[b] = (HAL_GPIO_ReadPin(data_ports[b], data_pins[b]) == GPIO_PIN_SET);
    }

    // Leitura rápida de amostragem
    for (int i = 0; i < 50000; i++)
    {
        for (int b = 0; b < 8; b++)
        {
            uint8_t curr = (HAL_GPIO_ReadPin(data_ports[b], data_pins[b]) == GPIO_PIN_SET);
            if (curr != last_states[b])
            {
                bit_changes[b]++;
                last_states[b] = curr;
            }
        }
    }

    // Exibe o diagnóstico no LCD
    ST7735_LCD_Driver.FillRect(&st7735_pObj, 0, 0, ST7735Ctx.Width, ST7735Ctx.Height, 0x000F);
    
    sprintf(msg, "D0:%lu D1:%lu", bit_changes[0], bit_changes[1]);
    LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)msg);
    
    sprintf(msg, "D2:%lu D3:%lu", bit_changes[2], bit_changes[3]);
    LCD_ShowString(2, 18, 150, 16, 12, (uint8_t *)msg);
    
    sprintf(msg, "D4:%lu D5:%lu", bit_changes[4], bit_changes[5]);
    LCD_ShowString(2, 34, 150, 16, 12, (uint8_t *)msg);
    
    sprintf(msg, "D6:%lu D7:%lu", bit_changes[6], bit_changes[7]);
    LCD_ShowString(2, 50, 150, 16, 12, (uint8_t *)msg);
}

// função de tes que mostra uma mensagem na tela do LCD
void Test_LCD_Display(void)
{
    // 1. Pinta o ecrã inteiro de Azul (0x001F em RGB565)
    // Se o ecrã ficar azul, a comunicação base (SPI/Pinos) está a funcionar.
    // ST7735_LCD_Driver.FillRect(&st7735_pObj, 0, 0, ST7735Ctx.Width, ST7735Ctx.Height, 0xF800);

    // 2. Tenta desenhar um texto de teste (descomente se a função LCD_ShowString ainda existir no seu lcd.c)
    uint8_t texto[] = "TESTE DE ECRAN";
    LCD_ShowString(2, 2, 80, 160, 12, texto);
}

// função que testa os sinais digitais do DCMI (PCLK, HSYNC, VSYNC) e exibe o resultado no LCD
void TVP5150_Diagnose_DCMI_Signals(void)
{
    char msg1[32];
    char msg2[32];

    // 1. Força o TVP5150 a emitir PCLK, YOUT, HSYNC e VSYNC (BT.601)
    TVP5150_WriteReg(0x03, 0x0F); // Ativa YOUT[7:0], PCLK e HSYNC/VSYNC
    // 2. CORREÇÃO: Configura o TVP5150 para Modo BT.601 (Sincronismo Discreto)
    // Bit 1 = 1 (Formato BT.601 8-bit YCbCr com HSYNC/VSYNC nos pinos)
    // Bit 0 = 0 (Clock de saída a 27 MHz)
    TVP5150_WriteReg(0x0D, 0x02);
    HAL_Delay(50);

    // 2. Limpa flags pendentes no DCMI (Nomes ajustados para a HAL STM32H7)
    __HAL_DCMI_CLEAR_FLAG(&hdcmi, DCMI_FLAG_FRAMERI | DCMI_FLAG_VSYNCRI |
                                      DCMI_FLAG_LINERI | DCMI_FLAG_ERRRI | DCMI_FLAG_OVFRI);

    // 3. Liga a captura do DCMI temporariamente
    HAL_DCMI_Start_DMA(&hdcmi, DCMI_MODE_SNAPSHOT, (uint32_t)yuv_buffer[0], sizeof(yuv_buffer[0]) / 4);

    // 4. Aguarda 200ms para capturar transições nos pinos
    HAL_Delay(200);

    // Lê o registador bruto de interrupções (Raw Interrupt Status Register)
    uint32_t risr = hdcmi.Instance->RISR;
    HAL_DCMI_Stop(&hdcmi);

    uint8_t vsync_ok = (risr & DCMI_RIS_VSYNC_RIS) ? 1 : 0; // Detetou pulso VSYNC
    uint8_t line_ok = (risr & DCMI_RIS_LINE_RIS) ? 1 : 0;   // Detetou pulso HSYNC (Linha)
    uint8_t err_ok = (risr & DCMI_RIS_ERR_RIS) ? 1 : 0;     // Erro de sincronismo

    sprintf(msg1, "RISR: 0x%02X", (unsigned int)(risr & 0x1F));
    sprintf(msg2, "VS:%s HS:%s ERR:%s",
            vsync_ok ? "OK" : "NO",
            line_ok ? "OK" : "NO",
            err_ok ? "SIM" : "NAO");

    LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)msg1);
    LCD_ShowString(2, 20, 150, 16, 16, (uint8_t *)msg2);
}

// função para diagnosticar os sinais digitais do DCMI (PCLK, HSYNC, VSYNC) diretamente via GPIO e exibir o resultado no LCD
// Teste de Amostragem de Sinal por GPIO
void TVP5150_Diagnose_GPIO_Pins(void)
{
    char msg1[32];
    char msg2[32];

    uint32_t pclk_edges = 0;
    uint32_t hsync_edges = 0;
    uint32_t vsync_edges = 0;

    if (tvp5150_i2c_addr == 0)
    {
        if (SoftI2C_IsDeviceReady(TVP5150_ADDR_PRIMARY, 2) == HAL_OK)
        {
            tvp5150_i2c_addr = TVP5150_ADDR_PRIMARY;
        }
        else if (SoftI2C_IsDeviceReady(TVP5150_ADDR_SECONDARY, 2) == HAL_OK)
        {
            tvp5150_i2c_addr = TVP5150_ADDR_SECONDARY;
        }
        else
        {
            LCD_ShowString(2, 20, 150, 16, 16, (uint8_t *)"I2C: TVP AUSENTE!");
            return;
        }
    }   
    
    // 1. Configura TVP5150 para Modo BT.656
    TVP5150_WriteReg(0x00, 0x00); // AIP1A CORRETO
    TVP5150_WriteReg(0x02, 0x00);
    TVP5150_WriteReg(0x03, 0x2D);
    TVP5150_WriteReg(0x0D, 0x01);
    TVP5150_WriteReg(0x0F, 0x02);
        TVP5150_WriteReg(0x06, 0x11); // Threshold minimo pro Color Killer (evita piscar P&B)
        TVP5150_WriteReg(0x01, 0x05); // AGC padrao do driver Linux
        TVP5150_WriteReg(0x03, 0x2D); // MISC CTL
    TVP5150_WriteReg(0x28, 0x02);
    TVP5150_WriteReg(0x1B, 0x00); // 4. Polarity & Sync Control (Reg 0x1B = 0x00) - Garante HSYNC e VSYNC ativos em nível alto (Active High)
    HAL_Delay(50);

    // =========================================================================
    // AJUSTE AQUI OS PINOS EXATOS ONDE LIGOU CADA SINAL NO STM32H750
    // =========================================================================
    GPIO_TypeDef *pclk_port = GPIOA; // Exemplo: GPIOA, GPIOB, GPIOC...
    uint16_t pclk_pin = GPIO_PIN_6;  // Exemplo: GPIO_PIN_6

    GPIO_TypeDef *hsync_port = GPIOA; // Exemplo: GPIOA, GPIOB, GPIOC...
    uint16_t hsync_pin = GPIO_PIN_4;  // Exemplo: GPIO_PIN_4

    GPIO_TypeDef *vsync_port = GPIOB; // Exemplo: GPIOA, GPIOB, GPIOC...
    uint16_t vsync_pin = GPIO_PIN_7;  // Exemplo: GPIO_PIN_7
    // =========================================================================

    uint8_t last_pclk = (HAL_GPIO_ReadPin(pclk_port, pclk_pin) == GPIO_PIN_SET);
    uint8_t last_hsync = (HAL_GPIO_ReadPin(hsync_port, hsync_pin) == GPIO_PIN_SET);
    uint8_t last_vsync = (HAL_GPIO_ReadPin(vsync_port, vsync_pin) == GPIO_PIN_SET);

    // Loop de amostragem direta via registradores GPIO
    for (int i = 0; i < 100000; i++)
    {
        uint8_t curr_pclk = (HAL_GPIO_ReadPin(pclk_port, pclk_pin) == GPIO_PIN_SET);
        uint8_t curr_hsync = (HAL_GPIO_ReadPin(hsync_port, hsync_pin) == GPIO_PIN_SET);
        uint8_t curr_vsync = (HAL_GPIO_ReadPin(vsync_port, vsync_pin) == GPIO_PIN_SET);

        if (curr_pclk != last_pclk)
        {
            pclk_edges++;
            last_pclk = curr_pclk;
        }
        if (curr_hsync != last_hsync)
        {
            hsync_edges++;
            last_hsync = curr_hsync;
        }
        if (curr_vsync != last_vsync)
        {
            vsync_edges++;
            last_vsync = curr_vsync;
        }
    }

    sprintf(msg1, "CLK:%lu HS:%lu", pclk_edges, hsync_edges);
    sprintf(msg2, "VS:%lu", vsync_edges);

    LCD_ShowString(2, 2, 150, 16, 16, (uint8_t *)msg1);
    LCD_ShowString(2, 20, 150, 16, 16, (uint8_t *)msg2);
}
#endif /* ENABLE_LEGACY_LCD */
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
    // 1. Aplica as regras da MPU (AXI SRAM e RAM_D2 Non-Cacheable para LTDC e DCMI)
    MPU_Config();

    // 2. Ativa o Instruction Cache e o Data Cache para todo o resto do sistema (Flash + DTCM)
    SCB_EnableICache();
    SCB_EnableDCache();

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
#if ENABLE_VGA_TEST
    /* =========================================================================
     * TESTE DE HARDWARE VGA (REDE R-2R 16 BITS)
     * Ativado quando ENABLE_VGA_TEST == 1 em vga_test.h.
     * ========================================================================= */
    VGA_Test_Init();
    while (1)
    {
        VGA_Test_Run();
    }
#endif

  /* Inicializa apenas os periféricos da integração TVP5150 -> STM32H750 -> VGA
   * (LCD SPI4 / TIM1 removidos para preservar PE11=LTDC_G3 e PE12=LTDC_B4 puros!) */
  MX_DMA_Init();
  MX_DCMI_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  VGA_Converter_Init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    VGA_Converter_Step();
  }
  /* USER CODE END WHILE */

  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration (480 MHz / VOS0 em 2 estágios conforme RM0433 §6.4.4)
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** 1. Habilita alimentação do núcleo via LDO interno
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** 2. Sequência determinística de 2 estágios para VOS0 (Overdrive 480 MHz - RM0433 §6.4.4):
   *     Estágio A: Sobe de VOS3 (reset) para VOS1 e AGUARDA VOSRDY estabilizar 100%!
   *     Estágio B: Liga clock do SYSCFG, ativa ODEN (VOS0) e aguarda VOSRDY novamente.
   *     (Corrige a corrida da macro padrão do CubeMX quando o TVP5150 está na linha de 3.3V).
   */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
  uint32_t vos0_guard = 500000UL;
  while ((!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) && (vos0_guard > 0UL))
  {
    vos0_guard--;
  }

  if (__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY))
  {
    g_vos0_active = 1U;
  }
  else
  {
    /* Fallback seguro para VOS1 (400 MHz) caso revisão de silício/tensão não aceite VOS0 */
    g_vos0_active = 0U;
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}
  }

  /** 3. Inicializa PLL1 a partir do cristal HSE (25 MHz):
   *     - VOS0 ativo: 25 MHz / M(5) * N(192) / P(2) = 480 MHz SYSCLK (HCLK/AXI = 240 MHz)
   *     - Fallback VOS1: 25 MHz / M(5) * N(160) / P(2) = 400 MHz SYSCLK (HCLK/AXI = 200 MHz)
   *     Nota: o clock de pixel VGA (25.200 MHz) continua 100% independente no PLL3R!
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = g_vos0_active ? 192 : 160;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    /* Fallback automático para HSI interno (64 MHz -> M=16, N=240/200, P=2 -> 480/400 MHz) */
    g_hsi_fallback = 1U;
    memset(&RCC_OscInitStruct, 0, sizeof(RCC_OscInitStruct));
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_OFF;
    RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM = 16;
    RCC_OscInitStruct.PLL.PLLN = g_vos0_active ? 240 : 200;
    RCC_OscInitStruct.PLL.PLLP = 2;
    RCC_OscInitStruct.PLL.PLLQ = 4;
    RCC_OscInitStruct.PLL.PLLR = 2;
    RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
    RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
    RCC_OscInitStruct.PLL.PLLFRACN = 0;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
      Error_Handler();
    }
  }

  /** 4. Inicializa barramentos da CPU, AXI/AHB e APB1..4:
   *     SYSCLK = 480 MHz, HCLK/AXI = 240 MHz, APB1..4 = 120 MHz, FLASH_LATENCY_4 (em VOS0)
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, g_vos0_active ? FLASH_LATENCY_4 : FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_DCMI_FrameEventCallback(DCMI_HandleTypeDef *hdcmi)
{
    dcmi_frame_count++; // Incrementa a cada frame capturado pelo DCMI

    // Alterna os buffers (Ping-Pong) para não sobrescrever o que está sendo processado
    write_idx = !write_idx;
    read_idx = !read_idx;

    // Avisa o "while(1)" que a foto está pronta para ser convertida
    frame_ready = 1;
}

#if ENABLE_LEGACY_LCD
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI4)
    {
        // Apenas levanta o pino CS para finalizar a comunicação com o display
        HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
    }
}
#endif
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
    /* Pisca rapidamente o LED onboard E3 (PE3) para indicar visualmente erro/fault */
    __disable_irq();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = E3_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(E3_GPIO_Port, &GPIO_InitStruct);

    while (1)
    {
        E3_GPIO_Port->ODR ^= E3_Pin;
        for (volatile uint32_t d = 0; d < 1500000UL; d++)
        {
            __NOP();
        }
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
