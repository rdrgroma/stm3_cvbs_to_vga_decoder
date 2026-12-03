/**
  ******************************************************************************
  * @file    vga_converter.h
  * @brief   Pipeline em tempo real TVP5150 (BT.656 YUV422) -> STM32H750 (480 MHz)
  *          -> Saída VGA 640x480 @ 60Hz (LTDC Single-Layer RGB565 na rede R-2R).
  ******************************************************************************
  */

#ifndef __VGA_CONVERTER_H__
#define __VGA_CONVERTER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* Dimensões da saída VGA VESA 640x480 @ 60Hz (Pixel Clock = 25.200 MHz via PLL3R):
 * - Como o mestre AXI do periférico LTDC no STM32H750 acessa exclusivamente a AXI SRAM (D1, 512 KB = 524.288 bytes)
 *   e não possui rota de barramento para a RAM_D2 (o que deixava as 144 linhas inferiores pretas),
 *   alocamos o framebuffer inteiro de 480 linhas em camada única (Single-Layer) 100% na AXI SRAM
 *   com a largura máxima permitida pela memória: 544 x 480 x 2 = 522.240 bytes (<= 512 KB)! */
#define VGA_SCREEN_WIDTH        640U
#define VGA_SCREEN_HEIGHT       480U

#define VGA_FB_WIDTH            544U  /* Largura máxima para 480 linhas 100% na AXI SRAM (522.240 B <= 524.288 B) */
#define VGA_FB_HEIGHT           480U
#define VGA_BORDER_LEFT         0U

/* Dimensões da captura ITU-R BT.656 por campo (60 Hz - Campos 1 e 2 ativos) */
#define BT656_SRC_WIDTH         720U
#define BT656_CROP_Y0           11U   /* Início vertical: termina na linha 227 (11 + 216), 10 linhas antes do VBLANK */
#define BT656_CAPTURE_LINES     216U  /* 12 faixas de 18 linhas = 216 linhas ativas */
#define BT656_STRIP_LINES       18U
#define BT656_STRIPS_PER_FIELD  (BT656_CAPTURE_LINES / BT656_STRIP_LINES) /* 12 (múltiplo exato dos 4 slots do DMA!) */
#define BT656_RING_SLOTS        4U                                         /* 4 slots (101.25 KB em RAM_D2) via DMA Double-Buffer + HT/TC */
#define BT656_STRIP_BYTES       (BT656_STRIP_LINES * BT656_SRC_WIDTH * 2U) /* 25920 bytes por slot */
#define BT656_RING_WORDS        ((2U * BT656_STRIP_BYTES) / 4U)            /* 12960 words de 32 bits por bloco M0AR/M1AR */

/* Intervalo da rotação das rampas de cor no Modo 4 (Teste VGA) */
#define VGA_TEST_ROTATE_MS      250U

/* Modos de exibição selecionáveis pelo clique curto do botão onboard KEY (PC13)
 * (ativos somente quando houver sinal RCA NTSC-M travado no TVP5150) */
typedef enum
{
  VGA_MODE_VIDEO_NORMAL = 0, /* 1. Imagem completa do videogame (Luma + Croma -> RGB565) */
  VGA_MODE_CHROMA_ONLY  = 1, /* 2. Imagem somente Croma (UV com luminância fixa Y = 138) */
  VGA_MODE_LUMA_ONLY    = 2, /* 3. Imagem somente Luma (Y em escala de cinza) */
  VGA_MODE_TEST_RAMPS   = 3, /* 4. Teste VGA (4 rampas R-2R rotacionando a cada 250 ms) */
  VGA_MODE_WHITE_SCREEN = 4, /* 5. Tela 100% branca (todos os 16 bits R-2R em '1' para medição) */
  VGA_MODE_COUNT        = 5
} VGA_DisplayMode_t;

/* Inicializa LUTs em DTCM, LTDC Single-Layer 640x480, TVP5150 via I2C e captura DCMI+DMA */
void VGA_Converter_Init(void);

/* Executa um passo não-bloqueante do pipeline (conversão de faixas, sync e botão KEY) */
void VGA_Converter_Step(void);

/* Tratador de interrupção do periférico DCMI (sincronismo de fim de campo FEC e recuperação de FIFO) */
void VGA_Converter_DCMI_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __VGA_CONVERTER_H__ */
