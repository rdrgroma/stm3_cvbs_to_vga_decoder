/**
  ******************************************************************************
  * @file    vga_converter.c
  * @brief   Conversor de Vídeo Analógico em Tempo Real (60 campos/s):
  *          TVP5150 (ITU-R BT.656 YUV422, 27 MHz com sincronismo embutido)
  *            -> DCMI + DMA1_Stream1 (Modo CIRCULAR contínuo em RAM_D2, 0% AXI load)
  *            -> Conversão BT.601 YUV422->RGB565 via LUTs em DTCM (0-wait @ 480 MHz)
  *            -> LTDC Single-Layer 512x480 @ 60Hz centralizado na AXI SRAM (480 KB)
  *            -> Rede DAC R-2R 16 bits (5R + 6G + 5B) + HSYNC/VSYNC -> Monitor VGA
  ******************************************************************************
  */

/* Garante otimização máxima de registradores (-O3) no pipeline de vídeo em tempo real
 * mesmo quando o projeto é compilado no perfil Debug (-O0) do STM32CubeIDE */
#pragma GCC optimize ("O3")

#include "vga_converter.h"
#include "vga_test.h"
#include "dcmi.h"
#include "i2c.h"
#include <stdio.h>
#include <string.h>

/* Variáveis externas de clock e periféricos */
extern volatile uint8_t g_hsi_fallback;
extern volatile uint8_t g_vos0_active;
extern DCMI_HandleTypeDef hdcmi;
extern DMA_HandleTypeDef hdma_dcmi;
extern uint8_t tvp5150_i2c_addr;

/* Endereços I2C de 8 bits do TVP5150 */
#define TVP5150_I2C_ADDR_PRIMARY    0xBAU
#define TVP5150_I2C_ADDR_SECONDARY  0xB8U

/* ============================================================================
 * BUFFERS DE VÍDEO EM DOMÍNIOS SEPARADOS DA MATRIZ DO STM32H750:
 * - vga_fb (510 KB = 544x480x2) -> AXI SRAM (0x24000000, Non-Cacheable): LTDC Single-Layer 100% em D1!
 *   (O mestre AXI do LTDC só acessa a AXI SRAM D1; manter todas as 480 linhas na AXI SRAM elimina a faixa preta inferior!)
 * - dcmi_ring_buf (101.25 KB)   -> RAM_D2   (0x30000000, Non-Cacheable): 4 slots DCMI+DMA1 intra-D2
 * ============================================================================ */
uint16_t vga_fb[VGA_FB_HEIGHT][VGA_FB_WIDTH] __attribute__((section(".axi_sram"), aligned(32)));
static uint8_t dcmi_ring_buf[BT656_RING_SLOTS][BT656_STRIP_LINES * BT656_SRC_WIDTH * 2U] __attribute__((section(".sram_d2"), aligned(32)));

static inline uint16_t *VGA_GetLinePtr(uint32_t vy)
{
  return vga_fb[vy];
}

#if !ENABLE_VGA_TEST
LTDC_HandleTypeDef hltdc;
#else
extern LTDC_HandleTypeDef hltdc;
#endif

/* ============================================================================
 * TABELAS DE CONSULTA (LUTs) NA DTCMRAM (0x20000000 - ZERO WAIT STATES @ 480 MHz)
 * ============================================================================ */
#define YUV_CLIP_OFFSET  384
#define YUV_CLIP_SIZE    1024

static int16_t  s_y_lut[256];
static uint16_t s_luma_gray565[256];
static int16_t  s_rv_lut[256];
static int16_t  s_gu_lut[256];
static int16_t  s_gv_lut[256];
static int16_t  s_bu_lut[256];

static uint16_t s_clip_r5[YUV_CLIP_SIZE];
static uint16_t s_clip_g6[YUV_CLIP_SIZE];
static uint16_t s_clip_b5[YUV_CLIP_SIZE];

static uint16_t s_x_pair_idx[VGA_FB_WIDTH];
static uint16_t s_x_luma_idx[VGA_FB_WIDTH];
static uint16_t s_vy_start[BT656_CAPTURE_LINES];
static uint8_t  s_vy_count[BT656_CAPTURE_LINES];

/* Buffers temporários de 1 linha YUV422 (1440 bytes) e 1 linha RGB565 (1280 bytes) alinhados em 64 bits na DTCM */
static uint64_t s_line_yuv64[(BT656_SRC_WIDTH * 2U) / 8U] __attribute__((aligned(8)));
static uint16_t s_line_rgb[VGA_FB_WIDTH] __attribute__((aligned(8)));

/* ============================================================================
 * FILA LOCK-FREE SPSC ENTRE ISR DO DMA1_STREAM1 E LOOP PRINCIPAL (480 MHz)
 * ============================================================================ */
#define STRIP_QUEUE_SIZE  8U
#define STRIP_QUEUE_MASK  (STRIP_QUEUE_SIZE - 1U)
static volatile uint8_t  g_q_slot[STRIP_QUEUE_SIZE];
static volatile uint8_t  g_q_strip[STRIP_QUEUE_SIZE];
static volatile uint32_t g_q_head = 0U;
static volatile uint32_t g_q_tail = 0U;
static volatile uint8_t  g_strip_counter = 0U;
static volatile uint32_t g_last_strip_cyccnt = 0U;

/* Estado do conversor e telemetria */
static uint32_t          g_field_count = 0U;
static uint32_t          g_last_field_tick = 0U;
static uint32_t          g_last_poll_tick = 0U;
static uint32_t          g_last_tvp_check_tick = 0U;
static uint32_t          g_last_test_rot_tick = 0U;
static uint8_t           g_signal_locked = 0U;
static uint8_t           g_desync_lines = 0U;
static uint8_t           g_tvp_unlock_count = 0U;
static uint8_t           g_test_shift = 0U;
static uint8_t           g_test_need_redraw = 0U;
static uint8_t           g_white_need_redraw = 0U;
static uint16_t          g_tvp_chip_id = 0U;
static uint8_t           g_tvp_reg88 = 0U;
static VGA_DisplayMode_t g_display_mode = VGA_MODE_VIDEO_NORMAL;

static inline uint8_t VGA_IsVideoMode(VGA_DisplayMode_t mode)
{
  return (mode <= VGA_MODE_LUMA_ONLY) ? 1U : 0U;
}

/* ============================================================================
 * EMPACOTAMENTO RGB565 NATIVO PARA A REDE R-2R FÍSICA DE 16 BITS (5R + 6G + 5B)
 * - Vermelho usa LTDC_R7..R3 (PE15, PB1, PC0, PA5, PB0): 5 bits nativos (32 níveis)
 * - Verde    usa LTDC_G7..G2 (PD3, PC7, PB11, PB10, PE11, PE9): 6 bits nativos (64 níveis)
 * - Azul     usa LTDC_B7..B3 (PB9, PB8, PA3, PE12, PD10): 5 bits nativos (32 níveis)
 * ============================================================================ */
static inline uint16_t VGA_PackRed_R2R(uint8_t r8)
{
  return (uint16_t)((((uint32_t)r8 >> 3U) & 0x1FU) << 11U);
}

static inline uint16_t VGA_PackRGB565_R2R(uint8_t r8, uint8_t g8, uint8_t b8)
{
  return (uint16_t)(VGA_PackRed_R2R(r8) |
                    ((((uint32_t)g8 >> 2U) & 0x3FU) << 5U) |
                    (((uint32_t)b8 >> 3U) & 0x1FU));
}

/* ============================================================================
 * MINI FONTE BITMAP 5x7 EM FLASH (.rodata) PARA OSD DIRETO NO MONITOR VGA
 * ============================================================================ */
static uint8_t VGA_GlyphRow5x7(char c, uint8_t row)
{
  if (c >= 'a' && c <= 'z')
  {
    c = (char)(c - ('a' - 'A'));
  }

  static const uint8_t font_digits[10][7] = {
    {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E}, /* 0 */
    {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E}, /* 1 */
    {0x0E,0x11,0x01,0x06,0x08,0x10,0x1F}, /* 2 */
    {0x1F,0x02,0x04,0x06,0x01,0x11,0x0E}, /* 3 */
    {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02}, /* 4 */
    {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E}, /* 5 */
    {0x06,0x08,0x10,0x1E,0x11,0x11,0x0E}, /* 6 */
    {0x1F,0x01,0x02,0x04,0x08,0x08,0x08}, /* 7 */
    {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}, /* 8 */
    {0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C}  /* 9 */
  };

  static const uint8_t font_alpha[26][7] = {
    {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11}, /* A */
    {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E}, /* B */
    {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E}, /* C */
    {0x1C,0x12,0x11,0x11,0x11,0x12,0x1C}, /* D */
    {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F}, /* E */
    {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10}, /* F */
    {0x0E,0x11,0x10,0x17,0x11,0x11,0x0F}, /* G */
    {0x11,0x11,0x11,0x1F,0x11,0x11,0x11}, /* H */
    {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E}, /* I */
    {0x07,0x02,0x02,0x02,0x02,0x12,0x0C}, /* J */
    {0x11,0x12,0x14,0x18,0x14,0x12,0x11}, /* K */
    {0x10,0x10,0x10,0x10,0x10,0x10,0x1F}, /* L */
    {0x11,0x1B,0x15,0x15,0x11,0x11,0x11}, /* M */
    {0x11,0x11,0x19,0x15,0x13,0x11,0x11}, /* N */
    {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E}, /* O */
    {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10}, /* P */
    {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D}, /* Q */
    {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11}, /* R */
    {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E}, /* S */
    {0x1F,0x04,0x04,0x04,0x04,0x04,0x04}, /* T */
    {0x11,0x11,0x11,0x11,0x11,0x11,0x0E}, /* U */
    {0x11,0x11,0x11,0x11,0x11,0x0A,0x04}, /* V */
    {0x11,0x11,0x11,0x15,0x15,0x1B,0x11}, /* W */
    {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11}, /* X */
    {0x11,0x11,0x0A,0x04,0x04,0x04,0x04}, /* Y */
    {0x1F,0x01,0x02,0x04,0x08,0x10,0x1F}  /* Z */
  };

  if (row >= 7U) return 0U;
  if (c >= '0' && c <= '9') return font_digits[(uint8_t)(c - '0')][row];
  if (c >= 'A' && c <= 'Z') return font_alpha[(uint8_t)(c - 'A')][row];

  switch (c)
  {
    case ':': return (row == 2U || row == 5U) ? 0x04U : 0x00U;
    case '.': return (row == 6U) ? 0x04U : 0x00U;
    case '-': return (row == 3U) ? 0x0EU : 0x00U;
    case '=': return (row == 2U || row == 4U) ? 0x0EU : 0x00U;
    case '/': return (uint8_t)(1U << (row < 5U ? (4U - row) : 0U));
    case '|': return 0x04U;
    case '(': return (row == 0U || row == 6U) ? 0x02U : 0x04U;
    case ')': return (row == 0U || row == 6U) ? 0x08U : 0x04U;
    case '+': return (row == 3U) ? 0x0EU : ((row >= 1U && row <= 5U) ? 0x04U : 0x00U);
    default:  return 0x00U;
  }
}

static void VGA_FillRect(uint32_t x0, uint32_t y0, uint32_t w, uint32_t h, uint16_t color)
{
  if (x0 >= VGA_FB_WIDTH || y0 >= VGA_FB_HEIGHT) return;
  if (x0 + w > VGA_FB_WIDTH)  w = VGA_FB_WIDTH - x0;
  if (y0 + h > VGA_FB_HEIGHT) h = VGA_FB_HEIGHT - y0;

  for (uint32_t y = y0; y < (y0 + h); y++)
  {
    uint16_t *line = VGA_GetLinePtr(y);
    for (uint32_t x = x0; x < (x0 + w); x++)
    {
      line[x] = color;
    }
  }
}

static void VGA_DrawCharScaled(uint32_t x, uint32_t y, char c, uint16_t fg, uint16_t bg, uint32_t scale)
{
  for (uint8_t row = 0U; row < 7U; row++)
  {
    uint8_t bits = VGA_GlyphRow5x7(c, row);
    for (uint32_t sy = 0U; sy < scale; sy++)
    {
      uint32_t py = y + ((uint32_t)row * scale) + sy;
      if (py >= VGA_FB_HEIGHT) continue;
      uint16_t *line = VGA_GetLinePtr(py);
      for (uint8_t col = 0U; col < 6U; col++)
      {
        uint16_t px_color = ((col < 5U) && ((bits & (1U << (4U - col))) != 0U)) ? fg : bg;
        for (uint32_t sx = 0U; sx < scale; sx++)
        {
          uint32_t px = x + ((uint32_t)col * scale) + sx;
          if (px < VGA_FB_WIDTH)
          {
            line[px] = px_color;
          }
        }
      }
    }
  }
}

static void VGA_DrawStringScaled(uint32_t x, uint32_t y, const char *str, uint16_t fg, uint16_t bg, uint32_t scale)
{
  uint32_t cx = x;
  uint32_t step = 6U * scale;
  while (*str != '\0')
  {
    if ((cx + step) > VGA_FB_WIDTH) break;
    VGA_DrawCharScaled(cx, y, *str, fg, bg, scale);
    cx += step;
    str++;
  }
}

/* ============================================================================
 * MODO 4: TESTE DE LINEARIDADE VGA (4 RAMPAS RGB565 NATIVAS EM vga_fb 544x480)
 * Reutiliza a própria AXI SRAM (0 bytes extras) com rotação não-bloqueante (250 ms):
 *   Linhas   0..119: Cinza    (64 degraus, shift mod 64)
 *   Linhas 120..239: Vermelho (32 degraus nativos R7..R3 via PC0, shift/2 mod 32)
 *   Linhas 240..359: Verde    (64 degraus nativos G7..G2, shift mod 64)
 *   Linhas 360..479: Azul     (32 degraus nativos B7..B3, shift/2 mod 32)
 * ============================================================================ */
static void VGA_DrawTestRamps(uint8_t shift)
{
  const uint32_t band_h = VGA_FB_HEIGHT / 4U; /* 120 linhas por rampa */
  const uint64_t * restrict src64 = (const uint64_t *)s_line_rgb;

  for (uint32_t band = 0U; band < 4U; band++)
  {
    /* Monta 1 linha modelo na DTCMRAM (0-wait) para a rampa atual */
    if (band == 0U) /* Rampa 0: Cinza (64 degraus) */
    {
      for (uint32_t x = 0U; x < VGA_FB_WIDTH; x++)
      {
        uint32_t s = (((x * 64U) / VGA_FB_WIDTH) + (uint32_t)shift) & 0x3FU;
        uint32_t s32 = s >> 1U;
        s_line_rgb[x] = (uint16_t)((s32 << 11U) | (s << 5U) | s32);
      }
    }
    else if (band == 1U) /* Rampa 1: Vermelho (32 degraus nativos R7..R3) */
    {
      uint32_t sh32 = ((uint32_t)shift >> 1U) & 0x1FU;
      for (uint32_t x = 0U; x < VGA_FB_WIDTH; x++)
      {
        uint32_t s = (((x * 32U) / VGA_FB_WIDTH) + sh32) & 0x1FU;
        s_line_rgb[x] = (uint16_t)(s << 11U);
      }
    }
    else if (band == 2U) /* Rampa 2: Verde (64 degraus nativos G7..G2) */
    {
      for (uint32_t x = 0U; x < VGA_FB_WIDTH; x++)
      {
        uint32_t s = (((x * 64U) / VGA_FB_WIDTH) + (uint32_t)shift) & 0x3FU;
        s_line_rgb[x] = (uint16_t)(s << 5U);
      }
    }
    else /* Rampa 3: Azul (32 degraus nativos B7..B3) */
    {
      uint32_t sh32 = ((uint32_t)shift >> 1U) & 0x1FU;
      for (uint32_t x = 0U; x < VGA_FB_WIDTH; x++)
      {
        uint32_t s = (((x * 32U) / VGA_FB_WIDTH) + sh32) & 0x1FU;
        s_line_rgb[x] = (uint16_t)s;
      }
    }

    /* Replica a linha modelo nas 120 linhas da faixa em bursts de 64 bits na AXI SRAM */
    uint32_t y_start = band * band_h;
    uint32_t y_end   = y_start + band_h;
    for (uint32_t y = y_start; y < y_end; y++)
    {
      uint64_t * restrict fb64 = (uint64_t *)VGA_GetLinePtr(y);
      for (uint32_t w = 0U; w < (VGA_FB_WIDTH / 4U); w++)
      {
        fb64[w] = src64[w];
      }
    }
  }
}

/* ============================================================================
 * MODO 5: TELA 100% BRANCA (FUNDO DE ESCALA PARA MEDIÇÃO NA REDE R-2R)
 * Coloca todos os 16 bits RGB565 em nível alto (0xFFFF -> R=31, G=63, B=31)
 * em vga_fb e ativa Backcolor branco (0x00FFFFFF) no LTDC para cobrir toda a
 * janela ativa VGA 640x480 em nível máximo contínuo.
 * ============================================================================ */
static void VGA_DrawWhiteScreen(void)
{
  uint64_t *fb64 = (uint64_t *)vga_fb;
  const uint32_t total_words64 = sizeof(vga_fb) / sizeof(uint64_t);
  for (uint32_t i = 0U; i < total_words64; i++)
  {
    fb64[i] = 0xFFFFFFFFFFFFFFFFULL;
  }
  LTDC->BCCR = 0x00FFFFFFUL;
}

/* ============================================================================
 * TELA DE STANDBY / DIAGNÓSTICO (BARRAS SMPTE + TELEMETRIA DO TVP5150 E CLOCK)
 * Exibida automaticamente no monitor VGA sempre que não houver sinal RCA válido
 * ============================================================================ */
static void VGA_DrawStandbyScreen(void)
{
  /* 8 barras de cor SMPTE 75% (Branco, Amarelo, Ciano, Verde, Magenta, Vermelho, Azul, Preto) */
  const uint16_t bars[8] = {
    VGA_PackRGB565_R2R(210, 210, 210),
    VGA_PackRGB565_R2R(210, 210,   0),
    VGA_PackRGB565_R2R(  0, 210, 210),
    VGA_PackRGB565_R2R(  0, 210,   0),
    VGA_PackRGB565_R2R(210,   0, 210),
    VGA_PackRGB565_R2R(210,   0,   0),
    VGA_PackRGB565_R2R(  0,   0, 210),
    VGA_PackRGB565_R2R( 16,  16,  16)
  };

  /* Preenche toda a tela com as 8 barras (cada barra tem 68 pixels: 8 x 68 = 544) */
  for (uint32_t y = 0U; y < VGA_FB_HEIGHT; y++)
  {
    uint16_t *line = VGA_GetLinePtr(y);
    for (uint32_t x = 0U; x < VGA_FB_WIDTH; x++)
    {
      line[x] = bars[(x / (VGA_FB_WIDTH / 8U)) & 0x07U];
    }
  }

  /* Painel central de status */
  uint16_t box_bg     = VGA_PackRGB565_R2R(12, 18, 38);
  uint16_t box_border = VGA_PackRGB565_R2R(80, 180, 255);
  uint16_t col_title  = VGA_PackRGB565_R2R(255, 255, 255);
  uint16_t col_ok     = VGA_PackRGB565_R2R(80, 255, 120);
  uint16_t col_warn   = VGA_PackRGB565_R2R(255, 210, 64);
  uint16_t col_err    = VGA_PackRGB565_R2R(255, 80, 80);

  VGA_FillRect(16U, 146U, 512U, 188U, box_border);
  VGA_FillRect(20U, 150U, 504U, 180U, box_bg);

  char line1[48];
  char line2[48];
  char line3[48];
  char line4[48];
  char line5[48];

  snprintf(line1, sizeof(line1), "CONVERSOR TVP5150 -> STM32H7 -> VGA");
  snprintf(line2, sizeof(line2), "CPU: %lu MHZ (%s) | VGA 640X480 60HZ",
           (unsigned long)(SystemCoreClock / 1000000UL),
           g_vos0_active ? "VOS0" : "VOS1");

  if (tvp5150_i2c_addr != 0U && g_tvp_chip_id == 0x5150U)
  {
    snprintf(line3, sizeof(line3), "TVP5150 I2C: OK (ID 0X5150 ADDR 0X%02X)", tvp5150_i2c_addr);
  }
  else
  {
    snprintf(line3, sizeof(line3), "TVP5150 I2C: SEM RESPOSTA (PB15/PB7)");
  }

  uint8_t h_lock = (g_tvp_reg88 >> 1U) & 1U;
  uint8_t v_lock = (g_tvp_reg88 >> 2U) & 1U;
  snprintf(line4, sizeof(line4), "RCA AIP1A: SEM SINAL (R88=0X%02X H%uV%u)",
           g_tvp_reg88, h_lock, v_lock);
  snprintf(line5, sizeof(line5), "CONECTE SINAL RCA NTSC-M (BT.656)");

  VGA_DrawStringScaled(32U, 168U, line1, col_title, box_bg, 2U);
  VGA_DrawStringScaled(32U, 198U, line2, col_ok, box_bg, 2U);
  VGA_DrawStringScaled(32U, 228U, line3, (g_tvp_chip_id == 0x5150U) ? col_ok : col_err, box_bg, 2U);
  VGA_DrawStringScaled(32U, 258U, line4, col_warn, box_bg, 2U);
  VGA_DrawStringScaled(32U, 292U, line5, col_title, box_bg, 2U);
}

/* ============================================================================
 * INICIALIZAÇÃO DAS TABELAS DE CONVERSÃO BT.601 E ESCALONAMENTO EM DTCMRAM
 * ============================================================================ */
static void VGA_Converter_InitLUTs(void)
{
  /* Coeficientes inteiros calibrados para Reg 0x09 = 0x76 (Brightness 118), Reg 0x0C = 0x7E (Contrast 126)
   * e Reg 0x0D = 0x07 (Faixa protegida ITU-R BT.601 [16..235 / 16..240]):
   * - Mantém os tons claros de 105 IRE do Wii dentro da região linear (preservando a marca d'água "Wii")
   *   enquanto o limitador digital de hardware do TVP5150 (Bit 6 = 0 de Reg 0x0D) impede que bytes de vídeo
   *   assumam 0x00 ou 0xFF e provoquem falsos sincronismos horizontais! */
  for (int i = 0; i < 256; i++)
  {
    int y_val = ((286 * (i - 16) + 128) >> 8);
    if (y_val < 0) y_val = 0;
    else if (y_val > 255) y_val = 255;
    s_y_lut[i]        = (int16_t)(y_val + YUV_CLIP_OFFSET);
    s_luma_gray565[i] = VGA_PackRGB565_R2R((uint8_t)y_val, (uint8_t)y_val, (uint8_t)y_val);
    s_rv_lut[i]       = (int16_t)((409 * (i - 128)) >> 8);
    s_gu_lut[i]       = (int16_t)((-100 * (i - 128)) >> 8);
    s_gv_lut[i]       = (int16_t)((-208 * (i - 128)) >> 8);
    s_bu_lut[i]       = (int16_t)((516 * (i - 128)) >> 8);
  }

  /* Tabelas de saturação [0..255] pré-empacotadas para os campos R, G e B da R-2R */
  for (int idx = 0; idx < YUV_CLIP_SIZE; idx++)
  {
    int val = idx - YUV_CLIP_OFFSET;
    if (val < 0) val = 0;
    else if (val > 255) val = 255;

    s_clip_r5[idx] = VGA_PackRed_R2R((uint8_t)val);
    s_clip_g6[idx] = (uint16_t)((((uint32_t)val >> 2U) & 0x3FU) << 5U);
    s_clip_b5[idx] = (uint16_t)(((uint32_t)val >> 3U) & 0x1FU);
  }

  /* Escalonamento horizontal completo do quadro ativo do Wii (src_x = 18..710, 692 px) -> 544 px VGA:
   * - Em 544 px (x = 0..543), 100% da largura do Wii (incluindo a seta azul '>' e o botão Envelope na direita)
   *   fica contida dentro da janela visível do monitor 4:3 (que exibia x = 0..575 e cortava x > 575),
   *   eliminando o corte na lateral direita! */
  for (uint32_t x = 0U; x < VGA_FB_WIDTH; x++)
  {
    uint32_t src_x = 18U + ((x * 692U) / VGA_FB_WIDTH);
    if (src_x >= BT656_SRC_WIDTH) src_x = BT656_SRC_WIDTH - 1U;

    uint32_t pair_byte = (src_x & ~1U) * 2U;
    s_x_pair_idx[x]  = (uint16_t)pair_byte;
    s_x_luma_idx[x]  = (uint16_t)(pair_byte + ((src_x & 1U) ? 3U : 1U));
  }

  /* Escalonamento vertical exato: 216 linhas capturadas -> 480 linhas VGA (sem lacunas) */
  memset(s_vy_count, 0, sizeof(s_vy_count));
  for (uint32_t sy = 0U; sy < BT656_CAPTURE_LINES; sy++)
  {
    s_vy_start[sy] = 0xFFFFU;
  }
  for (uint32_t vy = 0U; vy < VGA_FB_HEIGHT; vy++)
  {
    uint32_t sy = (vy * BT656_CAPTURE_LINES) / VGA_FB_HEIGHT;
    if (sy >= BT656_CAPTURE_LINES) sy = BT656_CAPTURE_LINES - 1U;
    if (s_vy_start[sy] == 0xFFFFU)
    {
      s_vy_start[sy] = (uint16_t)vy;
    }
    s_vy_count[sy]++;
  }
}

/* ============================================================================
 * CONVERSÃO ULTRA-RÁPIDA DE 1 FAIXA DE 18 LINHAS YUV422 -> VGA 640x480 RGB565
 * ============================================================================ */
static void VGA_Converter_ProcessStrip(const uint8_t *strip_src, uint32_t strip_idx)
{
  uint32_t sy_base = strip_idx * BT656_STRIP_LINES;
  const uint32_t src_stride = BT656_SRC_WIDTH * 2U;

  for (uint32_t line_in_strip = 0U; line_in_strip < BT656_STRIP_LINES; line_in_strip++)
  {
    uint32_t sy = sy_base + line_in_strip;
    if (sy >= BT656_CAPTURE_LINES) break;

    /* 1. Copia a linha YUV422 (1440 bytes) da RAM_D2 para a DTCMRAM em bursts de 64 bits (180 leituras LDRD),
     *    eliminando leituras avulsas de 8 bits sem cache através da ponte AHB D1->D2. */
    const uint64_t * restrict src_yuv64 = (const uint64_t *)(strip_src + (line_in_strip * src_stride));
    for (uint32_t w = 0U; w < ((BT656_SRC_WIDTH * 2U) / 8U); w++)
    {
      s_line_yuv64[w] = src_yuv64[w];
    }

    const uint8_t * restrict yuv = (const uint8_t *)s_line_yuv64;

    /* Verificação não-intrusiva da barra preta de back-porch horizontal (src_x = 2..5, bytes 4..11):
     * - Quando a linha está alinhada horizontalmente (SAV no byte 0), os pixels src_x = 0..15 pertencem
     *   à barra preta analógica de HBLANK (0 IRE, Y ~ 16 -> soma de 4 amostras Y ~ 64).
     * - Se ocorrer um deslocamento horizontal (movendo a barra preta para o meio da tela e trazendo
     *   o vídeo ativo branco Y ~ 220 para os bytes 4..11), a soma supera 320: contabilizamos em g_desync_lines
     *   para rearmar o DMA ao fim do campo somente quando necessário! */
    uint32_t bp_luma_sum = (uint32_t)yuv[5] + (uint32_t)yuv[7] + (uint32_t)yuv[9] + (uint32_t)yuv[11];
    if (bp_luma_sum > 320U)
    {
      g_desync_lines++;
    }

    uint32_t * restrict dst32 = (uint32_t *)s_line_rgb;

    /* 2. Converte 2 pixels por iteração na DTCM de acordo com o modo selecionado no botão KEY */
    if (g_display_mode == VGA_MODE_LUMA_ONLY)
    {
      /* Modo 3: Somente Luma (Y) em escala de cinza via LUT pré-empacotada na DTCM */
      for (uint32_t x = 0U; x < VGA_FB_WIDTH; x += 2U)
      {
        uint32_t px0 = (uint32_t)s_luma_gray565[yuv[s_x_luma_idx[x]]];
        uint32_t px1 = (uint32_t)s_luma_gray565[yuv[s_x_luma_idx[x + 1U]]];
        dst32[x >> 1U] = px0 | (px1 << 16U);
      }
    }
    else if (g_display_mode == VGA_MODE_CHROMA_ONLY)
    {
      /* Modo 2: Somente Croma (Cb/Cr reais sobre luminância fixa Y = 138):
       * Evita a fronteira binária 127 (01111) <-> 128 (10000) em todos os bits da R-2R,
       * reduzindo ruído de chaveamento simultâneo (SSN/crosstalk) sobre PA6 (DCMI_PIXCLK) */
      const int yv_mid = 138 + YUV_CLIP_OFFSET;
      for (uint32_t x = 0U; x < VGA_FB_WIDTH; x += 2U)
      {
        uint32_t p0 = s_x_pair_idx[x];
        int u0 = yuv[p0];
        int v0 = yuv[p0 + 2U];
        uint32_t px0 = (uint32_t)s_clip_r5[yv_mid + s_rv_lut[v0]]
                     | (uint32_t)s_clip_g6[yv_mid + s_gu_lut[u0] + s_gv_lut[v0]]
                     | (uint32_t)s_clip_b5[yv_mid + s_bu_lut[u0]];

        uint32_t p1 = s_x_pair_idx[x + 1U];
        int u1 = yuv[p1];
        int v1 = yuv[p1 + 2U];
        uint32_t px1 = (uint32_t)s_clip_r5[yv_mid + s_rv_lut[v1]]
                     | (uint32_t)s_clip_g6[yv_mid + s_gu_lut[u1] + s_gv_lut[v1]]
                     | (uint32_t)s_clip_b5[yv_mid + s_bu_lut[u1]];

        dst32[x >> 1U] = px0 | (px1 << 16U);
      }
    }
    else
    {
      /* Modo 1: Vídeo completo (Luma + Croma -> RGB565 nativo) */
      for (uint32_t x = 0U; x < VGA_FB_WIDTH; x += 2U)
      {
        uint32_t p0 = s_x_pair_idx[x];
        uint32_t y0 = s_x_luma_idx[x];
        int u0  = yuv[p0];
        int v0  = yuv[p0 + 2U];
        int yv0 = s_y_lut[yuv[y0]];
        uint32_t px0 = (uint32_t)s_clip_r5[yv0 + s_rv_lut[v0]]
                     | (uint32_t)s_clip_g6[yv0 + s_gu_lut[u0] + s_gv_lut[v0]]
                     | (uint32_t)s_clip_b5[yv0 + s_bu_lut[u0]];

        uint32_t p1 = s_x_pair_idx[x + 1U];
        uint32_t y1 = s_x_luma_idx[x + 1U];
        int u1  = yuv[p1];
        int v1  = yuv[p1 + 2U];
        int yv1 = s_y_lut[yuv[y1]];
        uint32_t px1 = (uint32_t)s_clip_r5[yv1 + s_rv_lut[v1]]
                     | (uint32_t)s_clip_g6[yv1 + s_gu_lut[u1] + s_gv_lut[v1]]
                     | (uint32_t)s_clip_b5[yv1 + s_bu_lut[u1]];

        dst32[x >> 1U] = px0 | (px1 << 16U);
      }
    }

    /* 3. Copia em bursts de 64 bits (4 pixels por ciclo de barramento) para Layer 1 (0..335) ou Layer 2 (336..479) */
    uint32_t vy_first = s_vy_start[sy];
    uint32_t vy_cnt   = s_vy_count[sy];
    const uint64_t * restrict src64 = (const uint64_t *)s_line_rgb;

    for (uint32_t k = 0U; k < vy_cnt; k++)
    {
      uint32_t vy = vy_first + k;
      if (vy >= VGA_FB_HEIGHT) break;
      uint64_t * restrict fb64 = (uint64_t *)VGA_GetLinePtr(vy);
      for (uint32_t w = 0U; w < (VGA_FB_WIDTH / 4U); w++)
      {
        fb64[w] = src64[w];
      }
    }
  }
}

/* ============================================================================
 * CALLBACKS DO DMA1_STREAM1 (MODO DOUBLE-BUFFER + HALF/FULL TRANSFER = 4 SLOTS)
 * - M0AR aponta para dcmi_ring_buf[0..1] (Slots 0 e 1)
 * - M1AR aponta para dcmi_ring_buf[2..3] (Slots 2 e 3)
 * O hardware do DMA alterna automaticamente 0 -> 1 -> 2 -> 3 -> 0 sem intervenção!
 * ============================================================================ */
static inline void VGA_DCMI_EnqueueSlot(uint8_t slot_idx)
{
  uint8_t s = g_strip_counter;
  g_last_strip_cyccnt = DWT->CYCCNT;
  uint32_t next_head = (g_q_head + 1U) & STRIP_QUEUE_MASK;
  if (next_head != g_q_tail)
  {
    g_q_slot[g_q_head]  = slot_idx;
    g_q_strip[g_q_head] = s;
    __DMB();
    g_q_head = next_head;
  }
  g_strip_counter = (uint8_t)((s + 1U) % BT656_STRIPS_PER_FIELD);
}

static void VGA_DCMI_DMA_M0HalfCplt(DMA_HandleTypeDef *hdma)
{
  UNUSED(hdma);
  VGA_DCMI_EnqueueSlot(0U); /* Slot 0 pronto (1ª metade de M0AR) */
}

static void VGA_DCMI_DMA_M0FullCplt(DMA_HandleTypeDef *hdma)
{
  UNUSED(hdma);
  VGA_DCMI_EnqueueSlot(1U); /* Slot 1 pronto (2ª metade de M0AR; CT mudou 0 -> 1) */
}

static void VGA_DCMI_DMA_M1HalfCplt(DMA_HandleTypeDef *hdma)
{
  UNUSED(hdma);
  VGA_DCMI_EnqueueSlot(2U); /* Slot 2 pronto (1ª metade de M1AR) */
}

static void VGA_DCMI_DMA_M1FullCplt(DMA_HandleTypeDef *hdma)
{
  UNUSED(hdma);
  VGA_DCMI_EnqueueSlot(3U); /* Slot 3 pronto (2ª metade de M1AR; CT mudou 1 -> 0) */
}

static void VGA_DCMI_DMA_Error(DMA_HandleTypeDef *hdma)
{
  UNUSED(hdma);
}

/* ============================================================================
 * INICIALIZAÇÃO / REARME LIMPO DO DCMI + DMA1_STREAM1 EM MODO DOUBLE-BUFFER (4 SLOTS)
 * ============================================================================ */
static void VGA_Converter_InitDCMI(void)
{
  DCMI->CR &= ~(DCMI_CR_CAPTURE | DCMI_CR_ENABLE);

  if (hdma_dcmi.State == HAL_DMA_STATE_BUSY)
  {
    (void)HAL_DMA_Abort(&hdma_dcmi);
  }

  /* Garante que o DMA1_Stream1 inicie sempre pelo Buffer Memory 0 (CT = 0 -> Slot 0) */
  ((DMA_Stream_TypeDef *)hdma_dcmi.Instance)->CR &= ~DMA_SxCR_CT;

  /* Reset físico do periférico DCMI: esvazia 100% o FIFO interno de 4 bytes */
  __HAL_RCC_DCMI_FORCE_RESET();
  __NOP();
  __NOP();
  __HAL_RCC_DCMI_RELEASE_RESET();

  /* Códigos ITU-R BT.656 travados exclusivamente no Campo 1 (F = 0, 30 FPS em 480i / 60 FPS em 240p):
   * FSC=0xAB (VBLANK SAV), FEC=0xB6 (VBLANK EAV), LSC=0x80 (Active SAV), LEC=0x9D (Active EAV).
   * Máscara ESUR=0xFFFFFFFF: valida todos os 8 bits (incluindo Bit 6 = F e paridades P3..P0),
   * descartando o Campo 2 (F = 1) em hardware para eliminar 100% a tremida vertical do entrelaçamento 480i. */
  DCMI->IER  = 0U;
  DCMI->ICR  = 0x1FU;
  DCMI->ESCR = (0xABUL) |
               (0x80UL << DCMI_ESCR_LSC_Pos) |
               (0x9DUL << DCMI_ESCR_LEC_Pos) |
               (0xB6UL << DCMI_ESCR_FEC_Pos);
  DCMI->ESUR = 0xFFFFFFFFUL;

  /* Janela CROP: 720 pixels (1440 clocks) x 216 linhas ativas a partir de Y0 = 11 */
  DCMI->CWSTRTR = (0UL) | ((uint32_t)BT656_CROP_Y0 << DCMI_CWSTRT_VST_Pos);
  DCMI->CWSIZER = (((BT656_SRC_WIDTH * 2UL) - 1UL)) |
                  (((uint32_t)BT656_CAPTURE_LINES - 1UL) << DCMI_CWSIZE_VLINE_Pos);

  /* Configura CR: Embedded Sync, Falling PIXCLK, 8-bit, Crop habilitado, modo Continuous */
  DCMI->CR = DCMI_SYNCHRO_EMBEDDED |
             DCMI_PCKPOLARITY_FALLING |
             DCMI_EXTEND_DATA_8B |
             DCMI_CR_CROP;

  g_strip_counter = 0U;
  g_last_strip_cyccnt = DWT->CYCCNT;
  g_q_head = 0U;
  g_q_tail = 0U;

  hdma_dcmi.XferHalfCpltCallback   = VGA_DCMI_DMA_M0HalfCplt;
  hdma_dcmi.XferM1CpltCallback     = VGA_DCMI_DMA_M0FullCplt;
  hdma_dcmi.XferM1HalfCpltCallback = VGA_DCMI_DMA_M1HalfCplt;
  hdma_dcmi.XferCpltCallback       = VGA_DCMI_DMA_M1FullCplt;
  hdma_dcmi.XferErrorCallback      = VGA_DCMI_DMA_Error;

  DCMI->CR |= DCMI_CR_ENABLE;
  if (HAL_DMAEx_MultiBufferStart_IT(&hdma_dcmi,
                                    (uint32_t)&DCMI->DR,
                                    (uint32_t)&dcmi_ring_buf[0][0],
                                    (uint32_t)&dcmi_ring_buf[2][0],
                                    (uint32_t)BT656_RING_WORDS) == HAL_OK)
  {
    DCMI->CR |= DCMI_CR_CAPTURE;
  }
}

/* ============================================================================
 * CONFIGURAÇÃO DO DECODIFICADOR ANALÓGICO TVP5150 VIA SOFT-I2C (PB15/PB7)
 * ============================================================================ */
static uint8_t VGA_Converter_ConfigureTVP5150(void)
{
  if (tvp5150_i2c_addr == 0U)
  {
    if (SoftI2C_IsDeviceReady(TVP5150_I2C_ADDR_PRIMARY, 2U) == HAL_OK)
    {
      tvp5150_i2c_addr = TVP5150_I2C_ADDR_PRIMARY;
    }
    else if (SoftI2C_IsDeviceReady(TVP5150_I2C_ADDR_SECONDARY, 2U) == HAL_OK)
    {
      tvp5150_i2c_addr = TVP5150_I2C_ADDR_SECONDARY;
    }
    else
    {
      g_tvp_chip_id = 0U;
      return 0U;
    }
  }

  uint8_t msb = 0U, lsb = 0U;
  if (SoftI2C_Mem_Read8(tvp5150_i2c_addr, 0x80U, &msb) == HAL_OK &&
      SoftI2C_Mem_Read8(tvp5150_i2c_addr, 0x81U, &lsb) == HAL_OK)
  {
    g_tvp_chip_id = (uint16_t)(((uint16_t)msb << 8U) | lsb);
  }

  (void)SoftI2C_Mem_Write8(tvp5150_i2c_addr, 0x00U, 0x00U);     /* Entrada RCA fixa em AIP1A */
  (void)SoftI2C_Mem_Write8(tvp5150_i2c_addr, 0x02U, 0x00U);     /* Operação normal */
  (void)SoftI2C_Mem_Write8(tvp5150_i2c_addr, 0x03U, 0x2DU);     /* Habilita saídas digitais e travamento de pinos */
  (void)SoftI2C_Mem_Write8(tvp5150_i2c_addr, 0x04U, 0x3FU);     /* Autoswitch mask padrão */
  (void)SoftI2C_Mem_Write8(tvp5150_i2c_addr, 0x07U, 0x60U);     /* Luminance Processing #1 (padrão de fábrica 0x60: Bit 5=1 sem cabeçalhos raw) */
  (void)SoftI2C_Mem_Write8(tvp5150_i2c_addr, 0x08U, 0x04U);     /* Luminance Processing #2: Comb Filter 2D ativo + Peaking suave 0.5 (sem overshoot) */
  (void)SoftI2C_Mem_Write8(tvp5150_i2c_addr, 0x09U, 0x76U);     /* Brightness (0x09 = 118): preserva a marca d'água "Wii" nos quadros claros */
  (void)SoftI2C_Mem_Write8(tvp5150_i2c_addr, 0x0AU, 0x80U);     /* Saturation (padrão de fábrica 0x80 = 128) */
  (void)SoftI2C_Mem_Write8(tvp5150_i2c_addr, 0x0BU, 0x00U);     /* Hue Control (padrão de fábrica 0x00 = 0 graus) */
  (void)SoftI2C_Mem_Write8(tvp5150_i2c_addr, 0x0CU, 0x7EU);     /* Contrast (0x0C = 126): mantém degradê cinza uniforme nos quadros vazios */
  (void)SoftI2C_Mem_Write8(tvp5150_i2c_addr, 0x0DU, 0x07U);     /* Bit 6=0: Limitador digital [16..235 / 16..240] ativo (impede falsos SAV/EAV no BT.656!) */
  (void)SoftI2C_Mem_Write8(tvp5150_i2c_addr, 0x0FU, 0x02U);     /* Saídas ativas */
  (void)SoftI2C_Mem_Write8(tvp5150_i2c_addr, 0x06U, 0x11U);     /* Limiar baixo do Color Killer */
  (void)SoftI2C_Mem_Write8(tvp5150_i2c_addr, 0x01U, 0x05U);     /* Clamping e AGC originais (preserva janela do Color Burst no back-porch) */
  (void)SoftI2C_Mem_Write8(tvp5150_i2c_addr, 0x28U, 0x02U);     /* Padrão fixo: NTSC-M 60 Hz */

  (void)SoftI2C_Mem_Read8(tvp5150_i2c_addr, 0x88U, &g_tvp_reg88);
  return 1U;
}

/* Consulta Status Register #1 (0x88) do TVP5150 via Soft-I2C (~0.42 ms):
 * Essencial em modo ITU-R BT.656 pois o TVP5150 entra em free-running e continua
 * gerando códigos SAV/EAV mesmo sem cabo RCA conectado. Retorna 1 somente quando
 * H-Sync Lock (Bit 1) e V-Sync Lock (Bit 2) estão travados no sinal RCA real. */
static uint8_t VGA_Converter_CheckTVPLock(void)
{
  if (tvp5150_i2c_addr == 0U || g_tvp_chip_id != 0x5150U)
  {
    if (VGA_Converter_ConfigureTVP5150() == 0U)
    {
      g_tvp_reg88 = 0U;
      return 0U;
    }
  }
  else
  {
    if (SoftI2C_Mem_Read8(tvp5150_i2c_addr, 0x88U, &g_tvp_reg88) != HAL_OK)
    {
      tvp5150_i2c_addr = 0U;
      g_tvp_chip_id = 0U;
      g_tvp_reg88 = 0U;
      return 0U;
    }
  }

  return ((tvp5150_i2c_addr != 0U) &&
          (g_tvp_chip_id == 0x5150U) &&
          ((g_tvp_reg88 & 0x06U) == 0x06U)) ? 1U : 0U;
}

/* Trava o sistema na tela de Standby (Sem Sinal RCA) e bloqueia o botão KEY */
static void VGA_Converter_EnterNoSignal(uint32_t now)
{
  g_signal_locked     = 0U;
  g_display_mode      = VGA_MODE_VIDEO_NORMAL;
  g_tvp_unlock_count  = 0U;
  g_test_need_redraw  = 0U;
  g_white_need_redraw = 0U;
  LTDC->BCCR          = 0x00000000UL;
  VGA_DrawStandbyScreen();
  g_last_poll_tick    = now;
}

/* ============================================================================
 * INICIALIZAÇÃO DO LTDC EM CAMADA ÚNICA (544x480 RGB565 100% EM AXI SRAM)
 * - Alocado integralmente na AXI SRAM (0x24000000 - 522.240 bytes <= 512 KB),
 *   exibindo todas as 480 linhas verticais (sem faixa preta inferior) e todas as
 *   colunas do Wii dentro da área visível 4:3 do monitor (sem corte à direita).
 * ============================================================================ */
static void VGA_Converter_InitLTDC(void)
{
  LTDC_LayerCfgTypeDef layer1 = {0};

  hltdc.Instance = LTDC;
  hltdc.Init.HSPolarity = LTDC_HSPOLARITY_AL;
  hltdc.Init.VSPolarity = LTDC_VSPOLARITY_AL;
  hltdc.Init.DEPolarity = LTDC_DEPOLARITY_AL;
  hltdc.Init.PCPolarity = LTDC_PCPOLARITY_IPC;

  /* VESA 640x480 @ 60Hz Padrão (Pixel Clock = 25.200 MHz):
   * H: Sync=96, BackPorch=48, Active=640, FrontPorch=16 (Total=800)
   * V: Sync=2,  BackPorch=33, Active=480, FrontPorch=10 (Total=525) */
  hltdc.Init.HorizontalSync     = 96 - 1;
  hltdc.Init.AccumulatedHBP     = 96 + 48 - 1;
  hltdc.Init.AccumulatedActiveW = 96 + 48 + VGA_SCREEN_WIDTH - 1;
  hltdc.Init.TotalWidth         = 96 + 48 + VGA_SCREEN_WIDTH + 16 - 1;

  hltdc.Init.VerticalSync       = 2 - 1;
  hltdc.Init.AccumulatedVBP     = 2 + 33 - 1;
  hltdc.Init.AccumulatedActiveH = 2 + 33 + VGA_SCREEN_HEIGHT - 1;
  hltdc.Init.TotalHeigh         = 2 + 33 + VGA_SCREEN_HEIGHT + 10 - 1;

  hltdc.Init.Backcolor.Red   = 0;
  hltdc.Init.Backcolor.Green = 0;
  hltdc.Init.Backcolor.Blue  = 0;

  if (HAL_LTDC_Init(&hltdc) != HAL_OK)
  {
    Error_Handler();
  }

  /* Camada Única (544 x 480 completa de Y = 0..479 em AXI SRAM) */
  layer1.WindowX0        = VGA_BORDER_LEFT;
  layer1.WindowX1        = VGA_BORDER_LEFT + VGA_FB_WIDTH;
  layer1.WindowY0        = 0;
  layer1.WindowY1        = VGA_FB_HEIGHT;
  layer1.PixelFormat     = LTDC_PIXEL_FORMAT_RGB565;
  layer1.Alpha           = 255;
  layer1.Alpha0          = 0;
  layer1.BlendingFactor1 = LTDC_BLENDING_FACTOR1_PAxCA;
  layer1.BlendingFactor2 = LTDC_BLENDING_FACTOR2_PAxCA;
  layer1.FBStartAdress   = (uint32_t)vga_fb;
  layer1.ImageWidth      = VGA_FB_WIDTH;
  layer1.ImageHeight     = VGA_FB_HEIGHT;
  if (HAL_LTDC_ConfigLayer(&hltdc, &layer1, LTDC_LAYER_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/* ============================================================================
 * INICIALIZAÇÃO COMPLETA DO PIPELINE TVP5150 -> STM32H750 -> VGA
 * ============================================================================ */
void VGA_Converter_Init(void)
{
  /* 1. Habilita clocks de SRAM1, SRAM2 e SRAM3 do domínio D2 (0x30000000, 288 KB) */
  __HAL_RCC_D2SRAM1_CLK_ENABLE();
  __HAL_RCC_D2SRAM2_CLK_ENABLE();
  __HAL_RCC_D2SRAM3_CLK_ENABLE();

  /* 2. Inicializa ECC de 64 bits das regiões NOLOAD (AXI SRAM e RAM_D2) antes de DMA/LTDC */
  uint64_t *p64 = (uint64_t *)vga_fb;
  for (uint32_t i = 0U; i < (sizeof(vga_fb) / sizeof(uint64_t)); i++)
  {
    p64[i] = 0ULL;
  }
  p64 = (uint64_t *)dcmi_ring_buf;
  for (uint32_t i = 0U; i < (sizeof(dcmi_ring_buf) / sizeof(uint64_t)); i++)
  {
    p64[i] = 0ULL;
  }

  /* 3. Gera tabelas BT.601 e escalonamento na DTCM (zero-wait @ 480 MHz) */
  VGA_Converter_InitLUTs();

  /* 4. Inicializa LTDC Single-Layer 512x480 centralizado em 640x480 @ 60Hz */
  VGA_Converter_InitLTDC();

  /* 5. Desenha tela inicial de standby com barras SMPTE e telemetria */
  VGA_DrawStandbyScreen();

  /* 6. Configura decodificador analógico TVP5150 via I2C (PB15/PB7) */
  (void)VGA_Converter_ConfigureTVP5150();

  /* 7. Atualiza tela de standby com o status do TVP5150 */
  VGA_DrawStandbyScreen();

  /* 8. Arma captura contínua ininterrupta no DCMI + DMA1_Stream1 (Modo Circular) */
  uint32_t now = HAL_GetTick();
  g_signal_locked       = 0U;
  g_display_mode        = VGA_MODE_VIDEO_NORMAL;
  g_tvp_unlock_count    = 0U;
  g_test_shift          = 0U;
  g_test_need_redraw    = 0U;
  g_white_need_redraw   = 0U;
  g_last_field_tick     = now - 1000U;
  g_last_poll_tick      = now;
  g_last_tvp_check_tick = now - 250U;
  g_last_test_rot_tick  = now;
  VGA_Converter_InitDCMI();
}

/* ============================================================================
 * TRATAMENTO DO BOTÃO ONBOARD KEY (PC13) — APENAS CLIQUE CURTO (DEBOUNCE 40 ms):
 * Alterna em ciclo (somente quando há sinal RCA NTSC-M travado no TVP5150):
 *   1. Vídeo Normal (Luma + Croma)
 *   2. Somente Croma (UV com Y = 138)
 *   3. Somente Luma (Y escala de cinza)
 *   4. Teste VGA (4 rampas R-2R rotacionando a cada 250 ms)
 *   5. Tela 100% Branca (todos os 16 bits R-2R em nível alto para medição)
 * ============================================================================ */
static void VGA_Converter_HandleButton(uint32_t now)
{
  static uint8_t  btn_stable_state = 0U;
  static uint8_t  btn_last_raw = 0U;
  static uint32_t btn_change_tick = 0U;

  uint8_t raw = (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_SET) ? 1U : 0U;
  if (raw != btn_last_raw)
  {
    btn_last_raw = raw;
    btn_change_tick = now;
    return;
  }

  if ((raw != btn_stable_state) && ((now - btn_change_tick) >= 40U))
  {
    btn_stable_state = raw;

    /* Troca de modo na borda de acionamento, bloqueada quando estiver sem sinal RCA */
    if ((btn_stable_state != 0U) && (g_signal_locked != 0U))
    {
      uint32_t next_mode = (uint32_t)g_display_mode + 1U;
      if (next_mode >= (uint32_t)VGA_MODE_COUNT)
      {
        next_mode = 0U;
      }
      g_display_mode = (VGA_DisplayMode_t)next_mode;
      g_desync_lines = 0U;

      if (g_display_mode == VGA_MODE_TEST_RAMPS)
      {
        LTDC->BCCR = 0x00000000UL;
        g_test_shift = 0U;
        g_test_need_redraw = 1U;
        g_last_test_rot_tick = now;
      }
      else if (g_display_mode == VGA_MODE_WHITE_SCREEN)
      {
        g_white_need_redraw = 1U;
      }
      else
      {
        LTDC->BCCR = 0x00000000UL;
      }
    }
  }
}

/* ============================================================================
 * LOOP PRINCIPAL NÃO-BLOQUEANTE DO CONVERSOR (480 MHz)
 * ============================================================================ */
void VGA_Converter_Step(void)
{
  /* 1. Drena imediatamente todas as faixas de 18 linhas prontas na fila do DMA */
  while (g_q_tail != g_q_head)
  {
    uint8_t slot  = g_q_slot[g_q_tail];
    uint8_t strip = g_q_strip[g_q_tail];
    __DMB();
    g_q_tail = (g_q_tail + 1U) & STRIP_QUEUE_MASK;

    uint32_t now = HAL_GetTick();

    if (g_signal_locked != 0U)
    {
      if (VGA_IsVideoMode(g_display_mode) != 0U)
      {
        VGA_Converter_ProcessStrip(dcmi_ring_buf[slot], strip);
      }

      if (strip == (BT656_STRIPS_PER_FIELD - 1U))
      {
        /* Em operação normal alinhada (g_desync_lines < 16), NUNCA reseta o DCMI/DMA ao fim do campo
         * (mantendo zero flashes e zero ondulação). Se o monitor de back-porch detectar que a barra preta
         * lateral saiu da posição inicial (deslocamento horizontal), ressincroniza imediatamente! */
        if ((VGA_IsVideoMode(g_display_mode) != 0U) && (g_desync_lines >= 16U))
        {
          g_desync_lines = 0U;
          VGA_Converter_InitDCMI();
        }
        else
        {
          g_desync_lines = 0U;
        }

        g_field_count++;
        g_last_field_tick = now;

        /* Heartbeat visual: alterna LED azul E3 (PE3) a cada 15 campos (~0.5 s @ 30 Hz em 480i) */
        if ((g_field_count % 15U) == 0U)
        {
          HAL_GPIO_TogglePin(E3_GPIO_Port, E3_Pin);
        }

        /* Verificação periódica do Reg 0x88 (H/V-Lock) dentro da janela de VBLANK:
         * Garante detecção real de "Sem Sinal RCA" em TODOS os 5 modos mesmo quando o TVP5150
         * entra em free-running BT.656 (continuando a emitir códigos SAV/EAV sem cabo RCA). */
        if ((now - g_last_tvp_check_tick) >= 250U)
        {
          g_last_tvp_check_tick = now;
          if (VGA_Converter_CheckTVPLock() != 0U)
          {
            g_tvp_unlock_count = 0U;
          }
          else
          {
            g_tvp_unlock_count++;
            if (g_tvp_unlock_count >= 2U) /* ~500 ms consecutivos sem H/V-Lock no RCA */
            {
              VGA_Converter_EnterNoSignal(now);
              break;
            }
          }
        }
      }
    }
    else
    {
      /* Sem sinal RCA travado: drena a fila sem sobrescrever a tela de Standby */
      if (strip == (BT656_STRIPS_PER_FIELD - 1U))
      {
        g_last_field_tick = now;
      }
    }
  }

  uint32_t now = HAL_GetTick();

  /* 2. Leitura não-bloqueante do botão onboard KEY (PC13) */
  VGA_Converter_HandleButton(now);

  /* 3. Modos sintéticos: Modo 4 (Teste VGA 250 ms) e Modo 5 (Tela 100% Branca para medição R-2R) */
  if (g_signal_locked != 0U)
  {
    if (g_display_mode == VGA_MODE_TEST_RAMPS)
    {
      if ((g_test_need_redraw != 0U) || ((now - g_last_test_rot_tick) >= VGA_TEST_ROTATE_MS))
      {
        if (g_test_need_redraw == 0U)
        {
          g_test_shift = (uint8_t)((g_test_shift + 1U) & 0x3FU);
        }
        g_test_need_redraw = 0U;
        g_last_test_rot_tick = now;

        VGA_DrawTestRamps(g_test_shift);
      }
    }
    else if ((g_display_mode == VGA_MODE_WHITE_SCREEN) && (g_white_need_redraw != 0U))
    {
      g_white_need_redraw = 0U;
      VGA_DrawWhiteScreen();
    }
  }

  /* 4. Ressincronismo determinístico de campo BT.656 a 60 Hz:
   *    - Limpa eventual flag DCMI_RIS_ERR_RIS gerada pelos códigos de VBLANK fora da janela CROP
   *      sem abortar o campo ativo.
   *    - Se houve Overrun físico do FIFO (DCMI_RIS_OVR_RIS), ou se um campo de 18 linhas/faixa (1.14 ms)
   *      terminou incompleto (g_strip_counter != 0 após > 2.22 ms = SystemCoreClock / 450 ciclos sem nova faixa),
   *      reinicia o DCMI + DMA limpando o FIFO. */
  if ((DCMI->RISR & DCMI_RIS_ERR_RIS) != 0U)
  {
    DCMI->ICR = DCMI_ICR_ERR_ISC;
  }

  if (((DCMI->RISR & DCMI_RIS_OVR_RIS) != 0U) ||
      ((g_strip_counter != 0U) &&
       ((uint32_t)(DWT->CYCCNT - g_last_strip_cyccnt) > (SystemCoreClock / 450UL))))
  {
    VGA_Converter_InitDCMI();
  }

  /* 5. Watchdog de ausência de sinal RCA e reconexão automática:
   *    - Se estava travado e ficou > 1000 ms sem completar nenhum campo BT.656, cai em Standby.
   *    - Enquanto estiver em Standby (g_signal_locked == 0), consulta Reg 0x88 a cada 250 ms e só
   *      destrava os 4 modos quando H-Sync + V-Sync Lock estiverem ativos e o DCMI entregando campos. */
  if (g_signal_locked != 0U)
  {
    if ((now - g_last_field_tick) > 1000U)
    {
      (void)VGA_Converter_CheckTVPLock();
      VGA_Converter_EnterNoSignal(now);
    }
  }
  else
  {
    if ((now - g_last_tvp_check_tick) >= 250U)
    {
      g_last_tvp_check_tick = now;
      uint8_t locked = VGA_Converter_CheckTVPLock();

      if ((locked != 0U) && ((now - g_last_field_tick) <= 500U))
      {
        g_signal_locked    = 1U;
        g_tvp_unlock_count = 0U;
        g_desync_lines     = 0U;
        g_last_field_tick  = now;
        g_display_mode     = VGA_MODE_VIDEO_NORMAL;
        VGA_Converter_InitDCMI();
      }
      else if ((now - g_last_poll_tick) >= 500U)
      {
        g_last_poll_tick = now;
        VGA_DrawStandbyScreen();

        /* Se o periférico DCMI ou o DMA parou de receber, reinicia a captura */
        if (hdma_dcmi.State != HAL_DMA_STATE_BUSY || (DCMI->CR & DCMI_CR_CAPTURE) == 0U)
        {
          VGA_Converter_InitDCMI();
        }

        HAL_GPIO_TogglePin(E3_GPIO_Port, E3_Pin);
      }
    }
  }
}

#if !ENABLE_VGA_TEST
/**
  * @brief Inicialização MSP do LTDC para o Conversor VGA 640x480 @ 60Hz:
  *        - PLL3R = 25.200 MHz exatos (independente do PLL1 de 480 MHz!)
  *        - Mapeamento completo dos 16 bits R-2R + HSYNC/VSYNC validado em bancada
  */
void HAL_LTDC_MspInit(LTDC_HandleTypeDef* ltdcHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  if (ltdcHandle->Instance == LTDC)
  {
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_LTDC;
    if (g_hsi_fallback == 0U)
    {
      /* HSE 25 MHz / 5 * 126 / 25 = 25.200 MHz (VESA 640x480 @ 60Hz Padrão) */
      PeriphClkInitStruct.PLL3.PLL3M = 5;
      PeriphClkInitStruct.PLL3.PLL3N = 126;
      PeriphClkInitStruct.PLL3.PLL3P = 2;
      PeriphClkInitStruct.PLL3.PLL3Q = 2;
      PeriphClkInitStruct.PLL3.PLL3R = 25;
    }
    else
    {
      /* HSI 64 MHz / 16 * 126 / 20 = 25.200 MHz (VESA 640x480 @ 60Hz Padrão) */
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

    __HAL_RCC_LTDC_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    /* Velocidade MEDIUM (~50-60 MHz @ 3.3V): atende com folga o pixel clock VGA de 25.2 MHz
     * (fundamental máx. 12.6 MHz) reduzindo drasticamente ringing/crosstalk sobre PA6 (DCMI_PIXCLK) */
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

    /* PORTA B em AF9: PB0 (LTDC_R3) e PB1 (LTDC_R6) */
    GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    GPIO_InitStruct.Alternate = GPIO_AF9_LTDC;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Alternate = GPIO_AF14_LTDC;

    /* PORTA C: PC0 (R5), PC6 (HSYNC), PC7 (G6) */
    GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_6 | GPIO_PIN_7;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /* PORTA D: PD3 (LTDC_G7 MSB) e PD10 (B3) */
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
#endif /* !ENABLE_VGA_TEST */
