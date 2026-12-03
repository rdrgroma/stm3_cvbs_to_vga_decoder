/**
  ******************************************************************************
  * @file    vga_test.h
  * @brief   Módulo de teste para validação da rede R-2R e sincronismos VGA
  *          no projeto conversor funcional (STM32H750VBT6).
  *          Permite ativação/desativação através da macro ENABLE_VGA_TEST.
  ******************************************************************************
  */

#ifndef __VGA_TEST_H__
#define __VGA_TEST_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ============================================================================
 * CONTROLE DO TESTE VGA:
 * 1 = Ativa o teste de linearidade VGA (640x480 @ 60Hz com rotação de cores)
 * 0 = Desativa o teste e retorna a execução normal do conversor
 * ============================================================================ */
#define ENABLE_VGA_TEST 0

#define VGA_WIDTH   640
#define VGA_HEIGHT  480

/* Funções públicas de controle */
void VGA_Test_Init(void);
void VGA_Test_Run(void);
void VGA_Test_Rotate(void);

#if ENABLE_VGA_TEST
extern uint8_t vga_framebuffer[VGA_WIDTH * VGA_HEIGHT];
#endif

#ifdef __cplusplus
}
#endif

#endif /* __VGA_TEST_H__ */
