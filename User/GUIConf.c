/**
  ******************************************************************************
  * @file    GUIConf.c
  * @brief   STemWin 内存分配配置（片内 SRAM，不依赖开发板外扩 SRAM）
  *
  * 原 ST 包里的 GUIConf.c 依赖 ./sram/bsp_fsmc_sram.h（外扩 SRAM 例程），
  * 本工程没有外扩 SRAM，因此这里直接在内部 SRAM 划 32KB 给 emWin。
  *
  * RAM 预算（STM32F103ZE 共 64KB）：
  *   FreeRTOS heap 12KB + 其它 ZI 约 1.6KB + 本 GUI 内存 32KB ≈ 46KB
  ******************************************************************************
  */

#include "GUI.h"

#define GUI_NUMBYTES    (32u * 1024u)

static U32 aHeap[GUI_NUMBYTES / 4];

void GUI_X_Config(void)
{
    GUI_ALLOC_AssignMemory(aHeap, GUI_NUMBYTES);
}
