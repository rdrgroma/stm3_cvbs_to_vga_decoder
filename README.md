# Conversor de Vídeo Analógico (RCA / CVBS) para VGA — STM32H750VBT6

Firmware de um conversor de vídeo em tempo real desenvolvido como Trabalho de Conclusão de Curso (TCC) em Eletrônica, realizando a cadeia completa **Analógico → Digital → Processamento Digital → Analógico**:

```text
[Fonte RCA / Nintendo Wii (NTSC-M)]
        │ Vídeo Composto Analógico (CVBS)
        ▼
[TVP5150AM1] ◄── Configuração e monitoramento via Soft-I2C (PB15/PB7, 100 kHz)
        │ ITU-R BT.656 (8 bits YCbCr 4:2:2 @ 27 MHz, sincronismo embutido SAV/EAV)
        ▼
[STM32H750VBT6 @ 480 MHz]
  • DCMI + DMA1_Stream1 em modo Double-Buffer Circular na RAM_D2 (101,25 KB)
  • Conversão YUV422 → RGB565 nativo + escalonamento (692×216 → 544×480) via LUTs na DTCMRAM
  • Controlador LTDC (PLL3R = 25,200 MHz) lendo framebuffer único RGB565 na AXI SRAM (510 KB)
        │ 16 bits RGB565 (5R + 6G + 5B) + HSYNC + VSYNC
        ▼
[Rede DAC Resistiva R-2R (16 bits)] ──► [Conector VGA DB15] ──► [Monitor VGA 640×480 @ 60 Hz]
```

---

## Principais Recursos

- **Captura ITU-R BT.656 (NTSC-M, entrada `AIP1A`)** travada no Campo 1 (`F = 0`) via `DCMI->ESUR = 0xFFFFFFFF` para eliminar a tremidinha vertical do entrelaçamento 480i.
- **Saída VGA VESA 640×480 @ 60 Hz** gerada integralmente por hardware (`LTDC` com pixel clock exato de `25,200 MHz` no `PLL3R`, `HSYNC = 31,50 kHz`, `VSYNC = 60,00 Hz`).
- **Rede DAC R-2R 16 bits (`RGB565` nativo)**: 5 bits Vermelho (`R7..R3` com `PC0 = LTDC_R5`), 6 bits Verde (`G7..G2`), 5 bits Azul (`B7..B3`) = 65.536 cores.
- **Detecção real de "Sem Sinal RCA"**: monitora periodicamente o registrador `0x88` (H/V-Lock) do TVP5150 durante o VBLANK, mantendo a tela de Standby (barras SMPTE + diagnóstico) ativa caso o cabo RCA seja desconectado em qualquer modo.
- **5 modos de exibição no botão onboard `KEY` (`PC13`, clique curto)** — ativos quando há sinal RCA válido:
  1. **Vídeo Normal** (Luma + Croma → RGB565)
  2. **Somente Croma** (`Cb/Cr` sobre luminância fixa `Y = 138`)
  3. **Somente Luma** (`Y` em escala de cinza)
  4. **Teste VGA** (4 rampas horizontais Cinza / Vermelho / Verde / Azul rotacionando a cada 250 ms)
  5. **Tela 100% Branca** (`0xFFFF` + `LTDC->BCCR = 0x00FFFFFF`, todos os 16 bits da rede R-2R em nível alto para medição em bancada)

---

## Como Compilar o Projeto (Passo a Passo Simples)

### Pré-requisitos
- **STM32CubeIDE** (recomendado versão 1.13 ou superior, com toolchain *MCU ARM GCC* integrada).
- Para gravação na placa:
  - **ST-Link V2/V3** (via interface SWD `PA13`/`PA14`), **ou**
  - **STM32CubeProgrammer** + cabo **USB** (via modo bootloader interno **USB DFU**).

### Passo 1 — Importar o projeto no STM32CubeIDE
1. Clone ou baixe este repositório para uma pasta no seu computador.
2. Abra o **STM32CubeIDE**.
3. Vá em **File → Import... → General → Existing Projects into Workspace** e clique em **Next**.
4. Em **Select root directory**, clique em **Browse...** e selecione a pasta raiz deste repositório (onde está o arquivo `.project`).
5. Marque o projeto (`teste_lcd`) na lista e clique em **Finish**.

### Passo 2 — Compilar
1. No *Project Explorer* (coluna esquerda), clique com o botão direito sobre o projeto `teste_lcd`.
2. Clique em **Build Project** (ou pressione `Ctrl + B`).
3. Ao final da compilação, os binários serão gerados automaticamente na pasta `Debug/` (por exemplo, `Debug/teste_lcd.elf`).
   - *Nota:* O módulo de vídeo `Src/vga_converter.c` já aplica `#pragma GCC optimize ("O3")` internamente, garantindo desempenho máximo mesmo compilando no perfil **Debug**.
   - *Opcional:* Para gerar também arquivos `.hex` ou `.bin`, acesse **Project → Properties → C/C++ Build → Settings → MCU/MPU Post build outputs** e marque as opções desejadas.

> **Importante — NÃO regenere o código pelo arquivo `teste_lcd.ioc`!**
> O arquivo `.ioc` é mantido apenas como referência inicial do projeto no CubeMX. Configurações críticas — como o clock em **480 MHz (VOS0)**, o barramento **Soft-I2C (`PB15`/`PB7`)**, o remapeamento de **`DCMI_D5` (`PB6`)**, o **LTDC (`PC0 = R5` e `PLL3R = 25,2 MHz`)** e o linker script **`STM32H750VBTX_FLASH.ld`** — foram otimizadas manualmente no código-fonte. Regenerar o código pelo CubeMX pode sobrescrever essas alterações.

### Passo 3 — Gravar no STM32H750VBT6

#### Opção A: Via ST-Link (SWD — gravação e depuração)
1. Conecte o gravador ST-Link aos pinos `SWDIO` (`PA13`), `SWCLK` (`PA14`), `GND` e `3V3`.
2. No STM32CubeIDE, clique em **Run → Run** (`Ctrl + F11`) ou **Run → Debug** (`F11`).

#### Opção B: Via Porta USB (Bootloader USB DFU — sem ST-Link)
1. Com a placa desconectada da USB (garantindo que o TVP5150 inicie em *High-Z* em `PA9`/`PA10`), **mantenha o botão `BOOT0` pressionado**, conecte o cabo USB ao computador, aguarde ~1 segundo e solte `BOOT0`.
2. Abra o **STM32CubeProgrammer**, selecione a interface **USB** no canto superior direito, clique em atualizar e em **Connect**.
3. Na aba **Erasing & Programming**, selecione o arquivo `Debug/teste_lcd.elf` (ou `.bin` no endereço `0x08000000`) e clique em **Start Programming**.
4. Clique em **Disconnect** e pressione **`NRST`** (ou reconecte a USB sem segurar `BOOT0`) para iniciar o conversor.

---

## Estrutura dos Arquivos

```text
.
├── Inc/                    # Arquivos de cabeçalho (.h), incluindo vga_converter.h
├── Src/                    # Código-fonte principal (main.c, vga_converter.c, dcmi.c, i2c.c, etc.)
├── Startup/                # Código de inicialização em Assembly (startup_stm32h750vbtx.s)
├── Drivers/                # Bibliotecas STM32CubeH7 HAL e ARM CMSIS necessárias à compilação
├── STM32H750VBTX_FLASH.ld  # Linker script com particionamento DTCMRAM / AXI SRAM / RAM_D2
├── .project / .cproject    # Configuração de projeto e build do STM32CubeIDE
├── .settings/              # Preferências de linguagem e indexação do STM32CubeIDE
├── teste_lcd.ioc           # Referência inicial do STM32CubeMX (não regenerar)
├── LEGALCODE.txt           # Termos da licença CC BY-NC-SA 4.0 International
└── README.md               # Este arquivo
```

---

## Resumo da Pinagem

### TVP5150AM1 ↔ STM32H750VBT6
- **BT.656 Dados (`YOUT0..YOUT7`):** `PA9`, `PA10`, `PC8`, `PC9`, `PE4`, `PB6`, `PE5`, `PE6` (`AF13_DCMI`)
- **BT.656 Clock (`SCLK/PCLK` 27 MHz):** `PA6` (`AF13_DCMI`)
- **Soft-I2C (`SCL` / `SDA` 100 kHz):** `PB15` / `PB7` (`Output Open-Drain + Pull-up`)

### STM32H750VBT6 ↔ Rede R-2R (16 bits) ↔ VGA (DB15)
- **Vermelho (`R7..R3` → DB15 Pino 1):** `PE15` (`AF14`), `PB1` (`AF9`), `PC0` (`AF14`), `PA5` (`AF14`), `PB0` (`AF9`)
- **Verde (`G7..G2` → DB15 Pino 2):** `PD3`, `PC7`, `PB11`, `PB10`, `PE11`, `PE9` (`AF14`)
- **Azul (`B7..B3` → DB15 Pino 3):** `PB9`, `PB8`, `PA3`, `PE12`, `PD10` (`AF14`)
- **Sincronismos (direto ao DB15):** `PC6` (`HSYNC` → Pino 13) e `PA4` (`VSYNC` → Pino 14)
- **Controle / Sinalização / Proteção:** `PC13` (Botão `KEY`), `PE3` (LED azul), `PB2` (fixo em `0 V` isolando a Flash QSPI W25Q64 onboard)

---

## Licença

Este projeto (código-fonte autoral em `Src/`, `Inc/`, linker script modificado e documentação) é distribuído sob a licença **Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International (CC BY-NC-SA 4.0)**, conforme descrito no arquivo [`LEGALCODE.txt`](LEGALCODE.txt).

De acordo com os termos da **CC BY-NC-SA 4.0**, você pode:
- **Compartilhar** — copiar e redistribuir o material em qualquer suporte ou formato;
- **Adaptar** — remixar, transformar e criar a partir do material;

Desde que respeite obrigatoriamente as seguintes condições:
- **Atribuição (`BY`)** — dar o crédito apropriado ao autor, fornecer um link para a licença e indicar se foram feitas alterações;
- **Uso Não Comercial (`NC`)** — você **não** pode utilizar o material para fins comerciais;
- **CompartilhaIgual (`SA`)** — se você remixar, transformar ou criar a partir deste material, deverá distribuir suas contribuições sob a **mesma licença** (`CC BY-NC-SA 4.0`).

Texto oficial completo da licença: <https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode>

### Componentes de Terceiros
Os drivers de hardware localizados no diretório `Drivers/` (**STM32CubeH7 HAL Driver** da STMicroelectronics e **CMSIS** da ARM) mantêm suas licenças originais próprias, disponíveis nos arquivos `LICENSE.txt` dentro de `Drivers/`.
