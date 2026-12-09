# Caneta Ultrassonica — STM8S003F3P6TR

Firmware em C bare-metal (SDCC, arquivo unico `src/main.c`) para driver de caneta ultrassonica piezoelectrica com meia-ponte (`IR2110` + `AUIRFZ44N`), bomba d'agua PWM (`12V`/`24V`), feedback de frequencia (`6N137`) e protecao de sobrecorrente (`MCP6002`).

## Pinagem (STM8S003F3P6TR — TSSOP20)

| Pino | Porta | Sinal | Funcao |
|------|-------|-------|--------|
| 2 | `PD5` | `SerialTX` | `UART1_TX` (115200 8N1) |
| 3 | `PD6` | `SerialRX` | `UART1_RX` (115200 8N1) |
| 4 | `NRST` | `STM_EN` | Reset / SWIM |
| 11 | `PB5` | `sel12v` | Jumper 12V (ativo LOW, pull-up ext. 10k) |
| 12 | `PB4` | `sel24v` | Jumper 24V (ativo LOW, pull-up ext. 10k) |
| 13 | `PC3` | `pwm_Bomba` | PWM 400 Hz da bomba (via `TIM4`) |
| 16 | `PC6` | `Output_B1` | `TIM1_CH1` (`AFR0=1`) -> `IR2110 LIN` |
| 17 | `PC7` | `Output_A1` | `TIM1_CH2` (`AFR0=1`) -> `IR2110 HIN` |
| 18 | `PD1` | `SWIO` | SWIM |
| 19 | `PD2` | `FeedBackFreq1` | Entrada `EXTI` (borda de subida) <- `6N137` |
| 20 | `PD3` | `Prot_curto1` | `ADC1 AIN4` (protecao de sobrecorrente ativa por padrao) |

## Compilacao

- Linux: `make` (gera `Caneta_Ultrassonica.hex`)
- Windows: executar `compilar.bat` (usa SDCC instalado em `C:\Program Files\SDCC\bin`)
- Gravacao: `make flash` (ST-LINK V2 via SWIM)

## Comandos UART (`115200 8N1`, fim de linha `\r\n`)

| Comando | Descricao |
|---------|-----------|
| `ON` / `OFF` | Liga (com soft-start) ou desliga o ultrassom imediatamente |
| `PWR <0-100>` | Ajusta potencia do ultrassom (%) |
| `FREQ <20000-45000>` | Define frequencia manual em Hz (padrao `28000`) |
| `SCAN` | Varredura de ressonancia em 2 estagios (grossa 500 Hz + fina 100 Hz a 25% de potencia; tambem roda automaticamente ao ligar) |
| `AUTO <0\|1>` | Liga/desliga rastreamento automatico (ativo por padrao: sincronismo `PD2` + pico de corrente `PD3`) |
| `BOMB <0-100>` | Ajusta vazao da bomba (%) — limitado a 50% com `sel12v` |
| `BMUS <0\|1>` | `1` = bomba acompanha ON/OFF do ultrassom; `0` = bomba independente |
| `DEAD <6-48>` | Dead-time da meia-ponte em ticks de 62,5 ns (padrao `16` = 1,0 us) |
| `PROT <0\|1>` | Liga/desliga protecao `Prot_curto1` em `PD3/AIN4` |
| `OCP <50-1000>` | Limiar ADC (0–1023) de desarme de sobrecorrente (padrao `600`) |
| `STAT` | Exibe telemetria completa |
| `SAVE` | Grava configuracao atual na EEPROM interna |
| `CLR` | Limpa falha travada (`FAULT`) |
