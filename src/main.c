/**
  ******************************************************************************
  * @file    main.c
  * @brief   Caneta Ultrassonica - Firmware para STM8S003F3P6TR (TSSOP20)
  *
  *          Recursos implementados:
  *            - Chaveamento meia-ponte complementar em HARDWARE (TIM1 modo
  *              center-aligned, PC6=TIM1_CH1/LIN e PC7=TIM1_CH2/HIN) com
  *              dead-time garantido em hardware, sem risco de shoot-through.
  *            - Remapeamento automatico do Option Byte OPT2 (AFR0=1).
  *            - Soft-start progressivo de potencia (rampa suave de duty).
  *            - Calibracao automatica no boot (varredura grossa 500 Hz + fina
  *              100 Hz em < 1 s a 25% de potencia) para aferir a ressonancia
  *              real da pastilha a cada energizacao, mantendo ajuste fino
  *              continuo (AUTO=1) durante o uso.
  *            - PWM da bomba d'agua em HARDWARE (PA3 / TIM2_CH3, 1 kHz) com
  *              limitacao automatica de tensao pelo jumper J1 (sel12v = teto 50%,
  *              sel24v = teto 100%, sem jumper = bomba bloqueada por seguranca).
  *            - Protecao contra sobrecorrente/curto ativa por padrao em
  *              Prot_curto1 no pino 20 (PD3 / AIN4), desarmando o circuito.
  *            - Interface UART1 (115200 8N1 em PD5/PD6) para comando e
  *              telemetria em tempo real, com salvamento em EEPROM interna.
  *            - Watchdog independente (IWDG ~512 ms).
  *
  *          Compilador: SDCC (sdcc -mstm8 --std-sdcc99 --opt-code-size src/main.c)
  *          Arquivo unico, acesso direto a registradores (sem StdPeriph).
  *
  * Pinagem STM8S003F3P6TR (TSSOP20) conforme esquema:
  *   PD5  (2)  SerialTX       UART1_TX (115200 8N1)
  *   PD6  (3)  SerialRX       UART1_RX (115200 8N1)
  *   NRST (4)  STM_EN         Reset externo (SW1 / JP1)
  *   PA3  (10) pwm_Bomba      TIM2_CH3 (PWM hardware 1 kHz)
  *   PB5  (11) sel12v         Entrada open-drain (pull-up ext 10k, ativo LOW)
  *   PB4  (12) sel24v         Entrada open-drain (pull-up ext 10k, ativo LOW)
  *   PC6  (16) Output_B1      TIM1_CH1 (AFR0=1) -> IR2110 LIN (low-side)
  *   PC7  (17) Output_A1      TIM1_CH2 (AFR0=1) -> IR2110 HIN (high-side)
  *   PD1  (18) SWIO           SWIM (programacao/debug)
  *   PD2  (19) FeedBackFreq1  Entrada EXTI borda subida <- 6N137 pino 6
  *   PD3  (20) Prot_curto1    ADC1 AIN4 <- U8.1 / C2 (ativo por padrao)
  ******************************************************************************
  */

#include <stdint.h>

/* ========================= Registradores STM8S003 ========================= */
#define _SFR8(a)            (*(volatile uint8_t *)(a))

typedef struct
{
  volatile uint8_t ODR;
  volatile uint8_t IDR;
  volatile uint8_t DDR;
  volatile uint8_t CR1;
  volatile uint8_t CR2;
} GPIO_TypeDef;

#define GPIOA               ((GPIO_TypeDef *)0x5000)
#define GPIOB               ((GPIO_TypeDef *)0x5005)
#define GPIOC               ((GPIO_TypeDef *)0x500A)
#define GPIOD               ((GPIO_TypeDef *)0x500F)

/* FLASH / EEPROM / Option Bytes */
#define FLASH_CR1           _SFR8(0x505A)
#define FLASH_CR2           _SFR8(0x505B)
#define FLASH_NCR2          _SFR8(0x505C)
#define FLASH_IAPSR         _SFR8(0x505F)
#define FLASH_DUKR          _SFR8(0x5064)
#define FLASH_CR2_OPT       ((uint8_t)0x80)
#define FLASH_IAPSR_DUL     ((uint8_t)0x08)
#define FLASH_IAPSR_EOP     ((uint8_t)0x04)

#define OPT2                _SFR8(0x4803)
#define NOPT2               _SFR8(0x4804)
#define OPT2_AFR0           ((uint8_t)0x01)

#define EEPROM_BASE         ((uint16_t)0x4000)

/* EXTI */
#define EXTI_CR1            _SFR8(0x50A0)

/* Clock */
#define CLK_CKDIVR          _SFR8(0x50C6)

/* Watchdog IWDG */
#define IWDG_KR             _SFR8(0x50E0)
#define IWDG_PR             _SFR8(0x50E1)
#define IWDG_RLR            _SFR8(0x50E2)

/* UART1 */
#define UART1_SR            _SFR8(0x5230)
#define UART1_DR            _SFR8(0x5231)
#define UART1_BRR1          _SFR8(0x5232)
#define UART1_BRR2          _SFR8(0x5233)
#define UART1_CR1           _SFR8(0x5234)
#define UART1_CR2           _SFR8(0x5235)
#define UART1_CR3           _SFR8(0x5236)
#define UART1_SR_TXE        ((uint8_t)0x80)
#define UART1_SR_RXNE       ((uint8_t)0x20)
#define UART1_SR_OR         ((uint8_t)0x08)

/* TIM1 (16-bit Advanced Control Timer - Meia-ponte Ultrassom) */
#define TIM1_CR1            _SFR8(0x5250)
#define TIM1_EGR            _SFR8(0x5257)
#define TIM1_CCMR1          _SFR8(0x5258)
#define TIM1_CCMR2          _SFR8(0x5259)
#define TIM1_CCER1          _SFR8(0x525C)
#define TIM1_CNTRH          _SFR8(0x525E)
#define TIM1_CNTRL          _SFR8(0x525F)
#define TIM1_PSCRH          _SFR8(0x5260)
#define TIM1_PSCRL          _SFR8(0x5261)
#define TIM1_ARRH           _SFR8(0x5262)
#define TIM1_ARRL           _SFR8(0x5263)
#define TIM1_CCR1H          _SFR8(0x5265)
#define TIM1_CCR1L          _SFR8(0x5266)
#define TIM1_CCR2H          _SFR8(0x5267)
#define TIM1_CCR2L          _SFR8(0x5268)
#define TIM1_BKR            _SFR8(0x526D)
#define TIM1_OISR           _SFR8(0x526F)
#define TIM1_BKR_MOE        ((uint8_t)0x80)

/* TIM2 (16-bit General Purpose Timer - PWM hardware 1 kHz em PA3 / TIM2_CH3) */
#define TIM2_CR1            _SFR8(0x5300)
#define TIM2_EGR            _SFR8(0x5306)
#define TIM2_CCMR3          _SFR8(0x5309)
#define TIM2_CCER2          _SFR8(0x530B)
#define TIM2_PSCR           _SFR8(0x530E)
#define TIM2_ARRH           _SFR8(0x530F)
#define TIM2_ARRL           _SFR8(0x5310)
#define TIM2_CCR3H          _SFR8(0x5315)
#define TIM2_CCR3L          _SFR8(0x5316)

/* TIM4 (8-bit Basic Timer - Base de tempo 1 ms) */
#define TIM4_CR1            _SFR8(0x5340)
#define TIM4_IER            _SFR8(0x5343)
#define TIM4_SR             _SFR8(0x5344)
#define TIM4_EGR            _SFR8(0x5345)
#define TIM4_CNTR           _SFR8(0x5346)
#define TIM4_PSCR           _SFR8(0x5347)
#define TIM4_ARR            _SFR8(0x5348)

/* ADC1 (AIN4 em PD3 para Prot_curto1) */
#define ADC1_CSR            _SFR8(0x5400)
#define ADC1_CR1            _SFR8(0x5401)
#define ADC1_CR2            _SFR8(0x5402)
#define ADC1_CR3            _SFR8(0x5403)
#define ADC1_DRH            _SFR8(0x5404)
#define ADC1_DRL            _SFR8(0x5405)
#define ADC1_TDRL           _SFR8(0x5407)
#define ADC1_CSR_EOC        ((uint8_t)0x80)
#define ADC1_CR1_ADON       ((uint8_t)0x01)

#define enableInterrupts()  __asm__("rim\n")
#define disableInterrupts() __asm__("sim\n")

/* ========================== Constantes do Projeto ========================== */
#define F_CPU_HZ            16000000UL

#define FREQ_MIN_HZ         20000U
#define FREQ_MAX_HZ         45000U
#define FREQ_DEFAULT_HZ     28000U

#define DEADTIME_MIN_TICKS  6U      /* 375 ns @ 16 MHz */
#define DEADTIME_MAX_TICKS  48U     /* 3.0 us @ 16 MHz */
#define DEADTIME_DEF_TICKS  16U     /* 1.0 us @ 16 MHz */

#define PUMP_PWM_ARR        999U    /* 1 MHz / 1000 = 1 kHz PWM hardware em PA3 */
#define PUMP_MAX_12V_CCR    500U    /* 50% duty max (12V em barramento 24V) */
#define PUMP_MAX_24V_CCR    1000U   /* 100% duty max (24V) */

#define OCP_DEFAULT_THRESH  600U    /* ~2.93V no ADC (10-bit, Vref=5.0V) */
#define OCP_TRIP_COUNT      3U      /* 3 leituras consecutivas (~3 ms) */

#define SCAN_POWER_PCT      25U     /* Potencia reduzida durante varredura */
#define SCAN_COARSE_STEP_HZ 500U
#define SCAN_FINE_STEP_HZ   100U
#define SCAN_FINE_SPAN_HZ   500U
#define SCAN_DWELL_MS       15U
#define TRACK_STEP_HZ       100U    /* Passo do rastreamento automatico */
#define TRACK_PERIOD_10MS   3U      /* Ajuste P&O a cada 30 ms */
#define TRACK_ADC_HYST      2U      /* Histerese minima de ADC para evitar ruido */

/* Flags de falha (bitmask) */
#define FAULT_NONE          ((uint8_t)0x00)
#define FAULT_OCP           ((uint8_t)0x01) /* Sobrecorrente / curto (Prot_curto1) */
#define FAULT_NO_FEEDBACK   ((uint8_t)0x02) /* Perda de feedback em modo AUTO */
#define FAULT_JUMPER_INV    ((uint8_t)0x04) /* Jumper sel12v/sel24v ausente ou curto */

/* Modos do jumper J1 */
#define PUMP_MODE_NONE      ((uint8_t)0)
#define PUMP_MODE_12V       ((uint8_t)1)
#define PUMP_MODE_24V       ((uint8_t)2)

/* Persistencia em EEPROM */
#define CFG_MAGIC           ((uint8_t)0xCA)
#define CFG_VERSION         ((uint8_t)0x03)

typedef struct
{
  uint8_t  magic;
  uint8_t  version;
  uint16_t freq_hz;
  uint8_t  power_pct;
  uint8_t  pump_pct;
  uint8_t  deadtime_ticks;
  uint8_t  auto_track;
  uint8_t  prot_en;
  uint8_t  pump_with_us;
  uint16_t ocp_thresh;
  uint8_t  checksum;
} Config_t;

/* ============================ Variaveis Globais ============================ */
static Config_t g_cfg;

static volatile uint32_t g_millis = 0;

static volatile uint16_t g_fb_pulses = 0;
static uint16_t g_fb_freq_hz = 0;

/* Buffer circular UART1 RX */
#define RX_BUF_SIZE 32U
static volatile uint8_t g_rx_buf[RX_BUF_SIZE];
static volatile uint8_t g_rx_head = 0;
static volatile uint8_t g_rx_tail = 0;

static char    g_cmd_line[32];
static uint8_t g_cmd_len = 0;

/* Estado operacional */
static uint8_t  g_us_enabled = 0;
static uint8_t  g_power_cur = 0;       /* Rampa de soft-start (0..100) */
static uint8_t  g_pump_mode = PUMP_MODE_NONE;
static uint8_t  g_fault = FAULT_NONE;
static uint16_t g_adc_ocp = 0;
static uint8_t  g_ocp_cnt = 0;
static uint8_t  g_no_fb_cnt = 0;

/* Estado da varredura (SCAN: 0=parado, 1=grossa, 2=fina) e rastreamento */
static uint8_t  g_scanning = 0;
static uint16_t g_scan_freq = FREQ_MIN_HZ;
static uint16_t g_scan_end_freq = FREQ_MAX_HZ;
static uint16_t g_scan_step_hz = SCAN_COARSE_STEP_HZ;
static uint16_t g_scan_best_freq = FREQ_DEFAULT_HZ;
static uint16_t g_scan_best_score = 0;
static uint16_t g_scan_best_adc = 0;
static uint32_t g_scan_next_ms = 0;

static uint32_t g_adc_acc = 0;
static uint16_t g_adc_samples = 0;
static uint16_t g_adc_avg = 0;
static uint16_t g_track_prev_adc = 0;
static int8_t   g_track_dir = 1;
static uint8_t  g_track_tick = 0;

/* =========================== Prototipos de ISRs =========================== */
void exti_portd_isr(void) __interrupt(6);
void uart1_rx_isr(void)   __interrupt(18);
void tim4_isr(void)       __interrupt(23);

/* ========================== Interrupcoes (ISRs) =========================== */
/* EXTI Port D: conta pulsos de subida em PD2 (FeedBackFreq1) */
void exti_portd_isr(void) __interrupt(6)
{
  if (GPIOD->IDR & (uint8_t)(1U << 2))
  {
    g_fb_pulses++;
  }
}

/* UART1 RX: armazena byte no buffer circular */
void uart1_rx_isr(void) __interrupt(18)
{
  uint8_t sr = UART1_SR;
  if (sr & (UART1_SR_RXNE | UART1_SR_OR))
  {
    uint8_t ch = UART1_DR;
    uint8_t next = (uint8_t)((g_rx_head + 1U) & (RX_BUF_SIZE - 1U));
    if (next != g_rx_tail)
    {
      g_rx_buf[g_rx_head] = ch;
      g_rx_head = next;
    }
  }
}

/* TIM4 @ 1 kHz (1 ms): base de tempo do sistema */
void tim4_isr(void) __interrupt(23)
{
  TIM4_SR = 0;
  g_millis++;
}

/* =========================== Utilitarios Basicos ========================== */
static uint32_t millis(void)
{
  uint32_t t;
  disableInterrupts();
  t = g_millis;
  enableInterrupts();
  return t;
}

static void iwdg_init(void)
{
  IWDG_KR  = 0xCC; /* Inicia IWDG */
  IWDG_KR  = 0x55; /* Libera escrita PR/RLR */
  IWDG_PR  = 0x06; /* Prescaler /256 -> 500 Hz */
  IWDG_RLR = 0xFF; /* ~512 ms */
  IWDG_KR  = 0xAA; /* Refresh */
}

static void iwdg_feed(void)
{
  IWDG_KR = 0xAA;
}

/* ======================= Option Byte OPT2 (AFR0=1) ======================== */
static void ensure_afr0_enabled(void)
{
  uint16_t timeout;

  if (OPT2 & OPT2_AFR0)
    return;

  /* Destrava EEPROM / Option Bytes */
  FLASH_DUKR = 0xAE;
  FLASH_DUKR = 0x56;
  timeout = 50000U;
  while (!(FLASH_IAPSR & FLASH_IAPSR_DUL) && --timeout) {}
  if (!(FLASH_IAPSR & FLASH_IAPSR_DUL))
    return;

  /* Habilita escrita em Option Bytes */
  FLASH_CR2  |= FLASH_CR2_OPT;
  FLASH_NCR2 &= (uint8_t)~FLASH_CR2_OPT;

  {
    uint8_t new_opt2 = (uint8_t)(OPT2 | OPT2_AFR0);
    OPT2  = new_opt2;
    NOPT2 = (uint8_t)(~new_opt2);
  }

  timeout = 50000U;
  while (!(FLASH_IAPSR & FLASH_IAPSR_EOP) && --timeout) {}

  FLASH_CR2  &= (uint8_t)~FLASH_CR2_OPT;
  FLASH_NCR2 |= FLASH_CR2_OPT;
  FLASH_IAPSR &= (uint8_t)~FLASH_IAPSR_DUL;

  /* Se gravou com sucesso, reinicia via IWDG para ativar o remapeamento AFR0 */
  if (OPT2 & OPT2_AFR0)
  {
    IWDG_KR  = 0xCC;
    IWDG_KR  = 0x55;
    IWDG_PR  = 0x00;
    IWDG_RLR = 0x01;
    while (1) {}
  }
}

/* =============================== EEPROM =================================== */
static uint8_t cfg_calc_checksum(const Config_t *c)
{
  const uint8_t *p = (const uint8_t *)c;
  uint8_t sum = 0x5A;
  uint8_t i;
  for (i = 0; i < (uint8_t)(sizeof(Config_t) - 1U); i++)
    sum ^= p[i];
  return sum;
}

static void cfg_set_defaults(void)
{
  g_cfg.magic          = CFG_MAGIC;
  g_cfg.version        = CFG_VERSION;
  g_cfg.freq_hz        = FREQ_DEFAULT_HZ;
  g_cfg.power_pct      = 50U;
  g_cfg.pump_pct       = 50U;
  g_cfg.deadtime_ticks = DEADTIME_DEF_TICKS;
  g_cfg.auto_track     = 1U; /* Rastreamento automatico PD2 + pico PD3 ativo por padrao */
  g_cfg.prot_en        = 1U; /* Protecao Prot_curto1 em PD3/AIN4 ativa por padrao */
  g_cfg.pump_with_us   = 1U; /* Bomba acompanha ON/OFF do ultrassom por padrao */
  g_cfg.ocp_thresh     = OCP_DEFAULT_THRESH;
  g_cfg.checksum       = cfg_calc_checksum(&g_cfg);
}

static void cfg_load(void)
{
  const uint8_t *ee = (const uint8_t *)EEPROM_BASE;
  uint8_t *dst = (uint8_t *)&g_cfg;
  uint8_t i;

  for (i = 0; i < sizeof(Config_t); i++)
    dst[i] = ee[i];

  if (g_cfg.magic != CFG_MAGIC ||
      g_cfg.version != CFG_VERSION ||
      g_cfg.checksum != cfg_calc_checksum(&g_cfg) ||
      g_cfg.freq_hz < FREQ_MIN_HZ || g_cfg.freq_hz > FREQ_MAX_HZ ||
      g_cfg.power_pct > 100U || g_cfg.pump_pct > 100U ||
      g_cfg.deadtime_ticks < DEADTIME_MIN_TICKS ||
      g_cfg.deadtime_ticks > DEADTIME_MAX_TICKS)
  {
    cfg_set_defaults();
  }
}

static uint8_t cfg_save(void)
{
  volatile uint8_t *ee = (volatile uint8_t *)EEPROM_BASE;
  const uint8_t *src = (const uint8_t *)&g_cfg;
  uint16_t timeout;
  uint8_t i;

  g_cfg.magic    = CFG_MAGIC;
  g_cfg.version  = CFG_VERSION;
  g_cfg.checksum = cfg_calc_checksum(&g_cfg);

  FLASH_DUKR = 0xAE;
  FLASH_DUKR = 0x56;
  timeout = 50000U;
  while (!(FLASH_IAPSR & FLASH_IAPSR_DUL) && --timeout) {}
  if (!(FLASH_IAPSR & FLASH_IAPSR_DUL))
    return 0;

  for (i = 0; i < sizeof(Config_t); i++)
  {
    if (ee[i] != src[i])
    {
      ee[i] = src[i];
      timeout = 50000U;
      while (!(FLASH_IAPSR & FLASH_IAPSR_EOP) && --timeout) {}
    }
  }

  FLASH_IAPSR &= (uint8_t)~FLASH_IAPSR_DUL;
  return 1;
}

/* ================================= UART1 ================================== */
static void uart_init(void)
{
  /* PD5 = TX (push-pull), PD6 = RX (entrada pull-up) */
  GPIOD->DDR |= (uint8_t)(1U << 5);
  GPIOD->CR1 |= (uint8_t)(1U << 5);
  GPIOD->DDR &= (uint8_t)~(1U << 6);
  GPIOD->CR1 |= (uint8_t)(1U << 6);

  /* 115200 bps @ 16 MHz: UART_DIV = 139 = 0x008B -> BRR2=0x0B, BRR1=0x08 */
  UART1_CR1  = 0x00;
  UART1_CR3  = 0x00;
  UART1_BRR2 = 0x0B;
  UART1_BRR1 = 0x08;
  UART1_CR2  = 0x2C; /* RIEN | TEN | REN */
}

static void uart_putc(char c)
{
  while (!(UART1_SR & UART1_SR_TXE)) {}
  UART1_DR = (uint8_t)c;
}

static void uart_puts(const char *s)
{
  while (*s)
    uart_putc(*s++);
}

static void uart_put_u16(uint16_t v)
{
  char buf[6];
  uint8_t n = 0;
  if (v == 0)
  {
    uart_putc('0');
    return;
  }
  while (v > 0)
  {
    buf[n++] = (char)('0' + (v % 10U));
    v /= 10U;
  }
  while (n > 0)
    uart_putc(buf[--n]);
}

/* ========================= TIM1: Meia-Ponte Ultrassom ===================== */
/*
 * Modo Center-Aligned (CMS=01): CNT sobe 0->ARR e desce ARR->0.
 * Periodo total = 2 * ARR / 16 MHz  =>  ARR = 8.000.000 / freq_hz.
 *   PC6 (TIM1_CH1, Output_B1 / LIN): PWM1 -> HIGH quando CNT < CCR1
 *   PC7 (TIM1_CH2, Output_A1 / HIN): PWM2 -> HIGH quando CNT >= CCR2
 * Dead-time garantido entre CCR1 e CCR2: (CCR2 - CCR1) * 62.5 ns.
 */
static void tim1_stop_outputs(void)
{
  TIM1_BKR &= (uint8_t)~TIM1_BKR_MOE;
  GPIOC->ODR &= (uint8_t)~((1U << 6) | (1U << 7));
}

static void tim1_apply(uint16_t freq_hz, uint8_t power_pct)
{
  uint16_t arr;
  uint16_t half_max;
  uint16_t half;
  uint16_t ccr1;
  uint16_t ccr2;
  uint16_t dt_half;

  if (freq_hz < FREQ_MIN_HZ) freq_hz = FREQ_MIN_HZ;
  if (freq_hz > FREQ_MAX_HZ) freq_hz = FREQ_MAX_HZ;
  if (power_pct > 100U)      power_pct = 100U;

  arr = (uint16_t)(8000000UL / (uint32_t)freq_hz);
  dt_half = (uint16_t)((g_cfg.deadtime_ticks + 1U) >> 1);
  if (arr <= (uint16_t)(dt_half * 2U + 4U))
  {
    tim1_stop_outputs();
    return;
  }

  half_max = (uint16_t)((arr >> 1) - dt_half);
  half = (uint16_t)(((uint32_t)half_max * (uint32_t)power_pct) / 100UL);

  if (half == 0)
  {
    ccr1 = 0U;
    ccr2 = (uint16_t)(arr + 1U);
  }
  else
  {
    ccr1 = half;
    ccr2 = (uint16_t)(arr - half);
  }

  disableInterrupts();
  TIM1_ARRH  = (uint8_t)(arr >> 8);
  TIM1_ARRL  = (uint8_t)(arr & 0xFFU);
  TIM1_CCR1H = (uint8_t)(ccr1 >> 8);
  TIM1_CCR1L = (uint8_t)(ccr1 & 0xFFU);
  TIM1_CCR2H = (uint8_t)(ccr2 >> 8);
  TIM1_CCR2L = (uint8_t)(ccr2 & 0xFFU);
  enableInterrupts();
}

static void tim1_init(void)
{
  /* PC6 e PC7 como saida push-pull rapida (10 MHz), nivel inicial LOW */
  GPIOC->ODR &= (uint8_t)~((1U << 6) | (1U << 7));
  GPIOC->DDR |= (uint8_t)((1U << 6) | (1U << 7));
  GPIOC->CR1 |= (uint8_t)((1U << 6) | (1U << 7));
  GPIOC->CR2 |= (uint8_t)((1U << 6) | (1U << 7));

  TIM1_CR1   = 0x00;
  TIM1_BKR   = 0x00; /* MOE = 0 (saidas desligadas) */
  TIM1_OISR  = 0x00; /* Estado ocioso LOW em CH1 e CH2 */
  TIM1_PSCRH = 0x00;
  TIM1_PSCRL = 0x00; /* Prescaler = 1 -> 16 MHz */

  /* CH1 = PWM1 (OC1M=110, OC1PE=1), CH2 = PWM2 (OC2M=111, OC2PE=1) */
  TIM1_CCMR1 = 0x68;
  TIM1_CCMR2 = 0x78;
  TIM1_CCER1 = 0x11; /* CC1E=1, CC2E=1, polaridade ativa HIGH */

  tim1_apply(g_cfg.freq_hz, 0U);
  TIM1_EGR = 0x01;   /* Carrega shadow registers */
  TIM1_CR1 = 0xA1;   /* ARPE=1 | CMS=01 (center-aligned) | CEN=1 */
}

/* ===================== TIM2: PWM Hardware Bomba (PA3) ===================== */
static void tim2_set_pump_ccr(uint16_t ccr)
{
  if (ccr > PUMP_MAX_24V_CCR) ccr = PUMP_MAX_24V_CCR;
  disableInterrupts();
  TIM2_CCR3H = (uint8_t)(ccr >> 8);
  TIM2_CCR3L = (uint8_t)(ccr & 0xFFU);
  enableInterrupts();
}

static void tim2_init(void)
{
  /* PA3 (pwm_Bomba / TIM2_CH3): saida push-pull rapida, nivel inicial LOW */
  GPIOA->ODR &= (uint8_t)~(1U << 3);
  GPIOA->DDR |= (uint8_t)(1U << 3);
  GPIOA->CR1 |= (uint8_t)(1U << 3);
  GPIOA->CR2 |= (uint8_t)(1U << 3);

  /* 16 MHz / 16 = 1 MHz; ARR = 999 => 1 kHz PWM em hardware */
  TIM2_CR1   = 0x00;
  TIM2_PSCR  = 0x04;
  TIM2_ARRH  = (uint8_t)(PUMP_PWM_ARR >> 8);
  TIM2_ARRL  = (uint8_t)(PUMP_PWM_ARR & 0xFFU);
  TIM2_CCR3H = 0x00;
  TIM2_CCR3L = 0x00;
  TIM2_CCMR3 = 0x68; /* OC3M=110 (PWM1), OC3PE=1 */
  TIM2_CCER2 = 0x01; /* CC3E=1, polaridade ativa HIGH */
  TIM2_EGR   = 0x01; /* Carrega prescaler e shadow registers */
  TIM2_CR1   = 0x81; /* ARPE=1 | CEN=1 */
}

/* =========================== TIM4: Base 1 ms ============================== */
static void tim4_init(void)
{
  /* 16 MHz / 128 = 125 kHz; ARR = 124 => periodo exato de 1 ms */
  TIM4_CR1  = 0x00;
  TIM4_PSCR = 0x07;
  TIM4_ARR  = 124U;
  TIM4_CNTR = 0x00;
  TIM4_EGR  = 0x01; /* Aplica prescaler imediatamente */
  TIM4_SR   = 0x00;
  TIM4_IER  = 0x01; /* UIE */
  TIM4_CR1  = 0x01; /* CEN */
}

/* =========================== GPIO / EXTI / ADC ============================ */
static void io_init(void)
{
  /* PB4 (sel24v) e PB5 (sel12v): entradas (pull-up externo 10k em R3/R4) */
  GPIOB->DDR &= (uint8_t)~((1U << 4) | (1U << 5));
  GPIOB->CR1 &= (uint8_t)~((1U << 4) | (1U << 5));
  GPIOB->CR2 &= (uint8_t)~((1U << 4) | (1U << 5));

  /* PD2 (FeedBackFreq1): entrada com pull-up interno + EXTI borda de subida */
  GPIOD->DDR &= (uint8_t)~(1U << 2);
  GPIOD->CR1 |= (uint8_t)(1U << 2);
  GPIOD->CR2 |= (uint8_t)(1U << 2);
  EXTI_CR1 = (uint8_t)((EXTI_CR1 & 0x3FU) | 0x40U); /* PDIS = 01 (rising) */

  /* PD3 (AIN4 - Prot_curto1): entrada analogica flutuante */
  GPIOD->DDR &= (uint8_t)~(1U << 3);
  GPIOD->CR1 &= (uint8_t)~(1U << 3);
  GPIOD->CR2 &= (uint8_t)~(1U << 3);
}

static void adc_init(void)
{
  ADC1_TDRL = (uint8_t)(1U << 4); /* Desabilita Schmitt trigger em AIN4 (PD3) */
  ADC1_CR1  = 0x40;               /* fADC = fMASTER / 8 = 2 MHz */
  ADC1_CR2  = 0x08;               /* Alinhamento a direita */
  ADC1_CR3  = 0x00;
  ADC1_CSR  = 0x04;               /* Canal 4 (AIN4 / PD3) */
  ADC1_CR1 |= ADC1_CR1_ADON;      /* Liga ADC (1a escrita acorda) */
}

static uint16_t adc_read_ain4(void)
{
  uint8_t l, h;
  ADC1_CSR = 0x04;
  ADC1_CR1 |= ADC1_CR1_ADON; /* Inicia conversao */
  while (!(ADC1_CSR & ADC1_CSR_EOC)) {}
  l = ADC1_DRL;
  h = ADC1_DRH;
  ADC1_CSR &= (uint8_t)~ADC1_CSR_EOC;
  return (uint16_t)(((uint16_t)h << 8) | l);
}

/* ======================== Logica de Bomba e Jumper ======================== */
static uint8_t read_pump_jumper(void)
{
  uint8_t pb = GPIOB->IDR;
  uint8_t sel12 = ((pb & (uint8_t)(1U << 5)) == 0U) ? 1U : 0U; /* PB5 ativo LOW */
  uint8_t sel24 = ((pb & (uint8_t)(1U << 4)) == 0U) ? 1U : 0U; /* PB4 ativo LOW */

  if (sel12 && !sel24) return PUMP_MODE_12V;
  if (sel24 && !sel12) return PUMP_MODE_24V;
  return PUMP_MODE_NONE;
}

static void update_pump_pwm(void)
{
  uint16_t max_ccr;
  uint16_t ccr;
  uint8_t pump_active;

  if (g_fault & FAULT_OCP)
  {
    tim2_set_pump_ccr(0U);
    return;
  }

  pump_active = (g_cfg.pump_with_us) ? (g_us_enabled && !g_scanning) : 1U;
  if (!pump_active || g_cfg.pump_pct == 0U)
  {
    tim2_set_pump_ccr(0U);
    return;
  }

  if (g_pump_mode == PUMP_MODE_12V)
    max_ccr = PUMP_MAX_12V_CCR;
  else if (g_pump_mode == PUMP_MODE_24V)
    max_ccr = PUMP_MAX_24V_CCR;
  else
  {
    tim2_set_pump_ccr(0U);
    return;
  }

  ccr = (uint16_t)(((uint32_t)g_cfg.pump_pct * (uint32_t)max_ccr) / 100UL);
  if (ccr > max_ccr) ccr = max_ccr;
  tim2_set_pump_ccr(ccr);
}

/* ======================== Controle Ultrassom / Falhas ===================== */
static void latch_fault(uint8_t fault_bit)
{
  g_fault |= fault_bit;
  g_us_enabled = 0;
  g_scanning = 0;
  g_power_cur = 0;
  tim1_stop_outputs();
  update_pump_pwm();

  uart_puts("FAULT=0x");
  uart_put_u16(g_fault);
  uart_puts("\r\n");
}

static void us_set_state(uint8_t enable)
{
  if (enable)
  {
    if (g_fault & FAULT_OCP)
    {
      uart_puts("ERR: FAULT_OCP ativo (use CLR)\r\n");
      return;
    }
    g_scanning = 0;
    g_power_cur = 0;
    g_no_fb_cnt = 0;
    g_track_prev_adc = 0;
    g_track_dir = 1;
    g_track_tick = 0;
    g_us_enabled = 1;
    tim1_apply(g_cfg.freq_hz, 0U);
    TIM1_BKR |= TIM1_BKR_MOE;
  }
  else
  {
    g_us_enabled = 0;
    g_scanning = 0;
    g_power_cur = 0;
    tim1_stop_outputs();
  }
  update_pump_pwm();
}

static void start_resonance_scan(void)
{
  if (g_fault & FAULT_OCP)
  {
    uart_puts("ERR: FAULT_OCP ativo (use CLR)\r\n");
    return;
  }
  g_us_enabled = 0;
  g_power_cur = 0;
  g_scanning = 1U; /* Fase 1: varredura grossa (500 Hz) */
  g_scan_freq = FREQ_MIN_HZ;
  g_scan_end_freq = FREQ_MAX_HZ;
  g_scan_step_hz = SCAN_COARSE_STEP_HZ;
  g_scan_best_freq = g_cfg.freq_hz;
  g_scan_best_score = 0U;
  g_scan_best_adc = 0U;
  g_scan_next_ms = millis() + SCAN_DWELL_MS;

  tim1_apply(g_scan_freq, SCAN_POWER_PCT);
  TIM1_BKR |= TIM1_BKR_MOE;
  update_pump_pwm();
  uart_puts("SCAN iniciada...\r\n");
}

/* =========================== Parser de Comandos =========================== */
static uint8_t str_eq(const char *a, const char *b)
{
  while (*a && *b)
  {
    char ca = *a++;
    char cb = *b++;
    if (ca >= 'a' && ca <= 'z') ca = (char)(ca - 32);
    if (ca != cb) return 0;
  }
  return (*a == '\0' && *b == '\0') ? 1U : 0U;
}

static uint8_t str_starts_with(const char *s, const char *prefix)
{
  while (*prefix)
  {
    char cs = *s++;
    char cp = *prefix++;
    if (cs >= 'a' && cs <= 'z') cs = (char)(cs - 32);
    if (cs != cp) return 0;
  }
  return 1U;
}

static uint16_t parse_u16(const char *s)
{
  uint32_t val = 0;
  while (*s == ' ') s++;
  while (*s >= '0' && *s <= '9')
  {
    val = val * 10UL + (uint32_t)(*s - '0');
    if (val > 65535UL) val = 65535UL;
    s++;
  }
  return (uint16_t)val;
}

static void print_status(void)
{
  uart_puts("US=");
  uart_puts(g_us_enabled ? "ON" : (g_scanning ? "SCAN" : "OFF"));
  uart_puts(" PWR=");
  uart_put_u16(g_cfg.power_pct);
  uart_puts("% CUR=");
  uart_put_u16(g_power_cur);
  uart_puts("% FREQ=");
  uart_put_u16(g_cfg.freq_hz);
  uart_puts("Hz FB=");
  uart_put_u16(g_fb_freq_hz);
  uart_puts("Hz AUTO=");
  uart_put_u16(g_cfg.auto_track);
  uart_puts(" DEAD=");
  uart_put_u16(g_cfg.deadtime_ticks);
  uart_puts(" BOMB=");
  uart_put_u16(g_cfg.pump_pct);
  uart_puts("%(");
  if (g_pump_mode == PUMP_MODE_12V) uart_puts("12V");
  else if (g_pump_mode == PUMP_MODE_24V) uart_puts("24V");
  else uart_puts("NONE");
  uart_puts(") ADC=");
  uart_put_u16(g_adc_ocp);
  uart_puts(" PROT=");
  uart_put_u16(g_cfg.prot_en);
  uart_puts(" FLT=");
  uart_put_u16(g_fault);
  uart_puts("\r\n");
}

static void handle_command(const char *cmd)
{
  if (*cmd == '\0') return;

  if (str_eq(cmd, "ON"))
  {
    us_set_state(1U);
    uart_puts("OK ON\r\n");
  }
  else if (str_eq(cmd, "OFF"))
  {
    us_set_state(0U);
    uart_puts("OK OFF\r\n");
  }
  else if (str_starts_with(cmd, "PWR "))
  {
    uint16_t v = parse_u16(cmd + 4);
    if (v > 100U) v = 100U;
    g_cfg.power_pct = (uint8_t)v;
    uart_puts("OK PWR=");
    uart_put_u16(g_cfg.power_pct);
    uart_puts("\r\n");
  }
  else if (str_starts_with(cmd, "FREQ "))
  {
    uint16_t v = parse_u16(cmd + 5);
    if (v < FREQ_MIN_HZ) v = FREQ_MIN_HZ;
    if (v > FREQ_MAX_HZ) v = FREQ_MAX_HZ;
    g_cfg.freq_hz = v;
    if (g_us_enabled) tim1_apply(g_cfg.freq_hz, g_power_cur);
    uart_puts("OK FREQ=");
    uart_put_u16(g_cfg.freq_hz);
    uart_puts("\r\n");
  }
  else if (str_eq(cmd, "SCAN"))
  {
    start_resonance_scan();
  }
  else if (str_starts_with(cmd, "AUTO "))
  {
    g_cfg.auto_track = (parse_u16(cmd + 5) != 0U) ? 1U : 0U;
    uart_puts("OK AUTO=");
    uart_put_u16(g_cfg.auto_track);
    uart_puts("\r\n");
  }
  else if (str_starts_with(cmd, "BOMB "))
  {
    uint16_t v = parse_u16(cmd + 5);
    if (v > 100U) v = 100U;
    g_cfg.pump_pct = (uint8_t)v;
    update_pump_pwm();
    uart_puts("OK BOMB=");
    uart_put_u16(g_cfg.pump_pct);
    uart_puts("\r\n");
  }
  else if (str_starts_with(cmd, "BMUS "))
  {
    g_cfg.pump_with_us = (parse_u16(cmd + 5) != 0U) ? 1U : 0U;
    update_pump_pwm();
    uart_puts("OK BMUS=");
    uart_put_u16(g_cfg.pump_with_us);
    uart_puts("\r\n");
  }
  else if (str_starts_with(cmd, "DEAD "))
  {
    uint16_t v = parse_u16(cmd + 5);
    if (v < DEADTIME_MIN_TICKS) v = DEADTIME_MIN_TICKS;
    if (v > DEADTIME_MAX_TICKS) v = DEADTIME_MAX_TICKS;
    g_cfg.deadtime_ticks = (uint8_t)v;
    if (g_us_enabled) tim1_apply(g_cfg.freq_hz, g_power_cur);
    uart_puts("OK DEAD=");
    uart_put_u16(g_cfg.deadtime_ticks);
    uart_puts("\r\n");
  }
  else if (str_starts_with(cmd, "PROT "))
  {
    g_cfg.prot_en = (parse_u16(cmd + 5) != 0U) ? 1U : 0U;
    g_ocp_cnt = 0;
    uart_puts("OK PROT=");
    uart_put_u16(g_cfg.prot_en);
    uart_puts("\r\n");
  }
  else if (str_starts_with(cmd, "OCP "))
  {
    uint16_t v = parse_u16(cmd + 4);
    if (v < 50U) v = 50U;
    if (v > 1000U) v = 1000U;
    g_cfg.ocp_thresh = v;
    uart_puts("OK OCP=");
    uart_put_u16(g_cfg.ocp_thresh);
    uart_puts("\r\n");
  }
  else if (str_eq(cmd, "SAVE"))
  {
    uart_puts(cfg_save() ? "OK SAVE\r\n" : "ERR SAVE\r\n");
  }
  else if (str_eq(cmd, "CLR"))
  {
    g_fault = FAULT_NONE;
    g_ocp_cnt = 0;
    g_no_fb_cnt = 0;
    uart_puts("OK CLR\r\n");
  }
  else if (str_eq(cmd, "STAT"))
  {
    print_status();
  }
  else if (str_eq(cmd, "HELP"))
  {
    uart_puts("CMD: ON OFF PWR FREQ SCAN AUTO BOMB BMUS DEAD PROT OCP STAT SAVE CLR\r\n");
  }
  else
  {
    uart_puts("ERR CMD\r\n");
  }
}

static void uart_poll_rx(void)
{
  while (g_rx_head != g_rx_tail)
  {
    char ch = (char)g_rx_buf[g_rx_tail];
    g_rx_tail = (uint8_t)((g_rx_tail + 1U) & (RX_BUF_SIZE - 1U));

    if (ch == '\r' || ch == '\n')
    {
      if (g_cmd_len > 0U)
      {
        g_cmd_line[g_cmd_len] = '\0';
        handle_command(g_cmd_line);
        g_cmd_len = 0;
      }
    }
    else if (g_cmd_len < (uint8_t)(sizeof(g_cmd_line) - 1U))
    {
      g_cmd_line[g_cmd_len++] = ch;
    }
  }
}

/* ================================== MAIN ================================== */
void main(void)
{
  uint32_t last_1ms = 0;
  uint32_t last_2ms = 0;
  uint32_t last_10ms = 0;

  /* 1. Clock interno HSI 16 MHz sem divisor */
  CLK_CKDIVR = 0x00;

  /* 2. Forca todas as saidas de potencia em LOW imediatamente (PA3, PC6, PC7) */
  GPIOA->ODR &= (uint8_t)~(1U << 3);
  GPIOA->DDR |= (uint8_t)(1U << 3);
  GPIOC->ODR &= (uint8_t)~((1U << 6) | (1U << 7));
  GPIOC->DDR |= (uint8_t)((1U << 6) | (1U << 7));

  /* 3. Garante AFR0=1 para PC6=TIM1_CH1 e PC7=TIM1_CH2 */
  ensure_afr0_enabled();

  /* 4. Carrega configuracao da EEPROM */
  cfg_load();

  /* 5. Inicializa perifericos */
  io_init();
  adc_init();
  uart_init();
  tim1_init();
  tim2_init();
  tim4_init();
  g_pump_mode = read_pump_jumper();
  update_pump_pwm();

  enableInterrupts();
  iwdg_init();

  uart_puts("\r\nCaneta Ultrassonica STM8S003 v1.1\r\n");
  print_status();

  /* 6. Afericao automatica de ressonancia a cada energizacao (boot scan) */
  start_resonance_scan();

  while (1)
  {
    uint32_t now = millis();
    iwdg_feed();
    uart_poll_rx();

    /* Tarefa 1 ms: protecao de sobrecorrente + media de corrente (PD3/AIN4) */
    if ((now - last_1ms) >= 1UL)
    {
      last_1ms = now;
      g_adc_ocp = adc_read_ain4();
      g_adc_acc += g_adc_ocp;
      g_adc_samples++;
      if (g_cfg.prot_en && (g_us_enabled || g_scanning))
      {
        if (g_adc_ocp >= g_cfg.ocp_thresh)
        {
          g_ocp_cnt++;
          if (g_ocp_cnt >= OCP_TRIP_COUNT)
            latch_fault(FAULT_OCP);
        }
        else
        {
          g_ocp_cnt = 0;
        }
      }
      else
      {
        g_ocp_cnt = 0;
      }
    }

    /* Tarefa 2 ms: soft-start progressivo de potencia */
    if ((now - last_2ms) >= 2UL)
    {
      last_2ms = now;
      if (g_us_enabled && !g_scanning)
      {
        if (g_power_cur < g_cfg.power_pct)
        {
          g_power_cur += 2U;
          if (g_power_cur > g_cfg.power_pct) g_power_cur = g_cfg.power_pct;
          tim1_apply(g_cfg.freq_hz, g_power_cur);
        }
        else if (g_power_cur > g_cfg.power_pct)
        {
          g_power_cur = g_cfg.power_pct;
          tim1_apply(g_cfg.freq_hz, g_power_cur);
        }
      }
    }

    /* Tarefa 10 ms: leitura de FeedBackFreq1, jumper J1, SCAN e AUTO-tracking */
    if ((now - last_10ms) >= 10UL)
    {
      uint16_t pulses;
      uint8_t jmode;

      last_10ms = now;

      disableInterrupts();
      pulses = g_fb_pulses;
      g_fb_pulses = 0;
      enableInterrupts();
      g_fb_freq_hz = (uint16_t)(pulses * 100U);

      if (g_adc_samples > 0U)
      {
        g_adc_avg = (uint16_t)(g_adc_acc / (uint32_t)g_adc_samples);
        g_adc_acc = 0UL;
        g_adc_samples = 0U;
      }

      /* Atualiza modo 12V/24V da bomba */
      jmode = read_pump_jumper();
      if (jmode != g_pump_mode)
      {
        g_pump_mode = jmode;
        if (g_pump_mode == PUMP_MODE_NONE)
          g_fault |= FAULT_JUMPER_INV;
        else
          g_fault &= (uint8_t)~FAULT_JUMPER_INV;
        update_pump_pwm();
      }

      /* Varredura de ressonancia em 2 estagios (grossa 500 Hz + fina 100 Hz) */
      if (g_scanning && (int32_t)(now - g_scan_next_ms) >= 0L)
      {
        uint16_t score = 0U;
        if (g_fb_freq_hz >= FREQ_MIN_HZ && g_fb_freq_hz <= FREQ_MAX_HZ)
        {
          uint16_t err = (g_fb_freq_hz > g_scan_freq)
                           ? (uint16_t)(g_fb_freq_hz - g_scan_freq)
                           : (uint16_t)(g_scan_freq - g_fb_freq_hz);
          if (err <= 1500U)
            score = (uint16_t)(2000U - err + (g_adc_avg << 2));
        }
        else if (g_adc_avg > 10U)
        {
          score = g_adc_avg;
        }

        if (score > g_scan_best_score)
        {
          g_scan_best_score = score;
          g_scan_best_freq = g_scan_freq;
          g_scan_best_adc = g_adc_avg;
        }

        if (g_scan_freq >= g_scan_end_freq)
        {
          if (g_scanning == 1U && g_scan_best_score > 0U)
          {
            /* Fase 2: refina +-500 Hz em passos de 100 Hz ao redor do pico */
            uint16_t f_start = (g_scan_best_freq > (uint16_t)(FREQ_MIN_HZ + SCAN_FINE_SPAN_HZ))
                                 ? (uint16_t)(g_scan_best_freq - SCAN_FINE_SPAN_HZ)
                                 : FREQ_MIN_HZ;
            uint16_t f_end   = (g_scan_best_freq + SCAN_FINE_SPAN_HZ < FREQ_MAX_HZ)
                                 ? (uint16_t)(g_scan_best_freq + SCAN_FINE_SPAN_HZ)
                                 : FREQ_MAX_HZ;
            g_scanning = 2U;
            g_scan_freq = f_start;
            g_scan_end_freq = f_end;
            g_scan_step_hz = SCAN_FINE_STEP_HZ;
            g_scan_best_score = 0U;
            g_scan_best_adc = 0U;
            tim1_apply(g_scan_freq, SCAN_POWER_PCT);
            g_scan_next_ms = now + SCAN_DWELL_MS;
          }
          else
          {
            g_scanning = 0U;
            tim1_stop_outputs();
            if (g_scan_best_score > 0U)
            {
              g_cfg.freq_hz = g_scan_best_freq;
              uart_puts("SCAN OK FREQ=");
              uart_put_u16(g_cfg.freq_hz);
              uart_puts("Hz ADC=");
              uart_put_u16(g_scan_best_adc);
              uart_puts("\r\n");
            }
            else
            {
              uart_puts("SCAN SEM FEEDBACK (mantido ");
              uart_put_u16(g_cfg.freq_hz);
              uart_puts("Hz)\r\n");
            }
          }
        }
        else
        {
          g_scan_freq = (uint16_t)(g_scan_freq + g_scan_step_hz);
          if (g_scan_freq > g_scan_end_freq) g_scan_freq = g_scan_end_freq;
          tim1_apply(g_scan_freq, SCAN_POWER_PCT);
          g_scan_next_ms = now + SCAN_DWELL_MS;
        }
      }

      /*
       * Rastreamento automatico em malha fechada (AUTO=1):
       * 1) Sincroniza com a frequencia medida em PD2 (FeedBackFreq1).
       * 2) Quando sincronizado e apos soft-start, executa busca de pico
       *    (Perturb & Observe) pela corrente em PD3 (AIN4) para manter a
       *    pastilha sempre no ponto de maxima ressonancia/corrente segura.
       */
      if (g_us_enabled && !g_scanning && g_cfg.auto_track)
      {
        uint8_t fb_valid = (g_fb_freq_hz >= FREQ_MIN_HZ && g_fb_freq_hz <= FREQ_MAX_HZ) ? 1U : 0U;

        if (!fb_valid)
        {
          g_no_fb_cnt++;
          /* Se nao ha feedback nem corrente relevante por 500 ms, trava falha */
          if (g_no_fb_cnt >= 50U && g_adc_avg < 15U)
            latch_fault(FAULT_NO_FEEDBACK);
        }
        else
        {
          g_no_fb_cnt = 0;
        }

        if (g_us_enabled && g_power_cur == g_cfg.power_pct)
        {
          g_track_tick++;
          if (g_track_tick >= TRACK_PERIOD_10MS)
          {
            uint16_t ocp_ceil = (uint16_t)(((uint32_t)g_cfg.ocp_thresh * 85UL) / 100UL);
            g_track_tick = 0;

            if (fb_valid && (g_fb_freq_hz > (uint16_t)(g_cfg.freq_hz + 300U) ||
                             g_fb_freq_hz + 300U < g_cfg.freq_hz))
            {
              /* Puxa rapidamente para perto da frequencia colhida em PD2 */
              if (g_fb_freq_hz > g_cfg.freq_hz && g_cfg.freq_hz < FREQ_MAX_HZ)
                g_cfg.freq_hz += TRACK_STEP_HZ;
              else if (g_fb_freq_hz < g_cfg.freq_hz && g_cfg.freq_hz > FREQ_MIN_HZ)
                g_cfg.freq_hz -= TRACK_STEP_HZ;
              g_track_prev_adc = g_adc_avg;
              tim1_apply(g_cfg.freq_hz, g_power_cur);
            }
            else if (g_adc_avg < ocp_ceil)
            {
              /* Busca de maxima corrente (Perturb & Observe) ao redor da ressonancia */
              if (g_adc_avg + TRACK_ADC_HYST < g_track_prev_adc)
                g_track_dir = (int8_t)(-g_track_dir);

              if (g_track_dir > 0)
              {
                if ((uint16_t)(g_cfg.freq_hz + TRACK_STEP_HZ) <= FREQ_MAX_HZ)
                  g_cfg.freq_hz += TRACK_STEP_HZ;
                else
                  g_track_dir = -1;
              }
              else
              {
                if (g_cfg.freq_hz >= (uint16_t)(FREQ_MIN_HZ + TRACK_STEP_HZ))
                  g_cfg.freq_hz -= TRACK_STEP_HZ;
                else
                  g_track_dir = 1;
              }

              g_track_prev_adc = g_adc_avg;
              tim1_apply(g_cfg.freq_hz, g_power_cur);
            }
          }
        }
      }
    }
  }
}
