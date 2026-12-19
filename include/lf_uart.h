#ifndef LF_UART_H
#define LF_UART_H

/* ==========================================================
   PORT SERIAL PRIN MCU-LINK (J17)
   LPUART4 pe P1_8 (RX) / P1_9 (TX) -> portul serial virtual al MCU-LINK
   (pe Linux apare ca /dev/ttyACM0). Merge și fără debugger conectat.
   ========================================================== */

#include <stdint.h>
#include <stddef.h>
#include "fsl_clock.h"
#include "fsl_lpuart.h"
#include "fsl_port.h"

#define LF_UART         LPUART4
#define LF_UART_CLK_HZ  12000000U   /* FRO 12 MHz */

static inline void lf_uart_init(uint32_t baud)
{
    CLOCK_SetClkDiv(kCLOCK_DivFlexcom4Clk, 1U);
    CLOCK_AttachClk(kFRO12M_to_FLEXCOMM4);
    CLOCK_EnableClock(kCLOCK_Port1);

    /* P1_8 = FC4_P0 (RX, cu pull-up), P1_9 = FC4_P1 (TX) */
    PORT1->PCR[8] = PORT_PCR_MUX(2U) | PORT_PCR_IBE(1U) | PORT_PCR_PE(1U) | PORT_PCR_PS(1U);
    PORT1->PCR[9] = PORT_PCR_MUX(2U) | PORT_PCR_IBE(1U);

    lpuart_config_t cfg;
    LPUART_GetDefaultConfig(&cfg);
    cfg.baudRate_Bps = baud;
    cfg.enableTx     = true;
    cfg.enableRx     = true;
    (void)LPUART_Init(LF_UART, &cfg, LF_UART_CLK_HZ);
}

static inline void lf_uart_write(const char *s, size_t len)
{
    (void)LPUART_WriteBlocking(LF_UART, (const uint8_t *)s, len);
}

/* Returnează caracterul primit sau -1 dacă nu a venit nimic. Nu blochează. */
static inline int32_t lf_uart_getc(void)
{
    uint32_t flags = LPUART_GetStatusFlags(LF_UART);

    if ((flags & (uint32_t)kLPUART_RxOverrunFlag) != 0U)
    {
        (void)LPUART_ClearStatusFlags(LF_UART, (uint32_t)kLPUART_RxOverrunFlag);
    }
    if ((flags & (uint32_t)kLPUART_RxDataRegFullFlag) != 0U)
    {
        return (int32_t)LPUART_ReadByte(LF_UART);
    }
    return -1;
}

/* ---------- Buffer de text (fără printf) ---------- */

typedef struct
{
    char   buf[2048];
    size_t len;
} lf_text_t;

static inline void lf_text_clear(lf_text_t *t)
{
    t->len = 0U;
}

static inline void lf_text_char(lf_text_t *t, char c)
{
    if (t->len < sizeof(t->buf))
    {
        t->buf[t->len++] = c;
    }
}

static inline void lf_text_str(lf_text_t *t, const char *s)
{
    while (*s != '\0')
    {
        lf_text_char(t, *s++);
    }
}

/* Număr întreg aliniat la dreapta pe `width` caractere (cu semn dacă e negativ). */
static inline void lf_text_int(lf_text_t *t, int32_t v, uint32_t width)
{
    char     tmp[12];
    uint32_t n   = 0U;
    uint32_t mag = (v < 0) ? (uint32_t)(-(v + 1)) + 1U : (uint32_t)v;

    do
    {
        tmp[n++] = (char)('0' + (mag % 10U));
        mag /= 10U;
    } while (mag != 0U);

    if (v < 0)
    {
        tmp[n++] = '-';
    }
    while (width > n)
    {
        lf_text_char(t, ' ');
        width--;
    }
    while (n > 0U)
    {
        lf_text_char(t, tmp[--n]);
    }
}

/* Număr cu semn explicit (+12 / -12 / 0), aliniat la dreapta. */
static inline void lf_text_sint(lf_text_t *t, int32_t v, uint32_t width)
{
    if (v > 0)
    {
        if (width > 0U)
        {
            width--;
        }
        uint32_t digits = 1U;
        for (int32_t x = v; x >= 10; x /= 10)
        {
            digits++;
        }
        while (width > digits)
        {
            lf_text_char(t, ' ');
            width--;
        }
        lf_text_char(t, '+');
        lf_text_int(t, v, 0U);
    }
    else
    {
        lf_text_int(t, v, width);
    }
}

/* Sfârșit de rând pe ecranul de monitor: șterge restul rândului. */
static inline void lf_text_eol(lf_text_t *t)
{
    lf_text_str(t, "\x1b[K\r\n");
}

static inline void lf_text_send(const lf_text_t *t)
{
    lf_uart_write(t->buf, t->len);
}

#endif /* LF_UART_H */
