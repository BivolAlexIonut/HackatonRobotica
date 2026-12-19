#include "fsl_device_registers.h"
#include "fsl_debug_console.h"
#include "board.h"
#include "app.h"
#include "peripherals.h"
#include "pin_mux.h"
#include "fsl_common.h"
#include "fsl_gpio.h"
#include "fsl_port.h"
#include "hbridge.h"
#include "Config.h"
#include "lf_control.h"
#include <stdint.h>
#include <stdbool.h>

/* ==========================================================
   TIMP — SysTick la 1 ms
   ========================================================== */

static volatile uint32_t s_msTicks = 0U;

void SysTick_Handler(void)
{
    s_msTicks++;
}

static inline uint32_t millis(void)
{
    return s_msTicks;
}

static void wait_ms(uint32_t ms)
{
    uint32_t start = millis();
    while ((millis() - start) < ms)
    {
        __WFI();
    }
}

/* ==========================================================
   LED ROȘU (stare) și BUTON SW2 (start/stop)
   LED verde (P0_27) și albastru (P1_2) sunt folosiți de motor / senzori.
   ========================================================== */

static void ui_init(void)
{
    /* LED roșu P0_10: GPIO, ieșire, stins (LED-ul e activ pe 0) */
    PORT_SetPinMux(PORT0, BOARD_LED_RED_GPIO_PIN, kPORT_MuxAlt0);
    gpio_pin_config_t ledCfg = {kGPIO_DigitalOutput, LOGIC_LED_OFF};
    GPIO_PinInit(BOARD_LED_RED_GPIO, BOARD_LED_RED_GPIO_PIN, &ledCfg);

#if START_WITH_BUTTON
    /* SW2 P0_23: GPIO, intrare cu pull-up, activ pe 0 */
    PORT0->PCR[BOARD_SW2_GPIO_PIN] = PORT_PCR_MUX(0U) | PORT_PCR_IBE(1U) | PORT_PCR_PE(1U) | PORT_PCR_PS(1U);
    gpio_pin_config_t swCfg = {kGPIO_DigitalInput, 0U};
    GPIO_PinInit(BOARD_SW2_GPIO, BOARD_SW2_GPIO_PIN, &swCfg);
#endif
}

static inline void led_set(bool on)
{
    GPIO_PinWrite(BOARD_LED_RED_GPIO, BOARD_LED_RED_GPIO_PIN, (uint8_t)(on ? LOGIC_LED_ON : LOGIC_LED_OFF));
}

#if START_WITH_BUTTON
static inline bool button_down(void)
{
    return GPIO_PinRead(BOARD_SW2_GPIO, BOARD_SW2_GPIO_PIN) == 0U;
}

/* Detectează o apăsare (front descendent stabil, cu debounce de 20 ms). Nu blochează. */
static bool button_pressed(void)
{
    static bool     stable   = false;
    static bool     lastRaw  = false;
    static uint32_t changeMs = 0U;

    bool     raw = button_down();
    uint32_t now = millis();

    if (raw != lastRaw)
    {
        lastRaw  = raw;
        changeMs = now;
    }
    if ((raw != stable) && ((now - changeMs) >= 20U))
    {
        stable = raw;
        return stable;   /* true doar la apăsare, nu la eliberare */
    }
    return false;
}
#endif

/* ==========================================================
   SENZORI S10…S17
   ========================================================== */

static inline uint8_t raw_S10(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S10_GPIO, BOARD_INITPINS_S10_GPIO_PIN); }
static inline uint8_t raw_S11(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S11_GPIO, BOARD_INITPINS_S11_GPIO_PIN); }
static inline uint8_t raw_S12(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S12_GPIO, BOARD_INITPINS_S12_GPIO_PIN); }
static inline uint8_t raw_S13(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S13_GPIO, BOARD_INITPINS_S13_GPIO_PIN); }
static inline uint8_t raw_S14(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S14_GPIO, BOARD_INITPINS_S14_GPIO_PIN); }
static inline uint8_t raw_S15(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S15_GPIO, BOARD_INITPINS_S15_GPIO_PIN); }
static inline uint8_t raw_S16(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S16_GPIO, BOARD_INITPINS_S16_GPIO_PIN); }
static inline uint8_t raw_S17(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S17_GPIO, BOARD_INITPINS_S17_GPIO_PIN); }

#if SENSOR_PULLUP
static inline void pullup(PORT_Type *port, uint32_t pin)
{
    port->PCR[pin] |= PORT_PCR_PE(1U) | PORT_PCR_PS(1U);
}

static void sensors_pullup_init(void)
{
    pullup(BOARD_INITPINS_S10_PORT, BOARD_INITPINS_S10_PIN);
    pullup(BOARD_INITPINS_S11_PORT, BOARD_INITPINS_S11_PIN);
    pullup(BOARD_INITPINS_S12_PORT, BOARD_INITPINS_S12_PIN);
    pullup(BOARD_INITPINS_S13_PORT, BOARD_INITPINS_S13_PIN);
    pullup(BOARD_INITPINS_S14_PORT, BOARD_INITPINS_S14_PIN);
    pullup(BOARD_INITPINS_S15_PORT, BOARD_INITPINS_S15_PIN);
    pullup(BOARD_INITPINS_S16_PORT, BOARD_INITPINS_S16_PIN);
    pullup(BOARD_INITPINS_S17_PORT, BOARD_INITPINS_S17_PIN);
}
#endif

/* Octet brut: bit0 = S10 … bit7 = S17 (0bS17_S16_..._S10) */
static inline uint8_t read_sensors(void)
{
    return (uint8_t)(raw_S10()
                   | (raw_S11() << 1)
                   | (raw_S12() << 2)
                   | (raw_S13() << 3)
                   | (raw_S14() << 4)
                   | (raw_S15() << 5)
                   | (raw_S16() << 6)
                   | (raw_S17() << 7));
}

static uint8_t s_invertMask = 0x00U;   /* 0xFF dacă senzorii sunt active LOW */

/* Octet normalizat: bit = 1 înseamnă linie, bit0 = senzorul din stânga */
static inline uint8_t read_line(void)
{
    uint8_t v = (uint8_t)(read_sensors() ^ s_invertMask);
#if SENSORS_REVERSED
    v = (uint8_t)(__RBIT((uint32_t)v) >> 24);
#endif
    return v;
}

/* Polaritate: acumulează eșantioane cât timp robotul stă (majoritatea senzorilor văd fundalul). */
static uint32_t s_calOnes    = 0U;
static uint32_t s_calSamples = 0U;

static inline void calib_sample(void)
{
    s_calOnes += (uint32_t)__builtin_popcount(read_sensors());
    s_calSamples++;
}

static void calib_apply(void)
{
#if SENSOR_POLARITY == 1
    s_invertMask = 0x00U;
#elif SENSOR_POLARITY == 2
    s_invertMask = 0xFFU;
#else
    if (s_calSamples > 0U)
    {
        s_invertMask = (s_calOnes * 2U > s_calSamples * 8U) ? 0xFFU : 0x00U;
    }
#endif
    s_calOnes    = 0U;
    s_calSamples = 0U;
}

/* ==========================================================
   MOTOARE
   ========================================================== */

static int16_t s_last1 = 0x7FFF;
static int16_t s_last2 = 0x7FFF;

static inline void motors_invalidate(void)   /* forțează rescrierea la următorul apel */
{
    s_last1 = 0x7FFF;
    s_last2 = 0x7FFF;
}

static void motors_raw(int16_t speed1, int16_t speed2)
{

    if ((speed1 != s_last1) || (speed2 != s_last2))   /* scrie în registre doar la schimbare */
    {
        s_last1 = speed1;
        s_last2 = speed2;
        HbridgeSpeed(&g_hbridge, speed1, speed2);
    }
}

static void motors_set(int16_t left, int16_t right)
{
    left  = lf_deadband(left);
    right = lf_deadband(right);

#if MOTOR_LEFT_INVERT
    left = (int16_t)-left;
#endif
#if MOTOR_RIGHT_INVERT
    right = (int16_t)-right;
#endif

#if MOTORS_SWAPPED
    motors_raw(left, right);
#else
    motors_raw(right, left);   /* speed1 = dreapta, speed2 = stânga */
#endif
}

/* ==========================================================
   DEBUG
   ========================================================== */

#if DEBUG_LF
static void print_bits(uint8_t v)
{
    char buf[9];
    for (uint32_t i = 0U; i < 8U; i++)
    {
        buf[i] = (v & (0x80U >> i)) ? '1' : '0';
    }
    buf[8] = '\0';
    PRINTF("%s", buf);
}
#endif

/* ==========================================================
   AȘTEPTARE START (calibrează polaritatea între timp)
   ========================================================== */

static void wait_for_start(void)
{
    motors_set(0, 0);

#if START_WITH_BUTTON
    /* LED clipește lent: aștept apăsarea pe SW2 */
    uint32_t t0 = millis();
    while (!button_pressed())
    {
        led_set(((millis() - t0) % 1000U) < 100U);
        wait_ms(10U);
    }
#endif

    /* pauza de start: LED aprins, robotul trebuie să stea pe linie */
    led_set(true);
    s_calOnes    = 0U;
    s_calSamples = 0U;
    uint32_t start = millis();
    while ((millis() - start) < START_DELAY_MS)
    {
        calib_sample();
        wait_ms(10U);
#if START_WITH_BUTTON
        (void)button_pressed();   /* consumă eventuala eliberare a butonului */
#endif
    }
    calib_apply();
    led_set(false);

#if DEBUG_LF
    PRINTF("Start (senzori %s)\r\n", s_invertMask ? "active LOW" : "active HIGH");
#endif
}

/* ==========================================================
   MAIN
   ========================================================== */

int main(void)
{
    BOARD_InitHardware();
    BOARD_InitBootPins();
    BOARD_InitBootPeripherals();

    (void)SysTick_Config(SystemCoreClock / 1000U);

    HbridgeInit(&g_hbridge,
                CTIMER0_PERIPHERAL,
                CTIMER0_PWM_PERIOD_CH,
                CTIMER0_PWM_1_CHANNEL,
                CTIMER0_PWM_2_CHANNEL,
                GPIO0, 24U,
                GPIO0, 27U);

    motors_set(0, 0);   /* motoare oprite până la start */

#if SENSOR_PULLUP
    sensors_pullup_init();
#endif
    ui_init();

#if DEBUG_LF
    PRINTF("Line Follower: pune robotul pe linie%s\r\n", START_WITH_BUTTON ? " si apasa SW2" : "");
    uint32_t lastPrint = millis();
#endif

    wait_for_start();

    lf_state_t  state;
    lf_filter_t filt = {0U, 0U};
    lf_init(&state);

    uint32_t nextTick = millis();

    while (1)
    {
        /* așteaptă următorul ciclu de control (CPU în sleep între cicluri) */
        while ((int32_t)(millis() - nextTick) < 0)
        {
            __WFI();
        }
        nextTick += CONTROL_PERIOD_MS;

        /* dacă bucla a rămas în urmă (ex. debug), nu recupera în rafală */
        uint32_t now = millis();
        if ((int32_t)(now - nextTick) > (int32_t)CONTROL_PERIOD_MS)
        {
            nextTick = now + CONTROL_PERIOD_MS;
        }

#if START_WITH_BUTTON
        if (button_pressed())   /* SW2 în timpul cursei = stop, apoi așteaptă alt start */
        {
            HbridgeBrake(&g_hbridge);
            motors_invalidate();
            wait_ms(300U);
            wait_for_start();
            lf_init(&state);
            filt.a   = 0U;
            filt.b   = 0U;
            nextTick = millis();
            continue;
        }
#endif

        uint8_t  line = lf_filter(&filt, read_line());
        lf_out_t out  = lf_step(&state, line, now);
        motors_set(out.left, out.right);

        led_set(state.lost != 0U);   /* LED aprins = linia pierdută */

#if DEBUG_LF
        if ((now - lastPrint) >= DEBUG_PERIOD_MS)
        {
            lastPrint = now;
            PRINTF("S=");
            print_bits(line);
            PRINTF(" err=%d L=%d R=%d\r\n", state.lastErr, out.left, out.right);
        }
#endif
    }
}
