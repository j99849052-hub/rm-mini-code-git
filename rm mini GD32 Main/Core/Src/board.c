#include "board.h"
#include "gd32f4xx.h"

volatile uint32_t uwTick;
volatile uint32_t motorTxErrors;

void SysTick_Handler(void)
{
    ++uwTick;
}

static void IbusInit(void)
{
    rcu_periph_clock_enable(RCU_USART2);
    gpio_af_set(GPIOB, GPIO_AF_7, GPIO_PIN_11);
    gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_11);

    usart_deinit(USART2);
    usart_baudrate_set(USART2, 115200U);
    usart_word_length_set(USART2, USART_WL_8BIT);
    usart_stop_bit_set(USART2, USART_STB_1BIT);
    usart_parity_config(USART2, USART_PM_NONE);
    usart_receive_config(USART2, USART_RECEIVE_ENABLE);

    usart_interrupt_enable(USART2, USART_INT_RBNE);
    usart_interrupt_enable(USART2, USART_INT_IDLE);
    NVIC_EnableIRQ(USART2_IRQn);
    usart_enable(USART2);
}

void USART2_IRQHandler(void)
{
    static uint8_t ibusRxBuffer[IBUS_FRAME_SIZE];
    static uint32_t size = 0U;

    // Read status before data to clear IDLE and receive errors.
    uint32_t status = USART_STAT0(USART2);
    uint8_t data = (uint8_t)USART_DATA(USART2);

    if ((status & (USART_STAT0_ORERR | USART_STAT0_FERR |
                   USART_STAT0_NERR | USART_STAT0_PERR)) != 0U)
    {
        // Reject this burst until the next idle gap.
        size = ((status & USART_STAT0_IDLEF) != 0U) ? 0U : IBUS_FRAME_SIZE + 1U;
        return;
    }

    if ((status & USART_STAT0_IDLEF) != 0U)
    {
        IbusProcessFrame(ibusRxBuffer, size, uwTick);
        size = 0U;
    }

    if ((status & USART_STAT0_RBNE) != 0U)
    {
        if (size < IBUS_FRAME_SIZE)
        {
            ibusRxBuffer[size] = data;
            size++;
        }
        else
        {
            size = IBUS_FRAME_SIZE + 1U;
        }
    }
}


typedef struct
{
    uint32_t timer;
    uint32_t port;
    uint32_t pins;
    uint32_t af;
} EncoderPins;

// A goes to CH0, B to CH1. Avoid PA0 (KEY) and PA9 (not on the long header).
static const EncoderPins encoders[WHEEL_COUNT] =
{
    {TIMER3, GPIOB, GPIO_PIN_6 | GPIO_PIN_7,  GPIO_AF_2},
    {TIMER2, GPIOA, GPIO_PIN_6 | GPIO_PIN_7,  GPIO_AF_2},
    {TIMER7, GPIOC, GPIO_PIN_6 | GPIO_PIN_7,  GPIO_AF_3},
    {TIMER0, GPIOE, GPIO_PIN_9 | GPIO_PIN_11, GPIO_AF_1}
};

static void EncodersInit(void)
{
    rcu_periph_clock_enable(RCU_TIMER3);
    rcu_periph_clock_enable(RCU_TIMER2);
    rcu_periph_clock_enable(RCU_TIMER7);
    rcu_periph_clock_enable(RCU_TIMER0);

    timer_parameter_struct base;
    timer_struct_para_init(&base);
    base.period = 65535U;

    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
    {
        const EncoderPins *e = &encoders[i];
        gpio_af_set(e->port, e->af, e->pins);
        gpio_mode_set(e->port, GPIO_MODE_AF, GPIO_PUPD_NONE, e->pins);

        timer_deinit(e->timer);
        timer_init(e->timer, &base);
        timer_quadrature_decoder_mode_config(e->timer, TIMER_ENCODER_MODE2,
                                             TIMER_IC_POLARITY_RISING,
                                             TIMER_IC_POLARITY_RISING);
        timer_channel_output_state_config(e->timer, TIMER_CH_0, TIMER_CCX_ENABLE);
        timer_channel_output_state_config(e->timer, TIMER_CH_1, TIMER_CCX_ENABLE);
        timer_enable(e->timer);
    }
}

static void ServoInit(void)
{
    const uint32_t pins = GPIO_PIN_5 | GPIO_PIN_6;
    const uint16_t channels[] = {TIMER_CH_0, TIMER_CH_1};

    rcu_periph_clock_enable(RCU_TIMER8);
    timer_deinit(TIMER8);

    // The selected IRC16M profile runs APB2 undivided. 20,000 counts at 50 Hz.
    timer_parameter_struct base;
    timer_struct_para_init(&base);
    base.prescaler = 15U;
    base.period = 19999U;
    timer_init(TIMER8, &base);
    timer_auto_reload_shadow_enable(TIMER8);

    timer_oc_parameter_struct oc;
    timer_channel_output_struct_para_init(&oc);
    oc.outputstate = TIMER_CCX_ENABLE;
    for (unsigned i = 0; i < 2U; ++i)
    {
        uint16_t channel = channels[i];
        timer_channel_output_config(TIMER8, channel, &oc);
        timer_channel_output_pulse_value_config(TIMER8, channel, 0U);
        timer_channel_output_mode_config(TIMER8, channel, TIMER_OC_MODE_PWM0);
        timer_channel_output_shadow_config(TIMER8, channel, TIMER_OC_SHADOW_ENABLE);
    }

    timer_event_software_generate(TIMER8, TIMER_EVENT_SRC_UPG);
    gpio_af_set(GPIOE, GPIO_AF_3, pins);
    gpio_output_options_set(GPIOE, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, pins);
    gpio_mode_set(GPIOE, GPIO_MODE_AF, GPIO_PUPD_NONE, pins);
    timer_enable(TIMER8);
}

void BoardServos(uint16_t lift, uint16_t grip)
{
    timer_channel_output_pulse_value_config(TIMER8, TIMER_CH_0, lift);
    timer_channel_output_pulse_value_config(TIMER8, TIMER_CH_1, grip);
}

static void MotorSerialInit(void)
{
    // The external four-channel controller receives ASCII commands on RX.
    rcu_periph_clock_enable(RCU_USART1);
    usart_deinit(USART1);
    usart_baudrate_set(USART1, 115200U);
    usart_word_length_set(USART1, USART_WL_8BIT);
    usart_stop_bit_set(USART1, USART_STB_1BIT);
    usart_parity_config(USART1, USART_PM_NONE);
    usart_transmit_config(USART1, USART_TRANSMIT_ENABLE);
    usart_enable(USART1);

    gpio_af_set(GPIOA, GPIO_AF_7, GPIO_PIN_2);
    gpio_output_options_set(GPIOA, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_2);
    gpio_mode_set(GPIOA, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_2);
}

static bool TxWait(usart_flag_enum flag, uint32_t startMs)
{
    while (usart_flag_get(USART1, flag) == RESET)
    {
        if ((uwTick - startMs) >= 20U)
        {
            ++motorTxErrors;
            return false;
        }
    }
    return true;
}

bool BoardSend(const char *command)
{
    const uint32_t startMs = uwTick;
    while (*command != '\0')
    {
        if (!TxWait(USART_FLAG_TBE, startMs))
        {
            return false;
        }
        usart_data_transmit(USART1, (uint8_t)*command++);
    }
    return TxWait(USART_FLAG_TC, startMs);
}

void BoardInit(void)
{
    if (SystemCoreClock != 16000000U || rcu_clock_freq_get(CK_APB2) != 16000000U ||
        SysTick_Config(SystemCoreClock / 1000U) != 0U)
    {
        while (1)
        {
            // Review the clock and PWM prescaler together if the profile changes.
        }
    }

    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_GPIOC);
    rcu_periph_clock_enable(RCU_GPIOE);
    gpio_bit_reset(GPIOB, GPIO_PIN_2);
    gpio_mode_set(GPIOB, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_2);
    gpio_output_options_set(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_2);

    MotorSerialInit();
    EncodersInit();
    ServoInit();
    IbusInit();
}

uint32_t BoardSample(RadioSample *rx, uint16_t counts[WHEEL_COUNT])
{
    // Copy the entire ISR publication together, with no floating-point work inside.
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t nowMs = uwTick;
    rx->frames = ibusValidFrames;
    rx->lastFrameMs = ibusLastValidFrameMs;
    for (unsigned i = 0; i < IBUS_CHANNEL_COUNT; ++i)
    {
        rx->channels[i] = ibusChannels[i];
    }
    __set_PRIMASK(mask);

    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
    {
        counts[i] = (uint16_t)timer_counter_read(encoders[i].timer);
    }

    return nowMs;
}

void BoardIdle(uint32_t nowMs)
{
    static uint32_t lastLedMs;
    if ((nowMs - lastLedMs) >= 500U)
    {
        lastLedMs = nowMs;
        if (gpio_output_bit_get(GPIOB, GPIO_PIN_2) == RESET)
        {
            gpio_bit_set(GPIOB, GPIO_PIN_2);
        }
        else
        {
            gpio_bit_reset(GPIOB, GPIO_PIN_2);
        }
    }
    __WFI();
}
