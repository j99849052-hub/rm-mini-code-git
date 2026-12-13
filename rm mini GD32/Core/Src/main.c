#include "gd32f4xx.h"
#include "ibus.h"
#include <stdio.h>

#define VOFA_PERIOD_MS 50U
#define VOFA_TIMEOUT_MS 10U

// Milliseconds since boot. This project only monitors the receiver.
volatile uint32_t uwTick = 0U;
volatile uint32_t vofaSentLines = 0U;
volatile uint32_t vofaTxErrors = 0U;

void SysTick_Handler(void)
{
    uwTick++;
}

static void IbusInit(void)
{
    rcu_periph_clock_enable(RCU_USART2);
    gpio_af_set(GPIOB, GPIO_AF_7, GPIO_PIN_11);
    gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_11);

    // Same USART, separate directions: PB11 receives i-BUS, PB10 feeds the PC.
    gpio_af_set(GPIOB, GPIO_AF_7, GPIO_PIN_10);
    gpio_output_options_set(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_10);
    gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_10);

    usart_deinit(USART2);
    usart_baudrate_set(USART2, 115200U);
    usart_word_length_set(USART2, USART_WL_8BIT);
    usart_stop_bit_set(USART2, USART_STB_1BIT);
    usart_parity_config(USART2, USART_PM_NONE);
    usart_receive_config(USART2, USART_RECEIVE_ENABLE);
    usart_transmit_config(USART2, USART_TRANSMIT_ENABLE);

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

static void VofaSendLatest(void)
{
    static uint32_t lastFrame = 0U;
    uint16_t values[6];
    char line[40];

    // Latch one complete sample. Re-enable RX interrupts before formatting.
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t frame = ibusValidFrames;
    values[0] = ibusChannels[0];  // CH1 turn
    values[1] = ibusChannels[2];  // CH3 forward
    values[2] = ibusChannels[3];  // CH4 strafe
    values[3] = ibusChannels[5];  // CH6 SwD
    values[4] = ibusChannels[6];  // CH7 SwB
    values[5] = ibusChannels[7];  // CH8 SwC
    __set_PRIMASK(mask);

    if (frame == lastFrame)
    {
        return;
    }

    // VOFA+ FireWater: six decimal columns, one newline per sample.
    int length = snprintf(line, sizeof(line), "%u,%u,%u,%u,%u,%u\r\n",
                          (unsigned)values[0], (unsigned)values[1], (unsigned)values[2],
                          (unsigned)values[3], (unsigned)values[4], (unsigned)values[5]);
    if (length <= 0 || length >= (int)sizeof(line))
    {
        ++vofaTxErrors;
        return;
    }

    uint32_t startMs = uwTick;
    for (int i = 0; i < length; ++i)
    {
        while (usart_flag_get(USART2, USART_FLAG_TBE) == RESET)
        {
            if ((uwTick - startMs) >= VOFA_TIMEOUT_MS)
            {
                ++vofaTxErrors;
                return;
            }
        }
        usart_data_transmit(USART2, (uint8_t)line[i]);
    }

    lastFrame = frame;
    ++vofaSentLines;
}

int main(void)
{
    uint32_t lastLedMs = 0U;
    uint32_t lastVofaMs = 0U;

    rcu_periph_clock_enable(RCU_GPIOB);
    gpio_bit_reset(GPIOB, GPIO_PIN_2);
    gpio_mode_set(GPIOB, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_2);
    gpio_output_options_set(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_2);

    if (SysTick_Config(SystemCoreClock / 1000U) != 0U)
    {
        while (1)
        {
            // Invalid tick reload. Stop here for the debugger.
        }
    }

    IbusInit();

    while (1)
    {
        uint32_t nowMs = uwTick;

        if ((nowMs - lastVofaMs) >= VOFA_PERIOD_MS)
        {
            lastVofaMs = nowMs;
            VofaSendLatest();
        }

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
}
