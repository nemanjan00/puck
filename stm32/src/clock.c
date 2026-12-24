#include "clock.h"

#include <libopencm3/cm3/nvic.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/timer.h>

static volatile uint32_t hi;

void clock_init(void)
{
	rcc_periph_clock_enable(RCC_TIM2);
	rcc_periph_reset_pulse(RST_TIM2);

	/* TIM2 is 32 bit and clocked at 2 * APB1 = 84 MHz */
	timer_set_prescaler(TIM2, rcc_apb1_frequency * 2 / 1000000 - 1);
	timer_set_period(TIM2, 0xFFFFFFFF);
	timer_generate_event(TIM2, TIM_EGR_UG);
	timer_clear_flag(TIM2, TIM_SR_UIF);
	timer_enable_irq(TIM2, TIM_DIER_UIE);

	/* Highest priority, so hi is always current for every other ISR */
	nvic_set_priority(NVIC_TIM2_IRQ, 0);
	nvic_enable_irq(NVIC_TIM2_IRQ);
	timer_enable_counter(TIM2);
}

void tim2_isr(void)
{
	if (timer_get_flag(TIM2, TIM_SR_UIF)) {
		timer_clear_flag(TIM2, TIM_SR_UIF);
		hi++;
	}
}

uint64_t time_us(void)
{
	uint32_t h, c;
	do {
		h = hi;
		c = TIM_CNT(TIM2);
	} while (h != hi);
	return ((uint64_t)h << 32) | c;
}

uint32_t time_us32(void)
{
	return TIM_CNT(TIM2);
}

uint64_t time_extend(uint32_t t)
{
	uint64_t now = time_us();
	uint64_t full = (now & 0xFFFFFFFF00000000ull) | t;
	if (full > now)
		full -= 0x100000000ull;
	return full;
}

void delay_us(uint32_t us)
{
	uint32_t start = time_us32();
	while (time_us32() - start < us)
		;
}
