/*
 * CoreIO.cpp
 *
 *  Created on: 16 Jun 2020
 *      Author: David
 *
 *  Glue to allow some of our C++ functions to be called from C
 */

#include <CoreIO.h>
#include <DmacManager.h>
#include "Interrupts.h"
#include "AnalogIn.h"
#include "AnalogOut.h"

#ifdef RTOS
# include <FreeRTOS.h>
# include <task.h>
# include <RTOSIface/RTOSIface.h>
#endif

#if SAME5x
# include <SAME5x_C21/Serial.h>
# include <hri_wdt_e54.h>
# include <hal_gpio.h>
#elif SAMC21
# include <SAME5x_C21/Serial.h>
# include <hri_wdt_c21.h>
# include <hal_gpio.h>
#elif SAM4E || SAM4S || SAME70
# include <SAM4S_4E_E70/Serial.h>
# include <pmc/pmc.h>
# include <pio/pio.h>
# include <rstc/rstc.h>
#elif STM32H5
# include <STM32/Serial.h>
# include <stm32h5xx_hal.h>
# include <stm32h5xx_hal_conf.h>
# include <stm32h5xx_hal_iwdg.h>
# include <stm32h5xx_ll_iwdg.h>
# include <stm32h5xx_ll_rng.h>
# include <stm32h5xx_hal_rcc.h>
#elif STM32H7
# include <STM32/Serial.h>
# include <stm32h7xx_hal.h>
# include <stm32h7xx_hal_conf.h>
# include <stm32h7xx_hal_iwdg.h>
# include <stm32h7xx_ll_iwdg.h>
# include <stm32h7xx_ll_rng.h>
#elif RPXXXX
# include <hardware/watchdog.h>
# include <hardware/adc.h>
#endif

#if !STM32				// for STM32 MCUs this function is implemented differently and inline in Core.h

// Delay for a specified number of CPU clock cycles from the starting time. Return the time at which we actually stopped waiting.
extern "C"
#if SAMC21 || RPXXXX
// When bit-banging Neopixels we can't afford to wait for instructions to be fetched from flash memory
[[gnu::optimize("03")]] __attribute__((section(".time_critical")))
#else
[[gnu::optimize("03")]] __attribute__((aligned(16)))
#endif
uint32_t DelayCycles(uint32_t start, uint32_t cycles) noexcept
{
	const int32_t reload = (int32_t)((SysTick->LOAD & 0x00FFFFFF) + 1);
	int32_t last = (int32_t)start;
	int32_t target = (int32_t)start - (int32_t)cycles;
	while (true)
	{
		const int32_t now = (int32_t)(SysTick->VAL & 0x00FFFFFF);
		if (now >= last) { target += reload; }
		if (now <= target) { return (uint32_t)now; }
		last = now;
	}
}

#endif

#if STM32

enum class StmPinMode : uint32_t { input, output, alternate, analog };

// Set the mode of a pin. pinNumber must be in range 0..15.
inline void StmSetPinMode(GPIO_TypeDef *port, unsigned int pinNumber, StmPinMode mode) noexcept
{
	const uint32_t shift2 = pinNumber << 1;
	port->MODER = (port->MODER & ~(0x03 << shift2)) | ((uint32_t)mode << shift2);
}

#endif

/**
 * @brief Set the function of an I/O pin
 *
 * @param p The pin number
 * @param f The required pin function
 */
void SetPinFunction(Pin p, GpioPinFunction f) noexcept
{
	if (p < NumTotalPins)
	{
#if SAME5x || SAMC21
		const uint8_t port = GpioPortNumber(p);
		const uint8_t pin  = GpioPinNumber(p);
		uint8_t tmp = PORT->Group[port].PMUX[pin >> 1].reg;
		if (pin & 1)
		{
			// Odd numbered pin
			tmp &= ~PORT_PMUX_PMUXO_Msk;
			tmp |= PORT_PMUX_PMUXO((uint8_t)f);
		}
		else
		{
			// Even numbered pin
			tmp &= ~PORT_PMUX_PMUXE_Msk;
			tmp |= PORT_PMUX_PMUXE((uint8_t)f);
		}
		PORT->Group[port].PMUX[pin >> 1].reg = tmp;
		PORT->Group[port].PINCFG[pin].bit.PMUXEN = 1;
#elif SAME70 || SAM4E || SAM4S
		Pio * const p_pio = GpioPort(p);
		const uint32_t mask = GpioMask(p);
		p_pio->PIO_IDR = mask;									// disable interrupts on the pin
		uint32_t sr0 = p_pio->PIO_ABCDSR[0];
		uint32_t sr1 = p_pio->PIO_ABCDSR[1];
		if ((uint8_t)f & 0x01)
		{
			sr0 |= mask;
		}
		else
		{
			sr0 &= ~mask;
		}
		if ((uint8_t)f & 0x02)
		{
			sr1 |= mask;
		}
		else
		{
			sr1 &= ~mask;
		}
		p_pio->PIO_ABCDSR[0] = sr0;
		p_pio->PIO_ABCDSR[1] = sr1;
		p_pio->PIO_PDR = mask;									// remove the pins from under the control of PIO
#elif RPXXXX
		gpio_set_function(p, (gpio_function)f);
#elif STM32
		GPIO_TypeDef * const p_pio = GpioPort(p);
		const uint8_t pin  = GpioPinNumber(p);
		// Set the alternate function number
		const uint32_t shift4 = (pin & 7u) << 2;
		p_pio->AFR[pin >> 3] = (p_pio->AFR[pin >> 3] & ~(0x0f << shift4)) | ((uint32_t)f << shift4);
		// Set the pin to use the alternate function
		StmSetPinMode(p_pio, pin, StmPinMode::alternate);
#else
# error Unsupported processor
#endif
	}
}

/**
 * @brief Set a pin back to ordinary digital I/O
 *
 * @param p The pin number
 */
void ClearPinFunction(Pin p) noexcept
{
	if (p < NumTotalPins)
	{
#if SAME5x || SAMC21
		PORT->Group[GpioPortNumber(p)].PINCFG[GpioPinNumber(p)].bit.PMUXEN = 0;
#elif SAME70 || SAM4E || SAM4S
		Pio * const p_pio = GpioPort(p);
		const uint32_t mask = GpioMask(p);
		p_pio->PIO_PER = mask;									// put the pins under the control of PIO
#elif RPXXXX
		gpio_init(p);
#elif STM32
		StmSetPinMode(GpioPort(p), GpioPinNumber(p), StmPinMode::input);
#else
# error Unsupported processor
#endif
	}
}

// Enable the pullup resistor
void EnablePullup(Pin p) noexcept
{
	if (p < NumTotalPins)
	{
#if SAME5x || SAMC21
		PORT->Group[GpioPortNumber(p)].OUTSET.reg = GpioMask(p);
		PORT->Group[GpioPortNumber(p)].PINCFG[GpioPinNumber(p)].bit.PULLEN = 1;
#elif SAM4E || SAM4S || SAME70
		GpioPort(p)->PIO_PPDDR = GpioMask(p);						// turn off pulldown
		GpioPort(p)->PIO_PUER = GpioMask(p);						// turn on pullup
#elif RPXXXX
		gpio_pull_up(p);
#elif STM32
		GPIO_TypeDef * const p_pio = GpioPort(p);
		const unsigned int shift2 = GpioPinNumber(p) << 1;
		p_pio->PUPDR = (p_pio->PUPDR & ~(0x03 << shift2)) | (0x01 << shift2);
#else
# error Unsupported processor
#endif
	}
}

// Disable the pullup resistor
void DisablePullup(Pin p) noexcept
{
	if (p < NumTotalPins)
	{
#if SAME5x || SAMC21
		PORT->Group[GpioPortNumber(p)].PINCFG[GpioPinNumber(p)].bit.PULLEN = 0;
#elif SAM4E || SAM4S || SAME70
		GpioPort(p)->PIO_PUDR = GpioMask(p);						// turn off pullup
		GpioPort(p)->PIO_PPDDR = GpioMask(p);						// turn off pulldown
#elif RPXXXX
		gpio_disable_pulls(p);
#elif STM32
		GPIO_TypeDef * const p_pio = GpioPort(p);
		const unsigned int shift2 = GpioPinNumber(p) << 1;
		p_pio->PUPDR = (p_pio->PUPDR & ~(0x03 << shift2));
#else
# error Unsupported processor
#endif
	}
}

// Set high driver strength on an output pin
void SetDriveStrength(Pin p, unsigned int strength) noexcept
{
	if (p < NumTotalPins)
	{
#if SAME70
		if (strength != 0)
		{
			GpioPort(p)->PIO_DRIVER |= GpioMask(p);
		}
		else
		{
			GpioPort(p)->PIO_DRIVER &= ~GpioMask(p);
		}
#elif SAME5x || SAMC21
		if (strength != 0)
		{
			PORT->Group[GpioPortNumber(p)].PINCFG[GpioPinNumber(p)].reg |= PORT_PINCFG_DRVSTR;
		}
		else
		{
			PORT->Group[GpioPortNumber(p)].PINCFG[GpioPinNumber(p)].reg &= ~PORT_PINCFG_DRVSTR;
		}
#elif STM32
		GPIO_TypeDef * const p_pio = GpioPort(p);
		const unsigned int shift2 = GpioPinNumber(p) << 1;
		p_pio->OSPEEDR = (p_pio->OSPEEDR & ~((strength & 0x03) << shift2));
#elif SAM4E || SAM4S
		// These processors don't support setting the drive strength
#elif RPXXXX
		gpio_set_drive_strength(p, gpio_drive_strength((gpio_drive_strength)min<unsigned int>(strength, 3)));	// 2, 4, 8 and 12mA can be selected
#else
# error Unsupported processor
#endif
	}
}

// IoPort::SetPinMode calls this
// Warning! Changing pin mode will reset the output drive strength to normal.
void SetPinMode(Pin pin, enum PinMode mode, bool debounce) noexcept
{
#if SAM4E || SAM4S || SAME70
	// Define the debounce divider. Pulses longer than one period of the divided slow clock are guaranteed to get through. Pulses shorter than half that period are guaranteed not to get through.
	// Only even divisors are available. The slow clock is nominally 32768Hz.
	// This means that a divisor of 2 gives us a period of about 60us and a divisor of 4 gives us about 120us.
	// The debounce filter also introduces a latency of up to 1.5 times this period and a latency jitter of (I think) half this period.
	// So with a divisor of 4 the latency is between 60us and 180us.
	constexpr uint32_t DebounceDivisor = 4;
	constexpr uint32_t DebounceDivisorReg = (DebounceDivisor/2) - 1;

	constexpr uint32_t PioIds[] =	{	ID_PIOA, ID_PIOB, ID_PIOC,
# if SAM4E || SAME70
										ID_PIOD, ID_PIOE,
# endif
									};
#endif

	if (pin < NumTotalPins)
	{
#if SAM4E || SAM4S || SAME70
		Pio *pio = GpioPort(pin);
#endif
#if SAM4E || SAM4S || SAME70 || SAME5x || SAMC21
		const uint32_t mask = GpioMask(pin);
#endif
#if STM32
		GPIO_TypeDef * const p_pio = GpioPort(pin);
#endif
		switch (mode)
		{
		case INPUT:
#if SAM4E || SAM4S || SAME70
			pmc_enable_periph_clk(PioIds[GpioPortNumber(pin)]);		// enable peripheral for clocking input
			pio->PIO_SCDR = DebounceDivisorReg;
			pio->PIO_PPDDR = mask;									// turn off pulldown
			pio_set_input(pio, mask, (debounce) ? PIO_DEBOUNCE : PIO_DEGLITCH);
#elif STM32
			DisablePullup(pin);
			StmSetPinMode(p_pio, GpioPinNumber(pin), StmPinMode::input);
#elif RPXXXX
			ClearPinFunction(pin);
			gpio_disable_pulls(pin);
			gpio_set_input_enabled(pin, true);
			gpio_set_dir(pin, false);
#elif SAME5x || SAMC21
			ClearPinFunction(pin);
			// The direction must be set before the pullup, otherwise setting the pullup doesn't work
			PORT->Group[GpioPortNumber(pin)].DIRCLR.reg = mask;
			PORT->Group[GpioPortNumber(pin)].PINCFG[GpioPinNumber(pin)].reg = PORT_PINCFG_INEN;
#else
# error Unsupported processor
#endif
			break;

		case INPUT_PULLUP:
#if SAM4E || SAM4S || SAME70
			pmc_enable_periph_clk(PioIds[GpioPortNumber(pin)]);		// enable peripheral for clocking input
			pio->PIO_SCDR = DebounceDivisorReg;
			pio->PIO_PPDDR = mask;									// turn off pulldown
			pio_set_input(pio, mask, PIO_PULLUP | ((debounce) ? PIO_DEBOUNCE : PIO_DEGLITCH));
#elif STM32
			EnablePullup(pin);
			StmSetPinMode(p_pio, GpioPinNumber(pin), StmPinMode::input);
#elif RPXXXX
			ClearPinFunction(pin);
			gpio_pull_up(pin);
			gpio_set_input_enabled(pin, true);
			gpio_set_dir(pin, false);
#elif SAME5x || SAMC21
			ClearPinFunction(pin);
			// The direction must be set before the pullup, otherwise setting the pullup doesn't work
			PORT->Group[GpioPortNumber(pin)].DIRCLR.reg = mask;
			PORT->Group[GpioPortNumber(pin)].OUTSET.reg = mask;
			PORT->Group[GpioPortNumber(pin)].PINCFG[GpioPinNumber(pin)].reg = PORT_PINCFG_PULLEN | PORT_PINCFG_INEN;
#else
# error Unsupported processor
#endif
			break;

		case INPUT_PULLDOWN:
#if SAM4E || SAM4S || SAME70
			pmc_enable_periph_clk(PioIds[GpioPortNumber(pin)]);		// enable peripheral for clocking input
			pio->PIO_SCDR = DebounceDivisorReg;
			pio->PIO_PUDR = mask;									// turn off pullup
			pio->PIO_PPDER = mask;									// turn on pulldown
			pio_set_input(pio, mask, (debounce) ? PIO_DEBOUNCE : PIO_DEGLITCH);
#elif RPXXXX
			ClearPinFunction(pin);
			gpio_pull_down(pin);
			gpio_set_input_enabled(pin, true);
			gpio_set_dir(pin, false);
#elif STM32
			{
				const unsigned int shift2 = GpioPinNumber(pin) << 1;
				p_pio->PUPDR = (p_pio->PUPDR & ~(0x03 << shift2)) | (0x02 << shift2);	// enable pulldown
				StmSetPinMode(p_pio, GpioPinNumber(pin), StmPinMode::input);
			}
#elif SAME5x || SAMC21
			ClearPinFunction(pin);
			// The direction must be set before the pulldown, otherwise setting the pulldown doesn't work
			PORT->Group[GpioPortNumber(pin)].DIRCLR.reg = mask;
			PORT->Group[GpioPortNumber(pin)].OUTCLR.reg = mask;
			PORT->Group[GpioPortNumber(pin)].PINCFG[GpioPinNumber(pin)].reg = PORT_PINCFG_PULLEN | PORT_PINCFG_INEN;
#else
# error Unsupported processor
#endif
			break;

		case OUTPUT_LOW:
#if SAM4E || SAM4S || SAME70
			pio_set_output(pio, mask, 0, 0, 0);
			// If all pins are output, disable PIO Controller clocking, reduce power consumption
			if (pio->PIO_OSR == 0xffffffff)
			{
				pmc_disable_periph_clk(PioIds[GpioPortNumber(pin)]);
			}
#elif STM32
            fastDigitalWriteLow(pin);
            StmSetPinMode(p_pio, GpioPinNumber(pin), StmPinMode::output);
#elif RPXXXX
			ClearPinFunction(pin);
			gpio_disable_pulls(pin);
			gpio_put(pin, false);
			gpio_set_dir(pin, true);
#elif SAME5x || SAMC21
			ClearPinFunction(pin);
			PORT->Group[GpioPortNumber(pin)].OUTCLR.reg = mask;
			PORT->Group[GpioPortNumber(pin)].DIRSET.reg = mask;
			PORT->Group[GpioPortNumber(pin)].PINCFG[GpioPinNumber(pin)].reg = PORT_PINCFG_INEN;
#else
# error Unsupported processor
#endif
			break;

		case OUTPUT_HIGH:
#if SAM4E || SAM4S || SAME70
			pio_set_output(pio, mask, 1, 0, 0);
			// If all pins are output, disable PIO Controller clocking, reduce power consumption
			if (pio->PIO_OSR == 0xffffffff)
			{
				pmc_disable_periph_clk(PioIds[GpioPortNumber(pin)]);
			}
#elif STM32
            fastDigitalWriteHigh(pin);
            StmSetPinMode(p_pio, GpioPinNumber(pin), StmPinMode::output);
#elif RPXXXX
			ClearPinFunction(pin);
			gpio_disable_pulls(pin);
			gpio_put(pin, true);
			gpio_set_dir(pin, true);
#elif SAME5x || SAMC21
			ClearPinFunction(pin);
			PORT->Group[GpioPortNumber(pin)].OUTSET.reg = mask;
			PORT->Group[GpioPortNumber(pin)].DIRSET.reg = mask;
			PORT->Group[GpioPortNumber(pin)].PINCFG[GpioPinNumber(pin)].reg = PORT_PINCFG_INEN;
#else
# error Unsupported processor
#endif
			break;

		case AIN:
#if SAM4E || SAM4S || SAME70
			// The SAME70 errata says we must disable the pullup resistor before enabling the AFEC channel
			pio->PIO_PUDR = mask;						// turn off pullup
			pio->PIO_PPDDR = mask;						// turn off pulldown
			// Ideally we should record which pins are being used as analog inputs, then we can disable the clock
			// on any PIO that is being used solely for outputs and ADC inputs. But for now we don't do that.
#elif RPXXXX
			adc_gpio_init(pin);
#elif SAME5x || SAMC21
			PORT->Group[GpioPortNumber(pin)].DIRCLR.reg = mask;
			PORT->Group[GpioPortNumber(pin)].PINCFG[GpioPinNumber(pin)].reg = 0;
			SetPinFunction(pin, GpioPinFunction::B);						// ADC is always on peripheral B for the SAMC21 and SAME5x
#elif STM32
            StmSetPinMode(p_pio, GpioPinNumber(pin), StmPinMode::analog);
#else
# error Unsupported processor
#endif
			break;

		default:
			break;
		}
	}
}

// C-callable version of SetPinMode
extern "C" void pinMode(Pin pin, enum PinMode mode) noexcept
{
	SetPinMode(pin, mode, false);
}

// IoPort::ReadPin calls this
extern "C" bool digitalRead(Pin pin) noexcept
{
	return (pin < NumTotalPins) && fastDigitalRead(pin);
}

// IoPort::WriteDigital calls this
extern "C" void digitalWrite(Pin pin, bool high) noexcept
{
	if (pin < NumTotalPins)
	{
		if (high)
		{
			fastDigitalWriteHigh(pin);
		}
		else
		{
			fastDigitalWriteLow(pin);
		}
	}
}

#if STM32

// List of hardware timers
TIM_TypeDef *const _ecv_null Timers[] =
{
	TIM1, TIM2, TIM3, TIM4, TIM5, TIM6, TIM7, TIM8,
	nullptr, nullptr, nullptr,										// there are no timer 9, 10 or 11
	TIM12,
#if STM32H7
	TIM13, TIM14,
#else
	nullptr, nullptr,												// no timer 13 or 14 on STM32H523
#endif
	TIM15,
#if STM32H7
	TIM16, TIM17,
# if defined(STM32H723xx)
	nullptr, nullptr, nullptr, nullptr, nullptr,					// no timers 18-22
	TIM23, TIM24,
# endif
#endif
};

// List of low power hardware timers
LPTIM_TypeDef *const _ecv_null LpTimers[] =
{
	LPTIM1, LPTIM2,
#if STM32H7
	LPTIM3, LPTIM4, LPTIM5
#endif
};

TIM_TypeDef *const GetHardwareTimer(unsigned int timerNumber) noexcept { return Timers[timerNumber - 1]; }
LPTIM_TypeDef *const GetLowPowerHardwareTimer(unsigned int lpTimerNumber) noexcept { return LpTimers[lpTimerNumber - FirstLowPowerTimerNumber]; }

#endif

// Tick handler. Ideally we would declare this as atomic but that adds a lot of overhead when fetching or incrementing it.
static volatile uint64_t g_ms_ticks = 0;		// Count of 1ms time ticks

uint32_t millis() noexcept
{
    return (uint32_t)g_ms_ticks;
}

// Do not call millis64 from an ISR because CoreSysTick() assumes that we don't
uint64_t millis64() noexcept
{
	const auto flags = IrqSave();
	const uint64_t ret = g_ms_ticks;			// take a copy with interrupts disabled to guard against rollover while we read it
	IrqRestore(flags);
	return ret;
}

void delay(uint32_t ms) noexcept
{
#ifdef RTOS
	vTaskDelay(ms);
#else
	const uint32_t start = millis();
	while (millis() - start < ms) { }
#endif
}

// CoreSysTick assumes that ISRs don't use the 64-bit tick counter, so incrementing g_ms_ticks non-atomiclly from the tick ISR is OK
void CoreSysTick() noexcept
{
	// This is called by the tick ISR. We don't call millis64() from any higher priority ISR
	++*const_cast<uint64_t*>(&g_ms_ticks);
#if STM32
	HAL_IncTick();							// the HAL's timeouts never expire without this
#endif
}

// Members of class MicrosecondsTimer
MicrosecondsTimer::MicrosecondsTimer() noexcept
{
	Reset();
}

void MicrosecondsTimer::Reset() noexcept
{
	for (;;)
	{
		const uint32_t c1 = GetCurrentCycles();
		const uint32_t m = millis();
		const uint32_t c2 = GetCurrentCycles();
		if (c2 < c1)
		{
			startMillis = m;
			startCycles = c2;
			return;
		}
	}
}

uint32_t MicrosecondsTimer::Read() noexcept
{
	uint32_t cyclesNow, millisNow;
	for (;;)
	{
		cyclesNow = GetCurrentCycles();
		millisNow = millis();
		const uint32_t c2 = GetCurrentCycles();
		if (c2 < cyclesNow)
		{
			break;
		}
	}

	const uint32_t cyclesPerTick = (SysTick->LOAD & 0x00FFFFFF) + 1;
	uint32_t sc = startCycles;
	if (sc < cyclesNow)
	{
		sc += cyclesPerTick;
		--millisNow;
	}
	return ((sc - cyclesNow) * 1000)/cyclesPerTick + (millisNow - startMillis) * 1000;
}

// class MillisTimer members

// Start or restart the timer
void MillisTimer::Start() noexcept
{
	whenStarted = millis();
	running = true;
}

// Check whether the timer is running and a timeout has expired, but don't stop it
bool MillisTimer::CheckNoStop(uint32_t timeoutMillis) const noexcept
{
	return running && millis() - whenStarted >= timeoutMillis;
}

// Check whether a timeout has expired and stop the timer if it has, else leave it running if it was running
bool MillisTimer::CheckAndStop(uint32_t timeoutMillis) noexcept
{
	const bool ret = CheckNoStop(timeoutMillis);
	if (ret)
	{
		running = false;
	}
	return ret;
}

// Optimised version of memcpy for when we know that the source and destination are 32-bit aligned and a whole number of 32-bit words are to be copied
void __attribute__ ((__optimize__ ("-fno-tree-loop-distribute-patterns"))) memcpyu32(uint32_t *_ecv_array dst, const uint32_t *_ecv_array src, size_t numWords) noexcept
{
	while (numWords >= 4)
	{
		*dst++ = *src++;
		*dst++ = *src++;
		*dst++ = *src++;
		*dst++ = *src++;
		numWords -= 4;
	}

	if ((numWords & 2) != 0)
	{
		*dst++ = *src++;
		*dst++ = *src++;
	}

	if ((numWords & 1) != 0)
	{
		*dst = *src;
	}
}

// Optimised version of memmove for when we know that the source and destination are 32-bit aligned and a whole number of 32-bit words are to be copied
void __attribute__ ((__optimize__ ("-fno-tree-loop-distribute-patterns"))) memmoveu32(uint32_t *_ecv_array dst, const uint32_t *_ecv_array src, size_t numWords) noexcept
{
	if (dst <= src)
	{
		memcpyu32(dst, src, numWords);
	}
	else
	{
		dst += numWords;
		src += numWords;

		while (numWords >= 4)
		{
			*--dst = *--src;
			*--dst = *--src;
			*--dst = *--src;
			*--dst = *--src;
			numWords -= 4;
		}

		if ((numWords & 2) != 0)
		{
			*--dst = *--src;
			*--dst = *--src;
		}

		if ((numWords & 1) != 0)
		{
			*--dst = *--src;
		}
	}
}

// Optimised version of memcmp for use when the source and destination are known to be 32-bit aligned and a whole number of 32-bit words is to be copied
bool memequ32(const uint32_t *_ecv_array dst, const uint32_t *_ecv_array src, size_t numWords) noexcept
{
	while (numWords != 0)
	{
		if (*src != *dst)
		{
			return false;
		}
		++src;
		++dst;
		--numWords;
	}
	return true;
}

// memcmp for float arrays
// Returns true if the arrays are equal. If it includes NaNs then they will not compare equal.
bool memeqf(const float *_ecv_array dst, const float *_ecv_array src, size_t numWords) noexcept
{
	while (numWords != 0)
	{
		if (*src != *dst)
		{
			return false;
		}
		++src;
		++dst;
		--numWords;
	}
	return true;
}

// memset for float arrays
void memsetf(float *_ecv_array dst, float val, size_t numWords) noexcept
{
	while (numWords != 0)
	{
		*dst++ = val;
		--numWords;
	}
}

// memset for int32_t arrays
void memseti32(int32_t *_ecv_array dst, int32_t val, size_t numWords) noexcept
{
	while (numWords != 0)
	{
		*dst++ = val;
		--numWords;
	}
}

#if SAME5x || SAME70 || STM32

//True random number generator
static void RandomInit()
{
#if SAME5x
	hri_mclk_set_APBCMASK_TRNG_bit(MCLK);
	hri_trng_set_CTRLA_ENABLE_bit(TRNG);
#elif SAME70
	pmc_enable_periph_clk(ID_TRNG);
	TRNG->TRNG_IDR = TRNG_IDR_DATRDY;							// Disable all interrupts
	TRNG->TRNG_CR = TRNG_CR_KEY(0x524e47) | TRNG_CR_ENABLE;		// Enable TRNG with security key (required)
#elif STM32H5
	RNG->CR |= RNG_CR_CONDRST;
	RNG->CR &= ~RNG_CR_CONDRST;
	RNG->CR |= RNG_CR_RNGEN;
#elif STM32H7
	RNG->CR |= RNG_CR_RNGEN;
#endif
}

#endif

void CoreInit() noexcept
{
#if STM32
	// Enable all GPIO AHB clocks, they need to be active to allow us to set the pin mode
	//TODO the following are for STM32H5. The STM32H7 MCUs use different registers.
	RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN | RCC_AHB2ENR_GPIODEN
#if defined(GPIOE)
				| RCC_AHB2ENR_GPIOEEN
#endif
#if defined(GPIOF)
				| RCC_AHB2ENR_GPIOFEN
#endif
#if defined(GPIOG)
				| RCC_AHB2ENR_GPIOGEN
#endif
				| RCC_AHB2ENR_GPIOHEN
#if defined(GPIOI)
				| RCC_AHB2ENR_GPIOIEN
#endif
#if defined(GPIOJ)
				| RCC_AHB2ENR_GPIOJEN
#endif
		;
#endif

#if SAME5x || SAMC21 || SAME70 || STM32
	DmacManager::Init();
#endif
#if SAME5x || SAMC21 || STM32
	InitialiseExints();
#endif
#if SAME5x || SAMC21 || SAME70 || STM32
	Serial::Init();
#endif
#if SAME5x || SAME70 || STM32
	RandomInit();
#endif

	// Enable any clocks that we need in order to access the backup registers
#if STM32
	__HAL_RCC_RTC_CLK_ENABLE();
#elif SAME70
	pmc_enable_periph_clk(ID_RTC);
#elif SAME5x
	MCLK->APBAMASK.reg |= MCLK_APBAMASK_RTC;
#endif
}

void WatchdogInit() noexcept
{
#if SAME5x || SAMC21
	hri_mclk_set_APBAMASK_WDT_bit(MCLK);
	delayMicroseconds(5);
	hri_wdt_write_CTRLA_reg(WDT, 0);
	hri_wdt_write_CONFIG_reg(WDT, WDT_CONFIG_PER_CYC1024);		// about 1 second
	hri_wdt_write_EWCTRL_reg(WDT, WDT_EWCTRL_EWOFFSET_CYC512);	// early warning control, about 0.5 second
	hri_wdt_set_INTEN_EW_bit(WDT);								// enable early earning interrupt
	hri_wdt_write_CTRLA_reg(WDT, WDT_CTRLA_ENABLE);
#elif SAME70 || SAM4E || SAM4S
	// This assumes the slow clock is running at 32.768 kHz, watchdog frequency is therefore 32768 / 128 = 256 Hz
	constexpr uint16_t watchdogTicks = 256;						// about 1 second
	WDT->WDT_MR = WDT_MR_WDRSTEN | WDT_MR_WDV(watchdogTicks) | WDT_MR_WDD(watchdogTicks);
#elif RPXXXX
	watchdog_enable(750, true);									// we reset the timer to run at 750kHz instead of 1MHz, so 1 second is 750 "milliseconds"
#elif STM32
	IWDG_HandleTypeDef wdHandle;
# if STM32H7
    wdHandle.Instance = IWDG1;
# else
    wdHandle.Instance = IWDG;
# endif
	wdHandle.Init.Window = IWDG_WINDOW_DISABLE;
	wdHandle.Init.Reload = IWDG_RLR_RL;
    wdHandle.Init.Prescaler = IWDG_PRESCALER_16;
    HAL_IWDG_Init(&wdHandle);
#else
# error Unsupported processor
#endif
}

void WatchdogReset() noexcept
{
#if SAME5x || SAMC21
	// If we kick the watchdog too often, sometimes it resets us. It uses a 1024Hz nominal clock, so presumably it has to be reset less often than that.
	if ((((uint32_t)g_ms_ticks) & 0x07) == 0 && (WDT->SYNCBUSY.reg & WDT_SYNCBUSY_CLEAR) == 0)
	{
		WDT->CLEAR.reg = 0xA5;
	}
#elif SAME70 || SAM4E || SAM4S
	WDT->WDT_CR = WDT_CR_KEY_PASSWD | WDT_CR_WDRSTT;
#elif STM32H5
	IWDG->KR = LL_IWDG_KEY_RELOAD;
#elif STM32H7
	IWDG1->KR = LL_IWDG_KEY_RELOAD;
#elif RPXXXX
	watchdog_update();
#else
# error Unsupported processor
#endif
}

#if SAM4E || SAME70

void WatchdogResetSecondary() noexcept
{
	constexpr uint32_t RSWDT_KEY_PASSWORD = 0xC4000000;
	RSWDT->RSWDT_CR = RSWDT_KEY_PASSWORD | RSWDT_CR_WDRSTT;
}

#endif

void ResetProcessor() noexcept
{
#if SAME70 || SAM4E || SAM4S
	rstc_start_software_reset(RSTC);
#else
	SCB->AIRCR = (0x5FA << 16) | (1u << 2);						// reset the processor
#endif
	for (;;) { }
}

#if SAME70 || SAME5x || STM32		// the SAMC21 does not have an backup registers

# if STM32H5

// The RTC and TAMP registers are unclocked and the backup domain is write protected after every system reset.
// We do this on each access instead of in CoreInit because the bootloader update flag is read before CoreInit runs
static void EnableBackupRegisterAccess() noexcept
{
	__HAL_RCC_RTC_CLK_ENABLE();
	PWR->DBPCR |= PWR_DBPCR_DBP;
	(void)PWR->DBPCR;							// let the write take effect before we access a backup register
}

# endif

ResettingReason GetSoftwareResettingReason() noexcept
{
# if STM32H5
	EnableBackupRegisterAccess();
	return (ResettingReason)TAMP->BKP0R;
# elif SAME70
	return (ResettingReason)GPBR->SYS_GPBR[0];
# elif SAME5x
	return (ResettingReason)RTC->MODE0.BKUP[0].reg;
# else
#  error Unsupported MCU
# endif
}

void SetSoftwareResettingReason(ResettingReason reason) noexcept
{
# if STM32H5
	EnableBackupRegisterAccess();
	TAMP->BKP0R = (uint32_t)reason;
# elif SAME70
	GPBR->SYS_GPBR[0] = (uint32_t)reason;
# elif SAME5x
	RTC->MODE0.BKUP[0].reg = (uint32_t)reason;
# else
#  error Unsupported MCU
# endif
}

#endif

#if SAME5x || SAMC21

// Enable a GCLK. This function doesn't allow access to some GCLK features, e.g. the DIVSEL or OOV or RUNSTDBY bits.
// Only GCLK1 can have a divisor greater than 255.
void ConfigureGclk(unsigned int index, GclkSource source, uint16_t divisor, bool enableOutput) noexcept
{
	uint32_t regVal = GCLK_GENCTRL_DIV(divisor) | GCLK_GENCTRL_SRC((uint32_t)source) | GCLK_GENCTRL_GENEN;
	if ((divisor & 1u) && divisor != 1u)
	{
		regVal |= 1u << GCLK_GENCTRL_IDC_Pos;
	}
	if (enableOutput)
	{
		regVal |= 1u << GCLK_GENCTRL_OE_Pos;
	}

	GCLK->GENCTRL[index].reg = regVal;
	while (GCLK->SYNCBUSY.reg & GCLK_SYNCBUSY_MASK) { }
}

#endif

#if !RPXXXX && !STM32

void EnableTcClock(unsigned int tcNumber, unsigned int gclkNum) noexcept
{
#if SAME5x || SAMC21
	static constexpr uint8_t TcClockIDs[] =
	{
		TC0_GCLK_ID, TC1_GCLK_ID, TC2_GCLK_ID, TC3_GCLK_ID, TC4_GCLK_ID,
# if SAME5x
		TC5_GCLK_ID, TC6_GCLK_ID, TC7_GCLK_ID
# endif
	};

	hri_gclk_write_PCHCTRL_reg(GCLK, TcClockIDs[tcNumber], GCLK_PCHCTRL_GEN(gclkNum) | GCLK_PCHCTRL_CHEN);

	switch (tcNumber)
	{
# if SAME5x
	case 0:	MCLK->APBAMASK.reg |= MCLK_APBAMASK_TC0; break;
	case 1:	MCLK->APBAMASK.reg |= MCLK_APBAMASK_TC1; break;
	case 2:	MCLK->APBBMASK.reg |= MCLK_APBBMASK_TC2; break;
	case 3:	MCLK->APBBMASK.reg |= MCLK_APBBMASK_TC3; break;
	case 4:	MCLK->APBCMASK.reg |= MCLK_APBCMASK_TC4; break;
	case 5:	MCLK->APBCMASK.reg |= MCLK_APBCMASK_TC5; break;
	case 6: MCLK->APBDMASK.reg |= MCLK_APBDMASK_TC6; break;
	case 7: MCLK->APBDMASK.reg |= MCLK_APBDMASK_TC7; break;
# elif SAMC21
	case 0:	MCLK->APBCMASK.reg |= MCLK_APBCMASK_TC0; break;
	case 1:	MCLK->APBCMASK.reg |= MCLK_APBCMASK_TC1; break;
	case 2:	MCLK->APBCMASK.reg |= MCLK_APBCMASK_TC2; break;
	case 3:	MCLK->APBCMASK.reg |= MCLK_APBCMASK_TC3; break;
	case 4:	MCLK->APBCMASK.reg |= MCLK_APBCMASK_TC4; break;
# else
#  error Unsupported processor
# endif
	}
#elif SAME70 || SAM4E || SAM4S
	// Map from timer channel to TIO ID
	static const uint8_t ChannelToId[] =
	{
		ID_TC0, ID_TC1, ID_TC2,
		ID_TC3, ID_TC4, ID_TC5,
#if SAM4E || SAME70
		ID_TC6, ID_TC7, ID_TC8,
#endif
#if SAME70
		ID_TC9, ID_TC10, ID_TC11
#endif
	};

	if (tcNumber < ARRAY_SIZE(ChannelToId))
	{
		pmc_enable_periph_clk(ChannelToId[tcNumber]);
	}
#else
# error Unsupported processor
#endif
}

#elif STM32

// Initialise a timer clock
void EnableTimerClock(unsigned int timerNumber) noexcept
{
	switch (timerNumber)
	{
#if defined(TIM1_BASE)
	case 1:		__HAL_RCC_TIM1_CLK_ENABLE(); break;
#endif
#if defined(TIM2_BASE)
	case 2:		__HAL_RCC_TIM2_CLK_ENABLE(); break;
#endif
#if defined(TIM3_BASE)
	case 3:		__HAL_RCC_TIM3_CLK_ENABLE(); break;
#endif
#if defined(TIM4_BASE)
	case 4:		__HAL_RCC_TIM4_CLK_ENABLE(); break;
#endif
#if defined(TIM5_BASE)
	case 5:		__HAL_RCC_TIM5_CLK_ENABLE(); break;
#endif
#if defined(TIM6_BASE)
	case 6:		__HAL_RCC_TIM6_CLK_ENABLE(); break;
#endif
#if defined(TIM7_BASE)
	case 7:		__HAL_RCC_TIM7_CLK_ENABLE(); break;
#endif
#if defined(TIM8_BASE)
	case 8:		__HAL_RCC_TIM8_CLK_ENABLE(); break;
#endif
#if defined(TIM9_BASE)
	case 9:		__HAL_RCC_TIM9_CLK_ENABLE(); break;
#endif
#if defined(TIM10_BASE)
	case 10:	 __HAL_RCC_TIM10_CLK_ENABLE(); break;
#endif
#if defined(TIM11_BASE)
	case 11:	__HAL_RCC_TIM11_CLK_ENABLE(); break;
#endif
#if defined(TIM12_BASE)
	case 12:	__HAL_RCC_TIM12_CLK_ENABLE(); break;
#endif
#if defined(TIM13_BASE)
	case 13:	__HAL_RCC_TIM13_CLK_ENABLE(); break;
#endif
#if defined(TIM14_BASE)
	case 14:	__HAL_RCC_TIM14_CLK_ENABLE(); break;
#endif
#if defined(TIM15_BASE)
	case 15:	__HAL_RCC_TIM15_CLK_ENABLE(); break;
#endif
#if defined(TIM16_BASE)
	case 16:	__HAL_RCC_TIM16_CLK_ENABLE(); break;
#endif
#if defined(TIM17_BASE)
	case 17:	__HAL_RCC_TIM17_CLK_ENABLE(); break;
#endif
#if defined(TIM18_BASE)
	case 18:	__HAL_RCC_TIM18_CLK_ENABLE(); break;
#endif
#if defined(TIM19_BASE)
	case 19:	__HAL_RCC_TIM19_CLK_ENABLE(); break;
#endif
#if defined(TIM20_BASE)
	case 20:	__HAL_RCC_TIM20_CLK_ENABLE(); break;
#endif
#if defined(TIM21_BASE)
	case 21:	__HAL_RCC_TIM21_CLK_ENABLE(); break;
#endif
#if defined(TIM22_BASE)
	case 22:	 __HAL_RCC_TIM22_CLK_ENABLE(); break;
#endif
#if defined(LPTIM1_BASE)
	case FirstLowPowerTimerNumber:		__HAL_RCC_LPTIM1_CLK_ENABLE(); break;			// low power timer 1
#endif
#if defined(LPTIM2_BASE)
	case FirstLowPowerTimerNumber + 1:	__HAL_RCC_LPTIM2_CLK_ENABLE(); break;			// low power timer 2
#endif
#if defined(LPTIM3_BASE)
	case FirstLowPowerTimerNumber + 2:	__HAL_RCC_LPTIM3_CLK_ENABLE(); break;			// low power timer 3
#endif
#if defined(LPTIM4_BASE)
	case FirstLowPowerTimerNumber + 3:	__HAL_RCC_LPTIM4_CLK_ENABLE(); break;			// low power timer 4
#endif
#if defined(LPTIM5_BASE)
	case FirstLowPowerTimerNumber + 4:	__HAL_RCC_LPTIM5_CLK_ENABLE(); break;			// low power timer 5
#endif
	}
}

// Initialise a SPI clock
void EnableSpiClock(unsigned int spiInstanceNumber) noexcept
{
	//TODO the following are for STM32H5. The STM32H7 MCUs use different registers.
	switch (spiInstanceNumber)
	{
	case 1:
		__HAL_RCC_SPI1_CLK_ENABLE();
		MODIFY_REG(RCC->CCIPR3, RCC_CCIPR3_SPI1SEL, LL_RCC_SPI1_CLKSOURCE_PLL1Q);
		break;

	case 2:
		__HAL_RCC_SPI2_CLK_ENABLE();
		MODIFY_REG(RCC->CCIPR3, RCC_CCIPR3_SPI2SEL, LL_RCC_SPI2_CLKSOURCE_PLL1Q);
		break;

	case 3:
		__HAL_RCC_SPI3_CLK_ENABLE();
		MODIFY_REG(RCC->CCIPR3, RCC_CCIPR3_SPI3SEL, LL_RCC_SPI3_CLKSOURCE_PLL1Q);
		break;

	case 4:
		__HAL_RCC_SPI4_CLK_ENABLE();
		// CAUTION! SPI4 can't take its clock from PLL1 so we need to use a different clock.
		// For example, we could initialise PLL2 (see Startup.cpp), enable its Q output, and use the following.
		MODIFY_REG(RCC->CCIPR3, RCC_CCIPR3_SPI4SEL, LL_RCC_SPI4_CLKSOURCE_PLL2Q);
		break;

#if defined(SPI5_BASE)
	case 5:
		__HAL_RCC_SPI5_CLK_ENABLE();
		//TODO select the SPI kernel clock
		break;
#endif
	}
}

#endif

#if SAME5x || SAMC21

void EnableTccClock(unsigned int tccNumber, unsigned int gclkNum) noexcept
{
	static constexpr uint8_t TccClockIDs[] =
	{
		TCC0_GCLK_ID, TCC1_GCLK_ID, TCC2_GCLK_ID,
#if SAME5x
		TCC3_GCLK_ID, TCC4_GCLK_ID
#endif
	};

	hri_gclk_write_PCHCTRL_reg(GCLK, TccClockIDs[tccNumber], GCLK_PCHCTRL_GEN(gclkNum) | GCLK_PCHCTRL_CHEN);

	switch (tccNumber)
	{
#if SAME5x
	case 0:	MCLK->APBBMASK.reg |= MCLK_APBBMASK_TCC0; break;
	case 1:	MCLK->APBBMASK.reg |= MCLK_APBBMASK_TCC1; break;
	case 2:	MCLK->APBCMASK.reg |= MCLK_APBCMASK_TCC2; break;
	case 3:	MCLK->APBCMASK.reg |= MCLK_APBCMASK_TCC3; break;
	case 4:	MCLK->APBDMASK.reg |= MCLK_APBDMASK_TCC4; break;
#elif SAMC21
	case 0:	MCLK->APBCMASK.reg |= MCLK_APBCMASK_TCC0; break;
	case 1:	MCLK->APBCMASK.reg |= MCLK_APBCMASK_TCC1; break;
	case 2:	MCLK->APBCMASK.reg |= MCLK_APBCMASK_TCC2; break;
#else
# error Unsupported processor
#endif
	}
}

#endif

// Get the analog input channel that a pin uses
AdcInput PinToAdcChannel(Pin p) noexcept
{
	const PinDescriptionBase * const pinDesc = AppGetPinDescription(p);
	return (pinDesc == nullptr) ? AdcInput::none : pinDesc->adc;
}

#if SAMC21

// Get the SDADC channel that a pin uses
AnalogChannelNumber PinToSdAdcChannel(Pin p) noexcept
{
	const PinDescriptionBase * const pinDesc = AppGetPinDescription(p);
	return (pinDesc == nullptr) ? AdcInput::none : pinDesc->sdadc;
}

#endif

// Core random number generator
extern "C" uint32_t random32() noexcept
{
#ifdef RTOS
	TaskCriticalSectionLocker lock;		// two tasks must never read the same TRNG word
#endif

#if SAME5x

	// Use the true random number generator peripheral
	while (!hri_trng_get_INTFLAG_reg(TRNG, TRNG_INTFLAG_DATARDY)) { }		// Wait until data ready
	return hri_trng_read_DATA_reg(TRNG);

#elif SAME70

	while (!(TRNG->TRNG_ISR & TRNG_ISR_DATRDY)) {}
	return TRNG->TRNG_ODATA;

#elif STM32

	uint32_t val;
	while (!(RNG->SR & RNG_SR_DRDY) || (val = RNG->DR) == 0) { }
	return val;

#else		// processor doesn't have a true random number generator

	static bool isInitialised = false;
	static unsigned int seed;

	if (!isInitialised)
	{
		seed = SysTick->VAL;
		isInitialised = true;
	}

	extern int rand_r (unsigned *__seed) noexcept;
	return rand_r(&seed);

#endif
}

#if RPXXXX
# if SUPPORT_CAN
extern void DisableCanCore1Processing() noexcept;
extern void EnableCanCore1Processing() noexcept;
# endif

void DisableCore1Processing() noexcept
{
# if SUPPORT_CAN
	DisableCanCore1Processing();
# endif
}

void EnableCore1Processing() noexcept
{
# if SUPPORT_CAN
	EnableCanCore1Processing();
# endif
}
#endif

// End
