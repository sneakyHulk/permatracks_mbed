#pragma once

#include <Arduino.h>
#include <WireMessages.h>
#include <common_error.h>
#include <common_parser.h>
#include <wait_for.h>

#include <cstdint>
#include <expected>

// Host time from the USB start of frames (STM32F4, OTG_FS: full speed, one SOF per 1 ms frame), synced with SofSyncWireMessage
// from the host. The same interface and sync as UsbSofClock (usb_sof.h, STM32H7), with the timers of the F4.
//
// sub-ms : TIM2 (32 bit) runs free on the timer clock and captures its count on every SOF: its internal trigger ITR1 is remapped to
//          the OTG_FS SOF (TIM2->OR ITR1_RMP = 10, RM0090 TIM2 option register; HAL: TIM_TIM2_USBFS_SOF), IC1 <- TRC (= ITR1).
//          TIM2->CNT - TIM2->CCR1 = ticks since the last SOF, in hardware, no interrupt.
// ms     : exact USB frames since the synced frame. DSTS holds the exact 11-bit frame number of the last SOF (straight from the
//          SOF packet), but wraps every 2048 frames (2.048 s); millis() says in which 2048-frame block we are (it only has to be
//          right within +-1023 ms, it drifts with the crystal but is pulled back to DSTS on every call, see since_anchor()).
// After a sync now() = host time of that frame + (frames since that frame + time since the last SOF) * frame length,
// without a sync it counts from 0 (= ns since begin()).
struct UsbSofClockF4 {
	std::uint64_t base_ns = 0;                   // host ns at the start of the anchor frame
	mutable std::uint32_t base_ms = 0;           // millis() of the anchor frame (pulled back to DSTS in since_anchor())
	std::uint16_t base_f11 = 0;                  // 11-bit USB frame number of the anchor frame
	std::uint32_t ps_per_frame = 1'000'000'000;  // length of one USB frame in host time (ps), nominal 1 ms until synced
	std::uint32_t ticks_per_sof = 84'000;        // TIM2 ticks per USB frame (SOF to SOF), measured in begin()
	bool running = false;                        // begin() succeeded: TIM2 captures the SOFs

	// call after the USB enumeration (SOFs are flowing)
	//
	// TIM2: PSC = 0 (timer clock, 84 MHz at 168 MHz core: ~12 ns per tick, wraps after ~51 s, only differences are used),
	// SMCR TS = 001 (TRGI = ITR1) with SMS = 000 (no slave mode, ITR1 only feeds TRC), CCMR1 CC1S = 11 (IC1 <- TRC), CC1E.
	// GCCFG SOFOUTEN: the SOF pulse output of the OTG_FS core, set in case TIM2 only gets the pulse with it (RM0090 names it the
	// pulse on the pad; it only reaches PA8 when PA8 is in its alternate function, on the boards PA8 is a GPIO: untouched).
	// Fails without SOFs or when TIM2 does not capture 1 SOF per USB frame over 20 frames (~20 ms).
	[[nodiscard]] std::expected<void, common::Error> begin() {
		constexpr std::uint32_t check_frames = 20;

		USB_OTG_FS->GCCFG |= USB_OTG_GCCFG_SOFOUTEN;

		__HAL_RCC_TIM2_CLK_ENABLE();
		TIM2->CR1 = 0;
		TIM2->PSC = 0;
		TIM2->ARR = 0xFFFFFFFF;
		TIM2->CNT = 0;
		TIM2->OR = TIM_OR_ITR1_RMP_1;                 // ITR1 = OTG_FS SOF
		TIM2->SMCR = TIM_SMCR_TS_0;                   // TS = 001 = ITR1, SMS = 000
		TIM2->CCMR1 = (3u << TIM_CCMR1_CC1S_Pos);     // IC1 <- TRC (the SOF), no filter, no prescaler
		TIM2->CCER = TIM_CCER_CC1E;                   // capture on the rising edge
		TIM2->EGR = TIM_EGR_UG;
		TIM2->SR = 0;
		TIM2->CR1 |= TIM_CR1_CEN;

		// over 20 USB frames (DSTS) TIM2 must capture exactly 20 SOFs (a doublet like on the H7 would give 40), and the captures of
		// the first and the last frame are 20 * ticks_per_sof apart. DSTS and the capture of a SOF are not at exactly the same moment:
		// each capture is read 10 us after its frame number changed (both have it then, the next SOF is ~990 us away).
		std::uint16_t const f0 = wait_for_new_frame();
		if (f0 == no_frame) return std::unexpected(common::Error{"no USB SOF"});
		delayMicroseconds(10);
		std::uint32_t const c0 = TIM2->CCR1;  // capture of frame f0, reading CCR1 clears CC1IF
		std::uint32_t captures = 0;
		for (std::uint32_t const start = millis(); ((usb_frame() - f0) & 0x7FFu) < check_frames;) {
			if (TIM2->SR & TIM_SR_CC1IF) {
				static_cast<void>(TIM2->CCR1);
				++captures;
			}
			if (millis() - start > check_frames + 100) return std::unexpected(common::Error{"no USB SOF"});
		}
		delayMicroseconds(10);
		if (TIM2->SR & TIM_SR_CC1IF) ++captures;  // the capture of the last frame, if it came after the loop
		std::uint32_t const c1 = TIM2->CCR1;      // capture of frame f0 + 20
		if (captures != check_frames) {
			return std::unexpected(common::Error{captures, "TIM2 does not capture 1 SOF per USB frame, code = captures in 20 frames"});
		}

		ticks_per_sof = (c1 - c0) / check_frames;
		anchor(usb_frame());  // without a sync: count from now
		running = true;
		return {};
	}

	// host time in ns, 0 before begin() succeeded (e.g. the first info frames are sent before begin(), with now() in their header)
	[[nodiscard]] std::uint64_t now() const {
		if (!running) return 0;

		// frame number (DSTS) and the TIM2 capture must belong to the same SOF:
		//  - a SOF between the reads changes DSTS or CCR1 -> read again
		//  - DSTS and the capture come from the same SOF, but not at exactly the same moment: right at a SOF the pair can belong
		//    to different frames (1 ms off) -> don't read within ~5 us of a SOF, read again (waits at most ~10 us, ~1 % of the calls).
		//    After a missed SOF (ticks > one frame + guard) the pair is taken as it is: the ticks keep counting the real time.
		std::uint32_t const guard = ticks_per_sof / 200;  // ~5 us
		std::uint32_t frames_since = 0, ticks = 0;
		for (;;) {
			std::uint16_t const f11 = usb_frame();
			std::uint32_t const capture = TIM2->CCR1;
			ticks = TIM2->CNT - capture;
			bool const near_sof = ticks < guard || (ticks + guard > ticks_per_sof && ticks < ticks_per_sof + guard);
			if (near_sof) continue;
			frames_since = since_anchor();
			if (usb_frame() == f11 && TIM2->CCR1 == capture) break;
		}
		std::uint64_t const frames_ps = static_cast<std::uint64_t>(frames_since) * ps_per_frame;
		std::uint64_t const sub_ps = static_cast<std::uint64_t>(ticks) * ps_per_frame / ticks_per_sof;
		return base_ns + (frames_ps + sub_ps) / 1000;
	}

	// waits for a SofSyncWireMessage from the host (other messages are dropped) and syncs with it
	// without timeout_us it blocks until the message arrives, with it the error says that none arrived in time
	template <typename Header, common::Checksum Crc, typename... Ms>
	std::expected<void, common::Error> sync(common::Parser<Header, Crc, Ms...>& parser, std::uint32_t const timeout_us = 0) {
		auto const received = wait_for<SofSyncWireMessage>(parser, timeout_us);
		if (!received) return std::unexpected(common::Error{"no USB SOF sync from the host"});
		sync(*received);
		return {};
	}

	// host frame message.frame (11 bit) started at host time message.frame_ns, one frame lasts message.ps_per_frame in host time
	void sync(SofSyncWireMessage const& message) {
		anchor(message.frame);
		base_ns = message.frame_ns;
		ps_per_frame = message.ps_per_frame;
	}

	// 11-bit USB frame number of the last SOF (OTG_FS device status register DSTS, FNSOF)
	[[nodiscard]] static std::uint16_t usb_frame() {
		auto const* const device = reinterpret_cast<USB_OTG_DeviceTypeDef const*>(reinterpret_cast<std::uint32_t>(USB_OTG_FS) + USB_OTG_DEVICE_BASE);
		return (device->DSTS >> 8) & 0x7FF;
	}

   private:
	static constexpr std::uint16_t no_frame = 0xFFFF;

	// waits for the next SOF (DSTS changes), returns its frame number, no_frame when none comes within 10 ms
	[[nodiscard]] static std::uint16_t wait_for_new_frame() {
		std::uint32_t const start = millis();
		for (std::uint16_t const f = usb_frame(); usb_frame() == f;) {
			if (millis() - start > 10) return no_frame;
		}
		return usb_frame();
	}

	// anchor = the frame with the 11-bit number f11, at most 2047 frames back (e.g. the host's frame of a sync message)
	void anchor(std::uint16_t const f11) {
		base_ms = millis() - ((usb_frame() - f11) & 0x7FFu);
		base_f11 = f11 & 0x7FF;
	}

	// exact number of frames since the anchor frame: millis() is right within a few ms (it ticks independently of the SOF and
	// drifts with the crystal), DSTS gives the exact frame mod 2048. Pulled back to DSTS when >= 2 off, so the millis() error never
	// adds up to 1024 (that would need ~5 h without a call at 50 ppm). Not at +-1: that is the normal phase between the two.
	[[nodiscard]] std::uint32_t since_anchor() const {
		std::uint32_t const estimate = millis() - base_ms;
		std::int32_t delta = static_cast<std::int32_t>((usb_frame() - (base_f11 + estimate)) & 0x7FFu);  // how far millis() is off, mod 2048 ...
		if (delta >= 1024) delta -= 2048;                                                                // ... signed: -1024 .. +1023
		if (delta >= 2 || delta <= -2) base_ms -= static_cast<std::uint32_t>(delta);
		return estimate + static_cast<std::uint32_t>(delta);
	}
};
