#pragma once

#include <Arduino.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <tuple>
#include <utility>

// Reading sensors on several SPIs at the same time, without DMA (STM32, the SPI registers directly).
//
// A Sensor provides
//   begin_burst() const -> std::array<std::uint8_t, n>       selects the sensor (CS low), returns the n bytes to send
//   end_burst(burst) -> std::optional<Value>                 deselects it (CS high), burst holds the answer: the value (also
//                                                            an error value when the sensor gives up), or std::nullopt: the
//                                                            same sensor again
// The protocol (what is sent, what the answer means, when to give up) is the sensor's, here only the bytes are shifted.

// One bus: its SPI registers and its range of sensors [begin, end) (indices into sensors and into data of read_parallel).
// spi: SPIx from the CMSIS header, the same registers as SPIClass::getHandle()->Instance after beginTransaction.
template <typename Sensor>
struct ParallelSpiBus {
	using Burst = decltype(std::declval<Sensor const&>().begin_burst());

	SPI_TypeDef* const spi;
	std::size_t const begin;
	std::size_t const end;
	std::size_t next = begin;  // sensor that is read now
	Burst burst{};
};

// Reads every sensor once over all buses at the same time, in rounds: in every round each bus that still has sensors reads one
// burst from its sensor next, all buses at once. Takes as long as the bus with the most sensors instead of all of them one after
// another. Every bus must be set up already (SPIClass::beginTransaction: clock, mode, enabled).
//
// The SPI registers used:
//   DR    data register: writing it starts sending that byte, reading it gives the byte that came back meanwhile
//   TXE   (SR) transmit buffer empty: DR takes the next byte
//   RXNE  (SR) receive buffer not empty: a received byte waits in DR
//   BSY   (SR) busy: still shifting bits
// SPI is full duplex, every byte sent brings one byte back: burst holds what is sent and is overwritten byte by byte with what
// comes back.
template <typename Sensor, std::size_t B, std::size_t N, typename Value>
void read_parallel(std::array<ParallelSpiBus<Sensor>, B>& buses, std::array<Sensor*, N> const& sensors, std::array<Value, N>& data) {
	constexpr std::size_t burst_size = std::tuple_size_v<typename ParallelSpiBus<Sensor>::Burst>;

	for (auto& bus : buses) bus.next = bus.begin;

	auto const active = [](ParallelSpiBus<Sensor> const& bus) { return bus.next < bus.end; };

	while (std::ranges::any_of(buses, active)) {  // one round
		// 1. select: on every active bus the sensor next, it gives the bytes to send
		for (auto& bus : buses) {
			if (!active(bus)) continue;
			bus.burst = sensors[bus.next]->begin_burst();
		}

		// 2. the bytes, all buses per byte: a) byte k into the data register of every bus (the register accesses take
		// nanoseconds, a byte ~3 us at 2.63 MHz, so the buses shift at the same time), b) then the answer k of every bus.
		// Not pipelined (byte k+1 only after byte k came back): with two bytes in flight an interrupt (USB) longer than one byte
		// lets a received byte get lost (overrun), then the last RXNE never comes and the loop hangs. With one byte in flight
		// the bus just pauses (the master clocks only what is in DR), the answer waits in DR.
		for (std::size_t k = 0; k < burst_size; ++k) {
			for (auto& bus : buses) {  // a) send byte k
				if (!active(bus)) continue;
				while (!(bus.spi->SR & SPI_SR_TXE)) {
				}
				*reinterpret_cast<std::uint8_t volatile*>(&bus.spi->DR) = bus.burst[k];  // 8 bit access: exactly one byte
			}
			for (auto& bus : buses) {  // b) receive byte k: the answer to the byte just sent
				if (!active(bus)) continue;
				while (!(bus.spi->SR & SPI_SR_RXNE)) {
				}
				bus.burst[k] = static_cast<std::uint8_t>(bus.spi->DR);
			}
		}

		// 3. finish: deselect, the sensor checks its answer
		for (auto& bus : buses) {
			if (!active(bus)) continue;
			while (bus.spi->SR & SPI_SR_BSY) {
			}  // last bit shifted out before CS goes high, or the sensor would abort the burst

			if (auto const value = sensors[bus.next]->end_burst(bus.burst)) {
				data[bus.next] = *value;
				++bus.next;  // on to the next sensor of this bus
			}  // else not measured yet: the same sensor again in the next round
		}
	}
}
