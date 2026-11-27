#pragma once

#include <MagneticFluxDensityDataRawAK09940A.h>
#include <SPI.h>
#include <common_output.h>

#include <array>
#include <cstdint>

class AK09940A final {
	constexpr static auto retries = 5;
	inline static std::uint8_t N = 0;

   public:
	constexpr static std::uint32_t drdy_poll_count = 200;  // tries until DRDY, then error_value
	std::uint8_t n = N++;

	static std::int32_t get_scale_factor() { return 100'000'000; }

   private:
	SPIClass* spi;

   public:
	std::uint8_t const cs_pin;

   private:
	bool const continuous;

	// registers
	constexpr static std::uint8_t CNTL4 = 0x33;   // SRST bit (D0)
	constexpr static std::uint8_t I2CDIS = 0x36;  // lock out I²C
	constexpr static std::uint8_t CNTL3 = 0x32;   // MODE[4:0]
	constexpr static std::uint8_t CNTL2 = 0x31;   // TEMP
	constexpr static std::uint8_t CNTL1 = 0x30;   // MT2
	constexpr static std::uint8_t ST = 0x0F;      // DRDY flag
	constexpr static std::uint8_t ST2 = 0x1B;     // ST2
	constexpr static std::uint8_t HXL = 0x11;     // mag data read start
	constexpr static std::uint8_t WHO_AM_I1_ADDR = 0x00;
	constexpr static std::uint8_t WHO_AM_I2_ADDR = 0x01;

	// defined values
	constexpr static std::uint8_t EXPECTED_WIA1 = 0x48;  // Company ID ("AKM")
	constexpr static std::uint8_t EXPECTED_WIA2 = 0xA3;  // Device ID (AK09940A)

   public:
	constexpr static std::uint8_t ST1 = 0x10;  // ST1, start of the measurement burst

	AK09940A(SPIClass* spi, std::uint8_t const cs_pin, bool const continuous = true) : spi(spi), cs_pin(cs_pin), continuous(continuous) {}

	void begin() {
		pinMode(cs_pin, OUTPUT);
		digitalWrite(cs_pin, HIGH);

		if (!power_down()) return;

		// disable I2C
		common::print_loc('\'', "AK09940A ", n, '\'', " disable I2C...");
		spiWrite(I2CDIS, 0b0001'1011);
		delayMicroseconds(200);
		common::println("Done!");

		// do soft reset
		common::print_loc('\'', "AK09940A ", n, '\'', " do soft reset...");
		spiWrite(CNTL4, 0b0000'0001);  // SRST = 1 → soft reset
		delayMicroseconds(2000);       // > 100 µs Twait
		while (spiRead(CNTL4) & 0b0000'0001) {
			common::print("Error! Waiting on soft reset to complete...");
			delay(100);
		}
		common::println("Done!");

		// check sensor
		if (!check_company_device_id()) return;
		if (!check_company_device_id()) return;
		if (!check_company_device_id()) return;

		if (!power_down()) return;

		// enable temperature sensor
		common::print_loc('\'', "AK09940A ", n, '\'', " enable temperature sensor...");
		spiWrite(CNTL2, 0b0100'0000);
		delayMicroseconds(200);
		common::println("Done!");

		if (continuous) {
			// disable ultra low power drive setting and data ready output
			common::print_loc('\'', "AK09940A ", n, '\'', " disable Ultra low power drive setting and data ready output...");
			std::uint8_t const cntl1 = spiRead(CNTL1);
			spiWrite(CNTL1, cntl1 & 0b0100'0000);  // dont change up reserved RSV28 bit.
			delayMicroseconds(200);
			common::println("Done!");

			// set continuous mode to 100Hz and low noise drive 2
			common::print_loc('\'', "AK09940A ", n, '\'', " set continuous mode to 100Hz and low noise drive 2...");
			spiWrite(CNTL3, 0b0110'1000);
			delayMicroseconds(200);
			common::println("Done!");
		} else {
			// disable ultra low power drive setting and external trigger pulse input
			common::print_loc('\'', "AK09940A ", n, '\'', " disable Ultra low power drive setting and external trigger pulse input...");
			std::uint8_t const cntl1 = spiRead(CNTL1);
			spiWrite(CNTL1, (cntl1 & 0b0100'0000) | 0b0010'0000);  // dont change up reserved RSV28 bit.
			delayMicroseconds(200);
			common::println("Done!");

			// set external trigger mode and low noise drive 2
			common::print_loc('\'', "AK09940A ", n, '\'', " set external trigger mode and low noise drive 2...");
			spiWrite(CNTL3, 0b0111'1000);
			delayMicroseconds(300);
			common::println("Done!");
		}

		common::println_loc('\'', "AK09940A ", n, '\'', " Ready!");
	}

	void start_measurement() const {
		if (continuous) {
			// nothing to do
		}
	}

	// one burst: [address ST1|0x80][ST1][HXL HXM HXH][HYL HYM HYH][HZL HZM HZH][TMPS][ST2], CS low for all 13 bytes
	constexpr static MagneticFluxDensityDataRawAK09940A error_value{.bytes = {255, 255, 255, 255, 255, 255, 255}};

	// a burst with DRDY set -> measurement, error_value on invalid (INV) or skipped (DOR) data
	[[nodiscard]] static MagneticFluxDensityDataRawAK09940A decode(std::array<std::uint8_t, 13> const& burst) {
		auto const [address, st1, hxl, hxm, hxh, hyl, hym, hyh, hzl, hzm, hzh, tmps, st2] = burst;

		if (st2 & 0b0000'0010) return error_value;  // INV: data invalid
		if (st2 & 0b0000'0001) return error_value;  // DOR: data skipped / overrun

		double const temp = 30.0 - static_cast<std::int8_t>(tmps) / 1.7;
		static_cast<void>(temp);

		std::uint32_t const x_raw = (static_cast<std::uint32_t>(hxh & 0x03) << 16) | (static_cast<std::uint32_t>(hxm) << 8) | static_cast<std::uint32_t>(hxl);
		std::uint32_t const y_raw = (static_cast<std::uint32_t>(hyh & 0x03) << 16) | (static_cast<std::uint32_t>(hym) << 8) | static_cast<std::uint32_t>(hyl);
		std::uint32_t const z_raw = (static_cast<std::uint32_t>(hzh & 0x03) << 16) | (static_cast<std::uint32_t>(hzm) << 8) | static_cast<std::uint32_t>(hzl);

		std::int32_t const hx = static_cast<std::int32_t>(x_raw & 0x20000 ? x_raw - 0x40000 : x_raw);
		std::int32_t const hy = static_cast<std::int32_t>(y_raw & 0x20000 ? y_raw - 0x40000 : y_raw);
		std::int32_t const hz = static_cast<std::int32_t>(z_raw & 0x20000 ? z_raw - 0x40000 : z_raw);

		return MagneticFluxDensityDataRawAK09940A{.x = -hx, .y = -hy, .z = hz};
	}

	// External trigger measurement: the TRG pulse is issued in the main loop; here we wait for Data Ready.
	// One CS-framed burst per try (ST1 is checked in every one), DRDY not set yet: try again 20 us later.
	// Bounded by a timeout so a dead/slow sensor can never hang the whole array.
	[[nodiscard]] MagneticFluxDensityDataRawAK09940A get_measurement() const {
		for (std::uint32_t i = 0; i < drdy_poll_count; ++i) {
			std::array<std::uint8_t, 13> burst{ST1 | 0x80};
			digitalWrite(cs_pin, LOW);
			spi->transfer(burst.data(), burst.size());
			digitalWrite(cs_pin, HIGH);

			if (burst[1] & 0b0000'0001) return decode(burst);  // ST1: DRDY
			delayMicroseconds(20);
		}

		return error_value;
	}

   private:
	void spiWrite(uint8_t const reg, uint8_t const data) const {
		digitalWrite(cs_pin, LOW);
		spi->transfer(reg & 0x7F);  // bit-7 = 0 → write
		spi->transfer(data);
		digitalWrite(cs_pin, HIGH);
	}

	[[nodiscard]] std::uint8_t spiRead(uint8_t const reg) const {
		digitalWrite(cs_pin, LOW);
		spi->transfer(reg | 0x80);  // bit-7 = 1 → read
		std::uint8_t const val = spi->transfer(0x00);
		digitalWrite(cs_pin, HIGH);
		return val;
	}

	[[nodiscard]] bool power_down() const {
		// power down mode
		common::print_loc('\'', "AK09940A ", n, '\'', " switch to power down mode...");

		for (auto i = 0; i < retries; ++i) {
			spiWrite(CNTL3, 0b0000'0000);
			delayMicroseconds(1000);

			if (spiRead(CNTL3) & 0b0001'1111) {
				common::print("Error! Retry...");
				delay(100);
				continue;
			}

			common::println("Done!");
			return true;
		}

		common::println("Abort!");
		return false;
	}

	[[nodiscard]] bool check_company_device_id() const {
		common::print_loc('\'', "AK09940A ", n, '\'', " check company device id...");

		for (auto i = 0; i < retries; ++i) {
			digitalWrite(cs_pin, LOW);
			delayMicroseconds(200);
			spi->transfer(WHO_AM_I1_ADDR | 0x80);
			std::uint8_t wia1 = spi->transfer(0x00);
			std::uint8_t wia2 = spi->transfer(0x00);
			digitalWrite(cs_pin, HIGH);
			delayMicroseconds(200);

			if (wia1 == EXPECTED_WIA1 && wia2 == EXPECTED_WIA2) {
				common::println("Done!");
				return true;
			}

			common::print("Error! WIA1: ", wia1, "/", EXPECTED_WIA1, ", WIA2: ", wia2, "/", EXPECTED_WIA2, "! Retry...");
			delay(100);
		}

		common::println("Abort!");
		return false;
	}
};