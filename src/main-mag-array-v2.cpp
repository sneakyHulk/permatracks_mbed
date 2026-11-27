// Measuring firmware of mag-array-v2 (STM32F407, 111 x AK09940A, LSM6DSV16X), built like mag-array-v3 (main-mag-array-v3.cpp):
// WireMessages encoded with common::encode, info frames, one clock. The clock is sof_clock (usb_sof_f4.h): host time from the
// USB start of frames like v3 (usb_sof.h), with the timers of the F407, synced by the host. Every time stamp comes from sof_clock.now().
#include <AK09940A.h>
#include <Arduino.h>
#include <LSM6DSV16X.h>
#include <MagneticFluxDensityDataRawAK09940A.h>
#include <ParallelSpi.h>
#include <SPI.h>
#include <Wire.h>
#include <WireMessages.h>
#include <common_parser.h>
#include <usb_sof_f4.h>

#include <algorithm>
#include <array>
#include <boost/crc.hpp>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <variant>

using Crc = boost::crc_16_type;
using MagMessage = MagneticFluxDensityRawWireMessage<111, MagneticFluxDensityDataRawAK09940A>;

// bytes from the host: the NTP time sync responses and pings (everything else is dropped)
static common::Parser<Header, Crc, SofSyncWireMessage, PingRequestWireMessage> host_parser;

// the only clock: host time in ns from the USB SOF (USB frame number + TIM2 capture of the last SOF), see usb_sof_f4.h
static UsbSofClockF4 sof_clock;

// info frame [I][header][text: n][n][crc][I], the text is formatted by Arduino's Print::print, at most 255 characters.
// InfoPrint is a Print: every formatted character arrives in write(), goes on to Serial and into the checksum and length
template <common::Checksum C>
static void send_info(auto const&... args) {
	struct InfoPrint final : Print {
		C crc;
		std::uint8_t size = 0;

		std::size_t write(std::uint8_t const byte) override {
			Serial.write(byte);
			crc.process_byte(byte);
			++size;
			return 1;
		}
	} info;
	Header const header{sof_clock.now()};  // send time, host time (0 before the clock runs)

	Serial.write('I');
	for (auto const byte : std::as_bytes(std::span{&header, 1})) info.write(static_cast<std::uint8_t>(byte));
	info.size = 0;  // the header is in the checksum, but not in the length

	(info.print(args), ...);

	Serial.write(info.size);
	for (std::size_t k = 0; k < common::checksum_size<C>; ++k) Serial.write(static_cast<std::uint8_t>(info.crc.checksum() >> (8 * k)));
	Serial.write('I');
}

// --- IMU: LSM6DSV16X on I2C2 (SDA=PB11, SCL=PB10), address 0x6A ---
static TwoWire i2c2(PB_11, PB_10);
static LSM6DSV16X imu(&i2c2, 0b110'1010);

// --- Magnetometers: 111 AK09940A on SPI1 / SPI2 / SPI3, measuring on the external trigger (PI_7) ---
static SPIClass spi1(PA_7, PA_6, PA_5);
static SPIClass spi2(PB_15, PB_14, PB_13);
static SPIClass spi3(PC_12, PC_11, PC_10);

// clang-format off
static AK09940A ak000(&spi3, PA_9, false);
static AK09940A ak001(&spi3, PA_10,false);
static AK09940A ak002(&spi3, PH_13,false);
static AK09940A ak003(&spi3, PH_14,false);
static AK09940A ak004(&spi3, PH_15,false);
static AK09940A ak005(&spi3, PI_0, false);
static AK09940A ak006(&spi3, PI_3, false);
static AK09940A ak007(&spi3, PI_2, false);
static AK09940A ak008(&spi3, PI_1, false);
static AK09940A ak009(&spi3, PD_7, false);
static AK09940A ak010(&spi3, PD_6, false);
static AK09940A ak011(&spi3, PD_5, false);
static AK09940A ak012(&spi3, PD_4, false);
static AK09940A ak013(&spi3, PD_3, false);
static AK09940A ak014(&spi3, PD_2, false);
static AK09940A ak015(&spi3, PD_1, false);
static AK09940A ak016(&spi3, PD_0, false);
static AK09940A ak017(&spi3, PB_6, false);
static AK09940A ak018(&spi3, PB_5, false);
static AK09940A ak019(&spi3, PG_15,false);
static AK09940A ak020(&spi3, PG_14,false);
static AK09940A ak021(&spi3, PG_13,false);
static AK09940A ak022(&spi3, PG_12,false);
static AK09940A ak023(&spi3, PG_11,false);
static AK09940A ak024(&spi3, PG_10,false);
static AK09940A ak025(&spi3, PG_9, false);
static AK09940A ak026(&spi3, PI_6, false);
static AK09940A ak027(&spi3, PI_5, false);
static AK09940A ak028(&spi3, PI_4, false);
static AK09940A ak029(&spi3, PE_1, false);
static AK09940A ak030(&spi3, PE_0, false);
static AK09940A ak031(&spi3, PB_9, false);
static AK09940A ak032(&spi3, PB_8, false);
static AK09940A ak033(&spi3, PB_7, false);

static AK09940A ak034(&spi1, PF_0, false);
static AK09940A ak035(&spi1, PI_11,false);
static AK09940A ak036(&spi1, PI_10,false);
static AK09940A ak037(&spi1, PI_9, false);
static AK09940A ak038(&spi1, PE_6, false);
static AK09940A ak039(&spi1, PE_5, false);
static AK09940A ak040(&spi1, PE_4, false);
static AK09940A ak041(&spi1, PE_3, false);
static AK09940A ak042(&spi1, PE_2, false);
static AK09940A ak043(&spi1, PF_7, false);
static AK09940A ak044(&spi1, PF_8, false);
static AK09940A ak045(&spi1, PF_6, false);
static AK09940A ak046(&spi1, PF_5, false);
static AK09940A ak047(&spi1, PF_4, false);
static AK09940A ak048(&spi1, PF_3, false);
static AK09940A ak049(&spi1, PF_2, false);
static AK09940A ak050(&spi1, PF_1, false);
static AK09940A ak051(&spi1, PH_2, false);
static AK09940A ak052(&spi1, PA_2, false);
static AK09940A ak053(&spi1, PA_1, false);
static AK09940A ak054(&spi1, PC_3, false);
static AK09940A ak055(&spi1, PC_2, false);
static AK09940A ak056(&spi1, PC_1, false);
static AK09940A ak057(&spi1, PC_0, false);
static AK09940A ak058(&spi1, PF_10,false);
static AK09940A ak059(&spi1, PF_9, false);
static AK09940A ak060(&spi1, PB_0, false);
static AK09940A ak061(&spi1, PC_5, false);
static AK09940A ak062(&spi1, PC_4, false);
static AK09940A ak063(&spi1, PA_4, false);
static AK09940A ak064(&spi1, PA_3, false);
static AK09940A ak065(&spi1, PH_5, false);
static AK09940A ak066(&spi1, PH_4, false);
static AK09940A ak067(&spi1, PH_3, false);
static AK09940A ak068(&spi1, PE_7, false);
static AK09940A ak069(&spi1, PG_1, false);
static AK09940A ak070(&spi1, PG_0, false);
static AK09940A ak071(&spi1, PF_15,false);
static AK09940A ak072(&spi1, PF_14,false);
static AK09940A ak073(&spi1, PF_13,false);
static AK09940A ak074(&spi1, PF_12,false);
static AK09940A ak075(&spi1, PF_11,false);
static AK09940A ak076(&spi1, PB_1, false);

static AK09940A ak077(&spi2, PE_15,false);
static AK09940A ak078(&spi2, PE_14,false);
static AK09940A ak079(&spi2, PE_13,false);
static AK09940A ak080(&spi2, PE_12,false);
static AK09940A ak081(&spi2, PE_11,false);
static AK09940A ak082(&spi2, PE_10,false);
static AK09940A ak083(&spi2, PE_9, false);
static AK09940A ak084(&spi2, PE_8, false);
static AK09940A ak085(&spi2, PC_6, false);
static AK09940A ak086(&spi2, PC_7, false);
static AK09940A ak087(&spi2, PC_8, false);
static AK09940A ak088(&spi2, PC_9, false);
static AK09940A ak089(&spi2, PA_8, false);
static AK09940A ak090(&spi2, PH_11,false);
static AK09940A ak091(&spi2, PH_10,false);
static AK09940A ak092(&spi2, PH_9, false);
static AK09940A ak093(&spi2, PH_6, false);
static AK09940A ak094(&spi2, PG_3, false);
static AK09940A ak095(&spi2, PG_4, false);
static AK09940A ak096(&spi2, PG_5, false);
static AK09940A ak097(&spi2, PH_7, false);
static AK09940A ak098(&spi2, PH_8, false);
static AK09940A ak099(&spi2, PG_6, false);
static AK09940A ak100(&spi2, PG_7, false);
static AK09940A ak101(&spi2, PG_8, false);
static AK09940A ak102(&spi2, PD_9, false);
static AK09940A ak103(&spi2, PD_8, false);
static AK09940A ak104(&spi2, PB_12,false);
static AK09940A ak105(&spi2, PD_11,false);
static AK09940A ak106(&spi2, PD_12,false);
static AK09940A ak107(&spi2, PD_13,false);
static AK09940A ak108(&spi2, PD_14,false);
static AK09940A ak109(&spi2, PD_15,false);
static AK09940A ak110(&spi2, PG_2, false);
// clang-format on

static constexpr auto trigger_pin = PI_7;
static constexpr auto led_pin = PD_10;

// USB serial up, says hello
static void setup_usb(char const* const hello) {
	Serial.begin();
	while (!Serial) {
	}  // wait for the host to open the port
	send_info<Crc>(hello);
	send_info<Crc>("=== BUILD " __DATE__ " " __TIME__ " ===");  // confirms a fresh flash is running
}

// clock: begin, then sync with the host (asks for it until the host sends its SOF sync, host side: data_collection UsbSofSync.h), as v3
static void setup_clock() {
	// until it runs: without it every time stamp is 0 (a sync does not start it)
	for (auto begun = sof_clock.begin(); !begun; begun = sof_clock.begin()) {
		send_info<Crc>("UsbSofClockF4 begin failed: ", begun.error().what(), " (", begun.error().code, "), retry");
		delay(100);
	}
	send_info<Crc>("UsbSofClockF4 running, ", sof_clock.ticks_per_sof, " TIM2 ticks per SOF");

	// ask the host for the sync (SofSyncRequestWireMessage) about once per second until the SofSyncWireMessage arrives
	// (the host measures ~10 s before it answers and ignores the requests meanwhile)
	for (;;) {
		SofSyncRequestWireMessage request{};
		request.timestamp = sof_clock.now();  // send time (not synced yet)
		auto const frame = common::encode<Crc>(request);
		Serial.write(frame.data(), frame.size());

		if (auto const synced = sof_clock.sync(host_parser, 1'000'000); !synced) {
			send_info<Crc>("UsbSofClockF4: ", synced.error().what());
		} else {
			send_info<Crc>("UsbSofClockF4 synced, ", sof_clock.ps_per_frame, " ps per frame");
			break;
		}
	}
}

// LSM6DSV16X: I2C2 up, then the class does the rest: sensor fusion (game rotation, gravity, gyro bias) at 120 Hz into the FIFO
static void setup_imu() {
	i2c2.begin();
	i2c2.setClock(400'000);
	imu.begin_sensor_fusion();
	send_info<Crc>("LSM6DSV16X running, sensor fusion 120 Hz");
}

// time of the last trigger pulse (host time): the AK09940A measure from there on (falling edge)
static std::uint64_t trigger_time = 0;
static std::uint32_t trigger_us = 0;  // micros() of the last trigger pulse
// Trigger period: the next trigger comes when the measurement of the last one is done. Datasheet, Low noise drive 2 (MT = 011):
// time for measurement TSM max 3.1 ms, trigger low time tTRIGL min 3.1 ms. 50 us more for the micros() resolution and the pulse.
static constexpr std::uint32_t trigger_period_us = 3150;

// one trigger pulse on PI_7 (datasheet tTRIGH: high >= 3 us, 4 us here): every AK09940A starts one measurement on the falling edge
static void trigger() {
	digitalWrite(trigger_pin, HIGH);
	delayMicroseconds(4);
	digitalWrite(trigger_pin, LOW);
	trigger_time = sof_clock.now();
	trigger_us = micros();
}

// SPIs, every AK09940A, then the first trigger: measuring from the end of this on
static void setup_sensors() {
	pinMode(trigger_pin, OUTPUT);
	digitalWrite(trigger_pin, LOW);

	spi1.beginTransaction(SPISettings(3'000'000, BitOrder::MSBFIRST, SPI_MODE3));
	spi2.beginTransaction(SPISettings(3'000'000, BitOrder::MSBFIRST, SPI_MODE3));
	spi3.beginTransaction(SPISettings(3'000'000, BitOrder::MSBFIRST, SPI_MODE3));

	ak000.begin();
	ak001.begin();
	ak002.begin();
	ak003.begin();
	ak004.begin();
	ak005.begin();
	ak006.begin();
	ak007.begin();
	ak008.begin();
	ak009.begin();
	ak010.begin();
	ak011.begin();
	ak012.begin();
	ak013.begin();
	ak014.begin();
	ak015.begin();
	ak016.begin();
	ak017.begin();
	ak018.begin();
	ak019.begin();
	ak020.begin();
	ak021.begin();
	ak022.begin();
	ak023.begin();
	ak024.begin();
	ak025.begin();
	ak026.begin();
	ak027.begin();
	ak028.begin();
	ak029.begin();
	ak030.begin();
	ak031.begin();
	ak032.begin();
	ak033.begin();

	ak034.begin();
	ak035.begin();
	ak036.begin();
	ak037.begin();
	ak038.begin();
	ak039.begin();
	ak040.begin();
	ak041.begin();
	ak042.begin();
	ak043.begin();
	ak044.begin();
	ak045.begin();
	ak046.begin();
	ak047.begin();
	ak048.begin();
	ak049.begin();
	ak050.begin();
	ak051.begin();
	ak052.begin();
	ak053.begin();
	ak054.begin();
	ak055.begin();
	ak056.begin();
	ak057.begin();
	ak058.begin();
	ak059.begin();
	ak060.begin();
	ak061.begin();
	ak062.begin();
	ak063.begin();
	ak064.begin();
	ak065.begin();
	ak066.begin();
	ak067.begin();
	ak068.begin();
	ak069.begin();
	ak070.begin();
	ak071.begin();
	ak072.begin();
	ak073.begin();
	ak074.begin();
	ak075.begin();
	ak076.begin();

	ak077.begin();
	ak078.begin();
	ak079.begin();
	ak080.begin();
	ak081.begin();
	ak082.begin();
	ak083.begin();
	ak084.begin();
	ak085.begin();
	ak086.begin();
	ak087.begin();
	ak088.begin();
	ak089.begin();
	ak090.begin();
	ak091.begin();
	ak092.begin();
	ak093.begin();
	ak094.begin();
	ak095.begin();
	ak096.begin();
	ak097.begin();
	ak098.begin();
	ak099.begin();
	ak100.begin();
	ak101.begin();
	ak102.begin();
	ak103.begin();
	ak104.begin();
	ak105.begin();
	ak106.begin();
	ak107.begin();
	ak108.begin();
	ak109.begin();
	ak110.begin();

	trigger();
}

// --- reading the three SPIs at the same time, without DMA (read_parallel, ParallelSpi.h) ---
// The sensors in message order: ak000..ak033 on SPI3, ak034..ak076 on SPI1, ak077..ak110 on SPI2.
static std::array<AK09940A*, 111> const sensors{&ak000, &ak001, &ak002, &ak003, &ak004, &ak005, &ak006, &ak007, &ak008, &ak009, &ak010, &ak011, &ak012, &ak013, &ak014, &ak015, &ak016, &ak017, &ak018, &ak019, &ak020, &ak021, &ak022, &ak023,
    &ak024, &ak025, &ak026, &ak027, &ak028, &ak029, &ak030, &ak031, &ak032, &ak033, &ak034, &ak035, &ak036, &ak037, &ak038, &ak039, &ak040, &ak041, &ak042, &ak043, &ak044, &ak045, &ak046, &ak047, &ak048, &ak049, &ak050, &ak051, &ak052,
    &ak053, &ak054, &ak055, &ak056, &ak057, &ak058, &ak059, &ak060, &ak061, &ak062, &ak063, &ak064, &ak065, &ak066, &ak067, &ak068, &ak069, &ak070, &ak071, &ak072, &ak073, &ak074, &ak075, &ak076, &ak077, &ak078, &ak079, &ak080, &ak081,
    &ak082, &ak083, &ak084, &ak085, &ak086, &ak087, &ak088, &ak089, &ak090, &ak091, &ak092, &ak093, &ak094, &ak095, &ak096, &ak097, &ak098, &ak099, &ak100, &ak101, &ak102, &ak103, &ak104, &ak105, &ak106, &ak107, &ak108, &ak109, &ak110};

// the three buses with their ranges of sensors (ParallelSpi.h)
static std::array<ParallelSpiBus<AK09940A>, 3> buses{{
    {.spi = SPI3, .begin = 0, .end = 34},
    {.spi = SPI1, .begin = 34, .end = 77},
    {.spi = SPI2, .begin = 77, .end = 111},
}};

// Binary output for common::Parser on the host: one MagMessage per trigger, then every sensor fusion value of the IMU FIFO.
// header timestamp: host time in ns (sof_clock) when measured.
//
// Reading overlaps measuring: when a measurement is done (trigger_period_us after its trigger) the next trigger comes right away and
// the done one is read while the next is measured. Datasheet 9.4.3.3: during a measurement the data registers keep the previous
// data, so it can be read then. It must be read before the next measurement ends (3.1 ms, reading the 111 sensors on three SPIs takes ~2 ms),
// otherwise the next one is skipped (DOR, datasheet 9.4.3.4), nothing breaks. Sending, the IMU and drain_host fit in the same period;
// if they take longer, the next trigger only comes later.
//
// Once per second an info frame says if that holds: the MagMessages of that second, when reading was done after the trigger (mean,
// max: must stay below the 3.1 ms of the next measurement) and how many values were error values (DOR/INV/no DRDY: data lost).
struct ReadStatistics {
	std::uint32_t start_us = 0;  // micros() at the start of this second
	std::uint32_t frames = 0;
	std::uint32_t read_done_us_sum = 0;
	std::uint32_t read_done_us_max = 0;
	std::uint32_t errors = 0;
};
static ReadStatistics statistics;

static void loop_frames() {
	while (micros() - trigger_us < trigger_period_us) {
	}  // the measurement of the last trigger is done

	{  // [M][measurement time][scale][111 x MagneticFluxDensityDataRawAK09940A][crc16][M], B[T] = datapoint / scale
		MagMessage message{};
		message.timestamp = trigger_time;              // measured on the last trigger, host time
		message.scale = AK09940A::get_scale_factor();  // LSB per T

		trigger();  // the next measurement runs while this one is read and sent, the IMU is read and the host is drained

		read_parallel(buses, sensors, message.data);  // the measurement before this trigger, each sensor checks its DRDY
		std::uint32_t const read_done_us = micros() - trigger_us;

		auto const frame = common::encode<Crc>(message);
		Serial.write(frame.data(), frame.size());

		++statistics.frames;
		statistics.read_done_us_sum += read_done_us;
		statistics.read_done_us_max = std::max(statistics.read_done_us_max, read_done_us);
		statistics.errors += std::ranges::count_if(message.data, [](MagneticFluxDensityDataRawAK09940A const& value) { return std::ranges::all_of(value.bytes, [](std::uint8_t const byte) { return byte == 255; }); });

		if (micros() - statistics.start_us >= 1'000'000) {
			send_info<Crc>(statistics.frames, " MagMessages/s, read done after the trigger: mean ", statistics.read_done_us_sum / statistics.frames, " us, max ", statistics.read_done_us_max, " us, error values ",
			    statistics.errors, " of ", statistics.frames * sensors.size());
			statistics = {.start_us = micros()};
		}
	}

	// [Q] / [V] / [B][time read from the FIFO][data][crc16][Q] / [V] / [B]: every sensor fusion value in the LSM6DSV16X FIFO
	for (auto n = imu.start_measurement_fifo(); n > 0; --n) {  // FIFO fill level: 0 = nothing to do this loop
		auto const value = imu.get_measurement_sensor_fusion();
		if (!value) continue;  // an entry of another kind
		if (std::holds_alternative<RotationQuaternion>(*value)) {
			QuaternionWireMessage message{};
			message.timestamp = sof_clock.now();  // when read from the FIFO (it has no time stamps for sensor fusion), host time
			message.data = std::get<RotationQuaternion>(*value);
			auto const frame = common::encode<Crc>(message);
			Serial.write(frame.data(), frame.size());
		} else if (std::holds_alternative<GravityVector>(*value)) {
			GravityWireMessage message{};
			message.timestamp = sof_clock.now();  // when read from the FIFO (it has no time stamps for sensor fusion), host time
			message.data = std::get<GravityVector>(*value);
			auto const frame = common::encode<Crc>(message);
			Serial.write(frame.data(), frame.size());
		} else if (std::holds_alternative<GyroBiasVector>(*value)) {
			GyroBiasWireMessage message{};
			message.timestamp = sof_clock.now();  // when read from the FIFO (it has no time stamps for sensor fusion), host time
			message.data = std::get<GyroBiasVector>(*value);
			auto const frame = common::encode<Crc>(message);
			Serial.write(frame.data(), frame.size());
		}
	}
}

// reads what the host sends after the start (all of it, so the USB receive buffer never fills up):
// a SOF sync re-syncs the clock, a ping is answered right away with sof_clock.now() (the host checks that it lies between its send
// and receive time), everything else is dropped
static void drain_host() {
	while (Serial.available() > 0) {
		std::uint8_t const data = static_cast<std::uint8_t>(Serial.read());
		for (auto result = host_parser.parse(std::span{&data, 1}); result; result = host_parser.parse()) {
			if (auto const* const sync = std::get_if<SofSyncWireMessage>(&*result)) {
				sof_clock.sync(*sync);
				send_info<Crc>("UsbSofClockF4 re-synced, ", sof_clock.ps_per_frame, " ps per frame");
			} else if (auto const* const ping = std::get_if<PingRequestWireMessage>(&*result)) {
				PingResponseWireMessage response{};
				response.time_ns = sof_clock.now();
				response.t0 = ping->timestamp;
				response.timestamp = sof_clock.now();  // send time, host time
				auto const frame = common::encode<Crc>(response);
				Serial.write(frame.data(), frame.size());
			}
		}
	}
}

static bool led_state = LOW;

void setup() {
	{  // turn led on
		pinMode(led_pin, OUTPUT);
		digitalWrite(led_pin, led_state);
	}

	setup_usb("Hello over USB");
	setup_imu();
	setup_clock();
	setup_sensors();
}

void loop() {
	digitalWrite(led_pin, led_state = !led_state);  // blinks with every MagMessage

	loop_frames();
	drain_host();
}
