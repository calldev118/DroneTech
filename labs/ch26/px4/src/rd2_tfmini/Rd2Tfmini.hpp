/*
 * Rd2Tfmini.hpp - RD-2's driver for the Benewake TFmini-S LiDAR (Chapter 26).
 *
 * Reads the sensor's 9-byte frames from a serial port, checks them with
 * rd2::TfParser and publishes distance_sensor through PX4Rangefinder.
 *   rd2_tfmini start -d /dev/ttyS3     (on a flight controller)
 *   rd2_tfmini start -d /dev/pts/5     (in SITL, fed by labs/ch26/sim/tfmini_pty.py)
 */
#pragma once

#include <drivers/drv_hrt.h>
#include <drivers/drv_sensor.h>
#include <lib/drivers/device/Device.hpp>
#include <lib/drivers/rangefinder/PX4Rangefinder.hpp>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/Serial.hpp>
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include "cpu_time.hpp"
#include "tf_frame.hpp"

using namespace time_literals;

class Rd2Tfmini : public ModuleBase, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;

	explicit Rd2Tfmini(const char *port);
	~Rd2Tfmini() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();
	int print_status() override;

private:
	void Run() override;

	static constexpr uint16_t MIN_STRENGTH = 100;   // TFmini-S: weaker returns are unreliable
	static constexpr float MAX_RANGE_M = 12.0f;     // TFmini-S indoor range (datasheet)

	char _port[32] {};
	device::Serial _uart;
	rd2::TfParser _parser;
	PX4Rangefinder _rangefinder;

	uint32_t _bytes{0};         // bytes read from the port
	uint32_t _weak{0};          // frames with strength below MIN_STRENGTH
	uint32_t _published{0};     // distance_sensor messages published
	rd2::CpuTime _cpu;          // real CPU time per Run()

	perf_counter_t _cycle_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
};
