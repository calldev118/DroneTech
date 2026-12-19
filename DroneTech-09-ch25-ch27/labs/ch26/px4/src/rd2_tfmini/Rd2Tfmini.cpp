/*
 * Rd2Tfmini.cpp - RD-2's driver for the Benewake TFmini-S LiDAR (Chapter 26).
 */
#include "Rd2Tfmini.hpp"

#include <px4_platform_common/getopt.h>
#include <stdlib.h>
#include <string.h>

ModuleBase::Descriptor Rd2Tfmini::desc{task_spawn, custom_command, print_usage};

Rd2Tfmini::Rd2Tfmini(const char *port) :
	ScheduledWorkItem(MODULE_NAME, px4::serial_port_to_wq(port)),
	_uart(port, 115200),
	_rangefinder(0, distance_sensor_s::ROTATION_DOWNWARD_FACING)
{
	strncpy(_port, port, sizeof(_port) - 1);

	// a device ID tells this sensor apart from any other rangefinder (SIH has one)
	device::Device::DeviceId id{};
	id.devid_s.devtype = DRV_DIST_DEVTYPE_TFMINI;
	id.devid_s.bus_type = device::Device::DeviceBusType_SERIAL;
	id.devid_s.bus = 7;   // marks "RD-2's own driver" in the logs

	_rangefinder.set_device_id(id.devid);
	_rangefinder.set_rangefinder_type(distance_sensor_s::MAV_DISTANCE_SENSOR_LASER);
	_rangefinder.set_min_distance(0.1f);
	_rangefinder.set_max_distance(MAX_RANGE_M);
	_rangefinder.set_fov(0.035f);   // 2 degrees
}

Rd2Tfmini::~Rd2Tfmini()
{
	ScheduleClear();
	_uart.close();
	perf_free(_cycle_perf);
}

bool Rd2Tfmini::init()
{
	if (!_uart.open()) {
		PX4_ERR("cannot open %s", _port);
		return false;
	}

	// frames arrive every 10 ms; reading every 5 ms keeps the delay under one frame
	ScheduleOnInterval(5_ms);
	return true;
}

void Rd2Tfmini::Run()
{
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup(desc);
		return;
	}

	perf_begin(_cycle_perf);
	_cpu.begin();
	const hrt_abstime now = hrt_absolute_time();

	uint8_t buf[64];
	ssize_t n;

	while ((n = _uart.read(buf, sizeof(buf))) > 0) {
		_bytes += n;

		for (ssize_t i = 0; i < n; i++) {
			rd2::TfReading r;

			if (!_parser.feed(buf[i], r)) {
				continue;
			}

			if (r.strength < MIN_STRENGTH || r.dist_cm >= 65500) {
				_weak++;   // publish "no valid distance" with quality 0
				_rangefinder.update(now, MAX_RANGE_M + 1.0f, 0);

			} else {
				_rangefinder.update(now, r.dist_cm / 100.f, 100);
			}

			_published++;
		}
	}

	_cpu.end();
	perf_end(_cycle_perf);
}

int Rd2Tfmini::task_spawn(int argc, char *argv[])
{
	int myoptind = 1;
	int ch;
	const char *myoptarg = nullptr;
	const char *port = nullptr;

	while ((ch = px4_getopt(argc, argv, "d:", &myoptind, &myoptarg)) != EOF) {
		if (ch == 'd') {
			port = myoptarg;
		}
	}

	if (port == nullptr) {
		print_usage("give the serial port with -d");
		return PX4_ERROR;
	}

	Rd2Tfmini *instance = new Rd2Tfmini(port);

	if (instance && instance->init()) {
		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;
		return PX4_OK;
	}

	delete instance;
	desc.object.store(nullptr);
	desc.task_id = -1;
	return PX4_ERROR;
}

int Rd2Tfmini::print_status()
{
	PX4_INFO("port %s, distance_sensor instance %d", _port,
		 _rangefinder.get_instance());
	PX4_INFO("frames good %lu, checksum failures %lu, bytes skipped %lu",
		 (unsigned long)_parser.good, (unsigned long)_parser.bad_checksum,
		 (unsigned long)_parser.skipped);
	PX4_INFO("bytes %lu, weak or out of range %lu, published %lu",
		 (unsigned long)_bytes, (unsigned long)_weak, (unsigned long)_published);
	PX4_INFO("CPU per run: %.2f us average, %.2f us max, %llu runs", _cpu.avg_us(),
		 _cpu.max_us(), (unsigned long long)_cpu.runs);
	perf_print_counter(_cycle_perf);
	return 0;
}

int Rd2Tfmini::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int Rd2Tfmini::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
RD-2's driver for the Benewake TFmini-S LiDAR (book Chapter 26): 9-byte frames
at 115200 baud, checksum checked with a sliding window, published as distance_sensor.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("rd2_tfmini", "driver");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_PARAM_STRING('d', nullptr, "<file:dev>", "Serial port", false);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

extern "C" __EXPORT int rd2_tfmini_main(int argc, char *argv[])
{
	return ModuleBase::main(Rd2Tfmini::desc, argc, argv);
}
