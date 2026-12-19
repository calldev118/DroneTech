/*
 * Rd2Watch.cpp - RD-2's watch module (Chapter 26).
 */
#include "Rd2Watch.hpp"

#include <math.h>

ModuleBase::Descriptor Rd2Watch::desc{task_spawn, custom_command, print_usage};

static constexpr int DISAGREE_CYCLES = 20;   // 20 x 50 ms = 1 s before flagging

Rd2Watch::Rd2Watch() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default)
{
}

Rd2Watch::~Rd2Watch()
{
	perf_free(_cycle_perf);
}

// Distance to the ground measured by RD-2's LiDAR, corrected for tilt; NaN if none.
float Rd2Watch::range_vertical(const hrt_abstime now)
{
	for (int i = 0; i < _dist_subs.size(); i++) {
		distance_sensor_s d;

		if (!_dist_subs[i].update(&d)) {
			continue;
		}

		// rd2_tfmini: device type TFMINI on "bus 7" (SIH has its own sensor)
		const bool ours = ((d.device_id >> 16) & 0xff) == DRV_DIST_DEVTYPE_TFMINI
				  && ((d.device_id >> 3) & 0x1f) == 7;

		if (ours) {
			_rng = d;
		}
	}

	const bool fresh = _rng.timestamp != 0 && now - _rng.timestamp < 500_ms;
	const bool usable = _rng.signal_quality != 0
			    && _rng.current_distance >= _rng.min_distance
			    && _rng.current_distance <= _rng.max_distance;

	if (!fresh || !usable) {
		_rejects++;
		return NAN;
	}

	// earth-z component of the body z axis: cos(roll) * cos(pitch)
	const float *q = _att.q;
	const float r22 = 1.f - 2.f * (q[1] * q[1] + q[2] * q[2]);
	return _rng.current_distance * r22;
}

void Rd2Watch::Run()
{
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup(desc);
		return;
	}

	perf_begin(_cycle_perf);
	_cpu.begin();

	if (_param_sub.updated()) {
		parameter_update_s pu;
		_param_sub.copy(&pu);
		updateParams();
	}

	_lpos_sub.update(&_lpos);
	_home_sub.update(&_home);
	_att_sub.update(&_att);

	const hrt_abstime now = hrt_absolute_time();
	_out = {};
	_out.rng = NAN;
	_out.rng_err = NAN;

	if (_lpos.xy_valid && _home.valid_lpos) {
		// 1. stop point: distance + reaction + braking (Worked example 25.11)
		const float dx = _lpos.x - _home.x;
		const float dy = _lpos.y - _home.y;
		const float d = sqrtf(dx * dx + dy * dy);
		const float v_out = d > 1.f ? (dx * _lpos.vx + dy * _lpos.vy) / d : 0.f;
		const float v = fmaxf(v_out, 0.f);

		_out.dist_home = d;
		_out.v_out = v_out;
		_out.stop_dist = d + v * _stop_tau.get() + v * v / (2.f * _stop_acc.get());
		_out.margin = _lim_hor.get() - _out.stop_dist;

		if (_out.margin < 0.f) {
			_out.flags |= rd2_watch_s::FLAG_STOP_OVER;
		}
	}

	if (_lpos.z_valid && _home.valid_lpos) {
		// 2. rangefinder against the height above the take-off point
		_out.height = -(_lpos.z - _home.z);
		_out.rng = range_vertical(now);

		if (!PX4_ISFINITE(_out.rng)) {
			_out.flags |= rd2_watch_s::FLAG_RNG_STALE;

		} else if (_out.height < _rng_hmax.get()) {
			_out.rng_err = _out.rng - _out.height;
			const bool big = fabsf(_out.rng_err) > _rng_tol.get();
			_disagree_count = big ? _disagree_count + 1 : 0;

			if (_disagree_count >= DISAGREE_CYCLES) {
				_out.flags |= rd2_watch_s::FLAG_RNG_DISAGREE;
			}
		}
	}

	// one warning per event, re-armed when the condition clears
	const bool stop_over = _out.flags & rd2_watch_s::FLAG_STOP_OVER;
	const bool rng_bad = _out.flags & rd2_watch_s::FLAG_RNG_DISAGREE;

	if (stop_over && !_warned_stop) {
		mavlink_log_critical(&_mavlink_log_pub, "RD2: would stop at %.0f m, limit %.0f m",
				     (double)_out.stop_dist, (double)_lim_hor.get());
	}

	if (rng_bad && !_warned_rng) {
		mavlink_log_critical(&_mavlink_log_pub, "RD2: LiDAR %.1f m, height %.1f m",
				     (double)_out.rng, (double)_out.height);
	}

	_warned_stop = stop_over;
	_warned_rng = rng_bad;

	_out.rng_rejects = _rejects;
	_out.timestamp = hrt_absolute_time();
	_watch_pub.publish(_out);

	_cpu.end();
	perf_end(_cycle_perf);
}

int Rd2Watch::task_spawn(int argc, char *argv[])
{
	Rd2Watch *instance = new Rd2Watch();

	if (instance == nullptr) {
		PX4_ERR("alloc failed");
		return PX4_ERROR;
	}

	desc.object.store(instance);
	desc.task_id = task_id_is_work_queue;
	instance->ScheduleOnInterval(50_ms);   // 20 Hz
	return PX4_OK;
}

int Rd2Watch::print_status()
{
	PX4_INFO("home %.1f m, v_out %.1f m/s, stop %.1f m, margin %.1f m",
		 (double)_out.dist_home, (double)_out.v_out,
		 (double)_out.stop_dist, (double)_out.margin);
	PX4_INFO("LiDAR %.2f m, height %.2f m, flags 0x%x",
		 (double)_out.rng, (double)_out.height, _out.flags);
	PX4_INFO("CPU per run: %.2f us average, %.2f us max, %llu runs", _cpu.avg_us(),
		 _cpu.max_us(), (unsigned long long)_cpu.runs);
	perf_print_counter(_cycle_perf);
	return 0;
}

int Rd2Watch::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int Rd2Watch::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
RD-2's watch (book Chapter 26): predicts where the drone would stop if it braked
now and checks RD-2's LiDAR against the estimated height. Publishes rd2_watch.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("rd2_watch", "template");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

extern "C" __EXPORT int rd2_watch_main(int argc, char *argv[])
{
	return ModuleBase::main(Rd2Watch::desc, argc, argv);
}
