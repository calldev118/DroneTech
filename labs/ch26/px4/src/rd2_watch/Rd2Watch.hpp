/*
 * Rd2Watch.hpp - RD-2's watch module (Chapter 26).
 *
 * Every 50 ms it reads four uORB topics and publishes one of its own, rd2_watch:
 *   1. where RD-2 would stop if it started braking now, against RD2_LIM_HOR;
 *   2. whether RD-2's own LiDAR (rd2_tfmini) agrees with the estimated height.
 * It sends one warning to the ground station when either check fails.
 */
#pragma once

#include <drivers/drv_hrt.h>
#include <drivers/drv_sensor.h>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <systemlib/mavlink_log.h>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/SubscriptionMultiArray.hpp>
#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/home_position.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/rd2_watch.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_local_position.h>

#include "../rd2_tfmini/cpu_time.hpp"

using namespace time_literals;

class Rd2Watch : public ModuleBase, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;

	Rd2Watch();
	~Rd2Watch() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	int print_status() override;

private:
	void Run() override;
	float range_vertical(const hrt_abstime now);

	// inputs
	uORB::Subscription _lpos_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _home_sub{ORB_ID(home_position)};
	uORB::Subscription _att_sub{ORB_ID(vehicle_attitude)};
	uORB::SubscriptionMultiArray<distance_sensor_s> _dist_subs{ORB_ID::distance_sensor};
	uORB::SubscriptionInterval _param_sub{ORB_ID(parameter_update), 1_s};

	// output
	uORB::Publication<rd2_watch_s> _watch_pub{ORB_ID(rd2_watch)};
	orb_advert_t _mavlink_log_pub{nullptr};

	vehicle_local_position_s _lpos{};
	home_position_s _home{};
	vehicle_attitude_s _att{};
	distance_sensor_s _rng{};       // latest reading from RD-2's own LiDAR
	rd2_watch_s _out{};

	uint32_t _rejects{0};           // LiDAR readings not compared
	int _disagree_count{0};         // consecutive cycles with a large difference
	bool _warned_stop{false};
	bool _warned_rng{false};

	perf_counter_t _cycle_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	rd2::CpuTime _cpu;              // real CPU time per Run()

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::RD2_LIM_HOR>) _lim_hor,
		(ParamFloat<px4::params::RD2_STOP_TAU>) _stop_tau,
		(ParamFloat<px4::params::RD2_STOP_ACC>) _stop_acc,
		(ParamFloat<px4::params::RD2_RNG_TOL>) _rng_tol,
		(ParamFloat<px4::params::RD2_RNG_HMAX>) _rng_hmax
	)
};
