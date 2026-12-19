/*
 * cpu_time.hpp - CPU time of one Run() (Chapter 26).
 *
 * PX4's perf counters read hrt_absolute_time(), which in lockstep SITL is the
 * SIMULATED clock: it does not move while a module runs, so they show 0 us.
 * On the POSIX build we also read the thread's real CPU clock.
 */
#pragma once

#include <stdint.h>
#if defined(__PX4_POSIX)
#include <time.h>
#endif

namespace rd2
{

struct CpuTime {
	uint64_t total_ns{0}, max_ns{0}, runs{0}, t0{0};

	static uint64_t now_ns()
	{
#if defined(__PX4_POSIX)
		timespec ts{};
		clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
		return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
#else
		return 0;
#endif
	}

	void begin() { t0 = now_ns(); }
	void end()
	{
		const uint64_t dt = now_ns() - t0;
		total_ns += dt;
		max_ns = dt > max_ns ? dt : max_ns;
		runs++;
	}
	double avg_us() const { return runs ? total_ns / 1000.0 / runs : 0.0; }
	double max_us() const { return max_ns / 1000.0; }
};

} // namespace rd2
