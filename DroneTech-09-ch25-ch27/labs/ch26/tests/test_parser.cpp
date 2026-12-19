/*
 * test_parser.cpp - host tests for RD-2's TFmini parser (Lab 26.2, Section 26.7).
 *
 * Builds on a laptop with no autopilot code except PX4's own TFmini parser,
 * compiled straight from tools/sitl/PX4-Autopilot (read only) for comparison.
 * run_tests.py compiles this file twice: as is (x86: plain char is signed)
 * and with -funsigned-char (as on Arm, where PX4 really runs).
 *
 * A third build, -O2 -DBENCH without the sanitizers, times RD-2's parser.
 * Output: one JSON object per line, read by run_tests.py.
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <vector>

#include "tf_frame.hpp"        // RD-2's parser (labs/ch26/px4/src/rd2_tfmini)
#include "tfmini_parser.h"     // PX4 v1.18's parser (src/drivers/distance_sensor/tfmini)

static uint64_t rng_state = 2026;
static uint64_t next64()       // splitmix64, as in Chapter 17
{
	uint64_t z = (rng_state += 0x9E3779B97F4A7C15ull);
	z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
	z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
	return z ^ (z >> 31);
}
static double uniform() { return (next64() >> 11) * (1.0 / 9007199254740992.0); }

static void make_frame(uint16_t dist, uint16_t strength, uint16_t temp, uint8_t *f)
{
	f[0] = 0x59; f[1] = 0x59;
	f[2] = dist & 0xff; f[3] = dist >> 8;
	f[4] = strength & 0xff; f[5] = strength >> 8;
	f[6] = temp & 0xff; f[7] = temp >> 8;
	uint8_t sum = 0;
	for (int i = 0; i < 8; i++) { sum += f[i]; }
	f[8] = sum;
}

struct Stream {
	std::vector<uint8_t> bytes;
	std::vector<int> frame_of;      // original frame index of each byte, -1 if inserted
	std::vector<uint16_t> truth;    // distance of each original frame (cm)
};

// kind: 0 clean, 1 bit errors (p per bit), 2 inserted bytes (p per frame),
//       3 inserted 0x59 (p per frame), 4 dropped bytes (p per byte)
static Stream build(int n, int kind, double p)
{
	Stream s;
	for (int k = 0; k < n; k++) {
		uint8_t f[9];
		const uint16_t dist = 10 + next64() % 1191;           // 0.10 to 12.00 m
		make_frame(dist, 100 + next64() % 3000, 2240 + next64() % 400, f);
		s.truth.push_back(dist);
		const int ins = (kind == 2 || kind == 3) && uniform() < p ? next64() % 10 : -1;
		for (int i = 0; i < 9; i++) {
			if (i == ins) {
				s.bytes.push_back(kind == 3 ? 0x59 : (uint8_t)next64());
				s.frame_of.push_back(-1);
			}
			uint8_t b = f[i];
			if (kind == 1) {
				for (int bit = 0; bit < 8; bit++) {
					if (uniform() < p) { b ^= (uint8_t)(1u << bit); }
				}
			}
			if (kind == 4 && uniform() < p) { continue; }
			s.bytes.push_back(b);
			s.frame_of.push_back(k);
		}
	}
	return s;
}

struct Score { long good = 0, wrong = 0; };

static void score(const Stream &s, size_t pos, uint16_t dist_cm, Score &sc)
{
	const int k = s.frame_of[pos];
	if (k >= 0 && s.truth[k] == dist_cm) { sc.good++; } else { sc.wrong++; }
}

static Score run_rd2(const Stream &s)
{
	rd2::TfParser p;
	Score sc;
	for (size_t i = 0; i < s.bytes.size(); i++) {
		rd2::TfReading r;
		if (p.feed(s.bytes[i], r)) { score(s, i, r.dist_cm, sc); }
	}
	return sc;
}

static Score run_px4(const Stream &s)
{
	char buf[16] = {};
	unsigned idx = 0;
	TFMINI_PARSE_STATE st = TFMINI_PARSE_STATE::STATE0_UNSYNC;
	Score sc;
	for (size_t i = 0; i < s.bytes.size(); i++) {
		float d = -1.f;
		if (tfmini_parse((char)s.bytes[i], buf, &idx, &st, &d) == 0 && d >= 0.f) {
			score(s, i, (uint16_t)(d * 100.f + 0.5f), sc);
		}
	}
	return sc;
}

#ifdef BENCH
static double cpu_s()          // process CPU time: what the parser really costs
{
	timespec ts;
	clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts);
	return ts.tv_sec + ts.tv_nsec * 1e-9;
}

int main()
{
	rng_state = 2026;
	const Stream s = build(20000, 0, 0.0);
	long frames = 0;
	const double t0 = cpu_s();
	for (int r = 0; r < 200; r++) { frames += run_rd2(s).good; }
	const double t = cpu_s() - t0;
	printf("{\"bench\": \"rd2 C++ -O2\", \"frames\": %ld, \"ns_per_frame\": %.1f}\n",
	       frames, t / frames * 1e9);
	return 0;
}
#else
int main()
{
	const char *chr = ((char)0x80 < 0) ? "signed" : "unsigned";
	const int N = 20000;
	const struct { int kind; double p; const char *name; } cases[] = {
		{0, 0.0, "clean"},
		{1, 1e-4, "bit errors 1e-4"}, {1, 1e-3, "bit errors 1e-3"},
		{2, 0.01, "random byte inserted, 1 % of frames"},
		{3, 0.01, "0x59 inserted, 1 % of frames"},
		{4, 0.001, "bytes dropped, 0.1 %"},
	};
	for (const auto &c : cases) {
		rng_state = 2026 + c.kind * 1000 + (uint64_t)(c.p * 1e6);
		Stream s = build(N, c.kind, c.p);
		Score a = run_rd2(s), b = run_px4(s);
		printf("{\"char\": \"%s\", \"case\": \"%s\", \"frames\": %d, \"bytes\": %zu, "
		       "\"rd2_good\": %ld, \"rd2_wrong\": %ld, \"px4_good\": %ld, \"px4_wrong\": %ld}\n",
		       chr, c.name, N, s.bytes.size(), a.good, a.wrong, b.good, b.wrong);
	}

	// unit tests with known bytes
	int fails = 0;
	{   // one frame: 4.10 m, strength 300; 0x59+0x59+0x9A+0x01+0x2C+0x01 = 0x17A -> 0x7A
		const uint8_t f[9] = {0x59, 0x59, 0x9A, 0x01, 0x2C, 0x01, 0x00, 0x00, 0x7A};
		rd2::TfParser p; rd2::TfReading r{}; bool got = false;
		for (uint8_t b : f) { got = p.feed(b, r) || got; }
		if (!got || r.dist_cm != 410 || r.strength != 300) { fails++; printf("FAIL known frame\n"); }
	}
	{   // a stray 0x59 just before a frame: RD-2's parser must still get the frame
		uint8_t f[9]; make_frame(250, 500, 2300, f);
		rd2::TfParser p; rd2::TfReading r{}; bool got = p.feed(0x59, r);
		for (uint8_t b : f) { got = p.feed(b, r) || got; }
		if (!got || r.dist_cm != 250) { fails++; printf("FAIL stray header\n"); }
	}
	{   // distance whose low byte looks like a header (0x59 = 89 cm)
		uint8_t f[9]; make_frame(0x0159, 500, 2300, f);
		rd2::TfParser p; rd2::TfReading r{}; bool got = false;
		for (uint8_t b : f) { got = p.feed(b, r) || got; }
		if (!got || r.dist_cm != 0x0159) { fails++; printf("FAIL header-like data\n"); }
	}
	printf("{\"char\": \"%s\", \"unit_tests_failed\": %d}\n", chr, fails);
	return fails ? 1 : 0;
}
#endif
