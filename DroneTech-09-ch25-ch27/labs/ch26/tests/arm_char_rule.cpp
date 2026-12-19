// arm_char_rule.cpp: is a plain char signed? Compiled by run_tests.py for the Cortex-M7
// (the flight controller) with the Arm GCC of Chapter 15, and RD-2's parser with it.
static_assert((char)0x80 > 0, "plain char is signed here");
#include "tf_frame.hpp"
bool feed_one(rd2::TfParser &p, unsigned char c, rd2::TfReading &r) { return p.feed(c, r); }
