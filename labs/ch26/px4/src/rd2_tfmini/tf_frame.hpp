/*
 * tf_frame.hpp - parser for the Benewake TFmini / TFmini-S serial frame (Chapter 26).
 *
 * One frame is 9 bytes at 115200 baud, 100 frames per second:
 *
 *   0x59 0x59 DIST_L DIST_H STRENGTH_L STRENGTH_H TEMP_L TEMP_H CHECKSUM
 *
 * DIST is in cm, CHECKSUM is the low byte of the sum of the first 8 bytes.
 * The parser keeps a sliding window: when a frame fails, it drops ONE byte
 * and looks for a header in what is left, so a stray byte costs at most the
 * frame it landed in. It has no PX4 or ArduPilot dependencies, so the same
 * file is compiled into the driver and into the host tests (labs/ch26/tests).
 */
#pragma once

#include <stdint.h>
#include <string.h>

namespace rd2
{

struct TfReading {
	uint16_t dist_cm;   // distance (cm); 65535 etc. are error codes on the TFmini-S
	uint16_t strength;  // signal strength
	int16_t temp_raw;   // chip temperature, raw (TFmini-S: degC = raw / 8 - 256)
};

class TfParser
{
public:
	static constexpr uint8_t HEADER = 0x59;
	static constexpr uint8_t FRAME_LEN = 9;

	// Feed one received byte. Returns true when it completed a valid frame.
	bool feed(uint8_t c, TfReading &out)
	{
		_buf[_len++] = c;

		for (;;) {
			if (_len >= 1 && _buf[0] != HEADER) { drop(); continue; }
			if (_len >= 2 && _buf[1] != HEADER) { drop(); continue; }
			if (_len < FRAME_LEN) { return false; }

			uint8_t sum = 0;
			for (int i = 0; i < FRAME_LEN - 1; i++) { sum += _buf[i]; }

			if (sum == _buf[FRAME_LEN - 1]) {
				out.dist_cm = (uint16_t)(_buf[2] | (_buf[3] << 8));
				out.strength = (uint16_t)(_buf[4] | (_buf[5] << 8));
				out.temp_raw = (int16_t)(_buf[6] | (_buf[7] << 8));
				_len = 0;
				good++;
				return true;
			}

			bad_checksum++;
			drop();   // the real frame may start inside this window
		}
	}

	uint32_t good{0};          // frames accepted
	uint32_t bad_checksum{0};  // 9-byte windows that failed the checksum
	uint32_t skipped{0};       // bytes thrown away while searching for a header

private:
	void drop()
	{
		memmove(_buf, _buf + 1, _len - 1);
		_len--;
		skipped++;
	}

	uint8_t _buf[FRAME_LEN] {};
	uint8_t _len{0};
};

} // namespace rd2
