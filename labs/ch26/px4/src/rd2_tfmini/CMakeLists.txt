# rd2_tfmini: RD-2's own driver for the Benewake TFmini-S (Chapter 26)
px4_add_module(
	MODULE rd2__rd2_tfmini
	MAIN rd2_tfmini
	SRCS
		Rd2Tfmini.cpp
		Rd2Tfmini.hpp
		tf_frame.hpp
		cpu_time.hpp
	)

# External modules are added before PX4's own libraries exist, so link them here
# (CMake resolves the names later) instead of with DEPENDS.
target_link_libraries(rd2__rd2_tfmini PRIVATE drivers_rangefinder px4_work_queue)
