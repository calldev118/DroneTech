# rd2_watch: RD-2's own uORB module (Chapter 26)
px4_add_module(
	MODULE rd2__rd2_watch
	MAIN rd2_watch
	SRCS
		Rd2Watch.cpp
		Rd2Watch.hpp
	MODULE_CONFIG
		module.yaml
	)

target_link_libraries(rd2__rd2_watch PRIVATE px4_work_queue)
