# RD-2's own PX4 modules (Chapter 26), built with
#   cmake ... -DEXTERNAL_MODULES_LOCATION=<this folder>
# PX4 adds every folder named here, as if it were part of its own source tree.
set(config_module_list_external
	rd2_tfmini
	rd2_watch
	PARENT_SCOPE
)
