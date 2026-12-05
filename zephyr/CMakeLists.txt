# Expose ZMK app/include globally so legacy external modules (e.g. xy_clipper)
# can resolve headers such as drivers/input_processor.h.
zephyr_system_include_directories(${APPLICATION_SOURCE_DIR}/include)

zephyr_library()
zephyr_library_sources(../src/input_processor_anti_jitter.c)
