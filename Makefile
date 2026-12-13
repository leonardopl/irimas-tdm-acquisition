P := third_party/irimas-core
CORE_HEADERS := $(wildcard $(P)/include/*.h)

# TDM Holographic Tomography Acquisition
# Requires: Aravis, LabJack, OpenCV 4, libjxl

CXX        = g++
OBJDIR     = obj
BINDIR     = bin

# Use pkg-config for OpenCV
OPENCV_CFLAGS := $(shell pkg-config --cflags opencv4 2>/dev/null)
OPENCV_LIBS   := $(shell pkg-config --libs opencv4 2>/dev/null)

# Aravis via pkg-config
ARAVIS_CFLAGS := $(shell pkg-config --cflags aravis-0.8 2>/dev/null)
ARAVIS_LIBS   := $(shell pkg-config --libs aravis-0.8 2>/dev/null)

# JPEG XL (the hologram frames, include/frame_jxl.h)
JXL_CFLAGS := $(shell pkg-config --cflags libjxl 2>/dev/null)
JXL_LIBS   := $(shell pkg-config --libs libjxl 2>/dev/null)
ifeq ($(strip $(JXL_LIBS)),)
$(error JPEG XL development files missing: install libjxl-dev (pkg-config libjxl))
endif

CXXFLAGS = -D_UNIX_ -D_LINUX_ \
           -Iinclude -Iinclude/LabJack -Iinclude/john \
           $(OPENCV_CFLAGS) \
           $(ARAVIS_CFLAGS) \
           $(JXL_CFLAGS) \
           -std=c++11

LDFLAGS = -L/opt/lib_tomo/labjack \
          -lpthread -lm \
          $(OPENCV_LIBS) \
          -ltiff \
          $(ARAVIS_LIBS) \
          $(JXL_LIBS) \
          -lLjack -llabjackusb -llabjackusbcpp -lmsleep

TARGET = $(BINDIR)/tdm_acquisition
OBJS   = $(OBJDIR)/main.o $(OBJDIR)/run_folder.o $(OBJDIR)/functions.o $(OBJDIR)/scan_functions.o $(OBJDIR)/core_scan.o $(OBJDIR)/scan_schedule.o $(OBJDIR)/frame_writer.o
TEST_TARGET = $(BINDIR)/test_scan_schedule
CONFIG_TEST_TARGET = $(BINDIR)/test_config_resolution
FRAME_LOOP_TEST_TARGET = $(BINDIR)/test_frame_loop
CAMERA_DISCOVERY_TEST_TARGET = $(BINDIR)/test_camera_discovery
ACQUISITION_PROTOCOL_TEST_TARGET = $(BINDIR)/test_acquisition_protocol
SESSION_TEST_TARGET = $(BINDIR)/test_session
RUN_FOLDER_TEST_TARGET = $(BINDIR)/test_run_folder
FRAME_WRITER_TEST_TARGET = $(BINDIR)/test_frame_writer

all: $(TARGET)

$(TARGET): $(OBJS) | $(BINDIR)
	$(CXX) -o $@ $^ $(LDFLAGS)

$(OBJDIR)/main.o: main.cpp include/irimas_core_version.h include/acquisition_protocol.h include/functions.h include/irimas_optics.h include/run_folder.h include/camera_discovery.h include/frame_loop.h include/frame_timing.h include/frame_jxl.h include/frame_writer.h include/scan_schedule.h include/scan_functions.h $(CORE_HEADERS) | $(OBJDIR)
	$(CXX) -c $< $(CXXFLAGS) -o $@

$(OBJDIR)/run_folder.o: src/run_folder.cpp include/run_folder.h include/acquisition_protocol.h $(CORE_HEADERS) | $(OBJDIR)
	$(CXX) -c $< $(CXXFLAGS) -o $@

$(OBJDIR)/functions.o: src/functions.cpp include/functions.h include/irimas_optics.h include/run_folder.h include/acquisition_protocol.h $(CORE_HEADERS) | $(OBJDIR)
	$(CXX) -c $< $(CXXFLAGS) -o $@

$(OBJDIR)/frame_writer.o: src/frame_writer.cpp include/frame_writer.h $(CORE_HEADERS) | $(OBJDIR)
	$(CXX) -c $< $(CXXFLAGS) -o $@

$(OBJDIR)/core_scan.o: $(P)/src/scan.cpp $(CORE_HEADERS) | $(OBJDIR)
	$(CXX) -c $< $(CXXFLAGS) -I$(P)/include -o $@

$(OBJDIR)/scan_functions.o: src/scan_functions.cpp include/scan_functions.h $(CORE_HEADERS) | $(OBJDIR)
	$(CXX) -c $< $(CXXFLAGS) -o $@

$(OBJDIR)/scan_schedule.o: src/scan_schedule.cpp include/scan_schedule.h include/scan_functions.h include/fsm_settle.h include/irimas_optics.h include/acquisition_protocol.h $(CORE_HEADERS) | $(OBJDIR)
	$(CXX) -c $< $(CXXFLAGS) -o $@

$(TEST_TARGET): tests/test_scan_schedule.cpp src/scan_schedule.cpp src/scan_functions.cpp $(OBJDIR)/core_scan.o include/fsm_settle.h include/irimas_optics.h include/scan_schedule.h include/scan_functions.h include/frame_timing.h include/acquisition_protocol.h $(CORE_HEADERS) | $(BINDIR)
	$(CXX) $(CXXFLAGS) tests/test_scan_schedule.cpp src/scan_schedule.cpp src/scan_functions.cpp $(OBJDIR)/core_scan.o -o $@

$(CONFIG_TEST_TARGET): tests/test_config_resolution.cpp src/functions.cpp src/run_folder.cpp include/functions.h include/irimas_optics.h include/run_folder.h include/acquisition_protocol.h $(CORE_HEADERS) | $(BINDIR)
	$(CXX) $(CXXFLAGS) tests/test_config_resolution.cpp src/functions.cpp src/run_folder.cpp -o $@

$(FRAME_LOOP_TEST_TARGET): tests/test_frame_loop.cpp include/frame_loop.h include/frame_timing.h $(CORE_HEADERS) | $(BINDIR)
	$(CXX) $(CXXFLAGS) $< -o $@

$(CAMERA_DISCOVERY_TEST_TARGET): tests/test_camera_discovery.cpp include/camera_discovery.h $(CORE_HEADERS) | $(BINDIR)
	$(CXX) $(CXXFLAGS) $< -o $@

$(ACQUISITION_PROTOCOL_TEST_TARGET): tests/test_acquisition_protocol.cpp include/acquisition_protocol.h $(CORE_HEADERS) | $(BINDIR)
	$(CXX) $(CXXFLAGS) $< -o $@

# Includes main.cpp with a renamed entry point so only the fixture can inject simulated hardware.
$(SESSION_TEST_TARGET): tests/test_session.cpp main.cpp include/irimas_core_version.h include/acquisition_protocol.h include/functions.h include/irimas_optics.h include/run_folder.h include/camera_discovery.h include/frame_loop.h include/frame_timing.h include/frame_jxl.h include/frame_writer.h include/scan_schedule.h include/scan_functions.h $(OBJDIR)/functions.o $(OBJDIR)/run_folder.o $(OBJDIR)/scan_schedule.o $(OBJDIR)/scan_functions.o $(OBJDIR)/core_scan.o $(OBJDIR)/frame_writer.o $(CORE_HEADERS) | $(BINDIR)
	$(CXX) $(CXXFLAGS) $< $(OBJDIR)/functions.o $(OBJDIR)/run_folder.o $(OBJDIR)/scan_schedule.o $(OBJDIR)/scan_functions.o $(OBJDIR)/core_scan.o $(OBJDIR)/frame_writer.o -o $@ $(LDFLAGS)

$(RUN_FOLDER_TEST_TARGET): tests/test_run_folder.cpp src/run_folder.cpp include/run_folder.h include/acquisition_protocol.h $(CORE_HEADERS) | $(BINDIR)
	$(CXX) $(CXXFLAGS) -DTDM_RUN_FOLDER_TEST tests/test_run_folder.cpp src/run_folder.cpp -o $@

# No camera: the JPEG XL round trips (OpenCV only for the reference PGM header) and the writer's queue.
$(FRAME_WRITER_TEST_TARGET): tests/test_frame_writer.cpp src/frame_writer.cpp include/frame_writer.h include/frame_jxl.h $(CORE_HEADERS) | $(BINDIR)
	$(CXX) $(CXXFLAGS) tests/test_frame_writer.cpp src/frame_writer.cpp -o $@ $(OPENCV_LIBS) $(JXL_LIBS) -lpthread

test-argument-keys:
	python3 tests/test_argument_keys.py

test: test-argument-keys $(TARGET) $(TEST_TARGET) $(CONFIG_TEST_TARGET) $(FRAME_LOOP_TEST_TARGET) $(CAMERA_DISCOVERY_TEST_TARGET) $(ACQUISITION_PROTOCOL_TEST_TARGET) $(SESSION_TEST_TARGET) $(RUN_FOLDER_TEST_TARGET) $(FRAME_WRITER_TEST_TARGET)
	./$(RUN_FOLDER_TEST_TARGET)
	./$(FRAME_WRITER_TEST_TARGET)
	./$(TEST_TARGET)
	./$(CONFIG_TEST_TARGET)
	./$(FRAME_LOOP_TEST_TARGET)
	./$(CAMERA_DISCOVERY_TEST_TARGET)
	./$(ACQUISITION_PROTOCOL_TEST_TARGET)
	./$(SESSION_TEST_TARGET) || test $$? -eq 77
	test "$$(grep -c TDM_SESSION_PROTOCOL=5 $(TARGET))" -ge 1

fermat-fixture: $(TEST_TARGET)
	@set -e; dir=$$(mktemp -d); trap 'rm -rf "$$dir"' EXIT; \
	base=fermat_rings_rig_400; \
	./$(TEST_TARGET) --write-fermat-fixture "$$dir/$$base.csv" "$$dir/$${base}_band1of3.csv" "$$dir/$${base}_band1of3_stride3.csv"; \
	for file in "$$base.csv" "$${base}_band1of3.csv" "$${base}_band1of3_stride3.csv"; do cmp "$$dir/$$file" "$(P)/tests/fixtures/$$file"; done

$(OBJDIR) $(BINDIR):
	mkdir -p $@

clean:
	rm -f $(OBJDIR)/*.o $(TARGET) $(TEST_TARGET) $(CONFIG_TEST_TARGET) $(FRAME_LOOP_TEST_TARGET) $(CAMERA_DISCOVERY_TEST_TARGET) $(ACQUISITION_PROTOCOL_TEST_TARGET) $(SESSION_TEST_TARGET) $(RUN_FOLDER_TEST_TARGET) $(FRAME_WRITER_TEST_TARGET)

.PHONY: test-irimas-core
test-irimas-core:
	$(MAKE) -C $(P) test CORE_JXL_REQUIRED=1

GUI_DIR ?= $(if $(strip $(IRIMAS_GUI_DIR)),$(IRIMAS_GUI_DIR),../qwlsi-gui)

check-shared:
	@if [ ! -x "$(GUI_DIR)/tools/check_scan_sync.sh" ] || [ ! -x "$(GUI_DIR)/tools/check_frame_timing_sync.sh" ]; then \
		if [ -e "$(GUI_DIR)" ] || [ -L "$(GUI_DIR)" ] || [ "$(SHARED_REQUIRED)" = "1" ]; then \
			echo "error: qwlsi-gui sync scripts not found under $(GUI_DIR)" >&2; \
			exit 1; \
		fi; \
		echo "SKIP: core check (no sibling qwlsi-gui at $(GUI_DIR))"; \
		exit 0; \
	fi; \
	rc=0; \
	SHARED_REQUIRED="$(SHARED_REQUIRED)" "$(GUI_DIR)/tools/check_scan_sync.sh" "$(CURDIR)" || rc=1; \
	SHARED_REQUIRED="$(SHARED_REQUIRED)" "$(GUI_DIR)/tools/check_frame_timing_sync.sh" "$(CURDIR)" || rc=1; \
	exit $$rc

.PHONY: all clean test test-argument-keys fermat-fixture check-shared
