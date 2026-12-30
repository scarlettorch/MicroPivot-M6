CXX ?= g++

CAMERA_TARGET := hp60c_sdk_bridge
CAMERA_SOURCE := hp60c_sdk_bridge.cpp
YOLO_TARGET := yolo11_rknn_worker
YOLO_SOURCES := yolo11_rknn_worker.cpp yolo11/postprocess.cc
SDK_ROOT := $(CURDIR)/vendor
UDEV_RULE := 99-hp60c.rules

ARCH := $(shell uname -m)
ifeq ($(ARCH),x86_64)
SDK_TRIPLET := x86_64-linux-gnu
else ifeq ($(ARCH),aarch64)
SDK_TRIPLET := aarch64-linux-gnu
else
$(error Unsupported architecture '$(ARCH)'; supported architectures: x86_64, aarch64)
endif

SDK_LIB_DIR := $(SDK_ROOT)/$(SDK_TRIPLET)
TARGETS := $(CAMERA_TARGET)

ifeq ($(ARCH),aarch64)
TARGETS += $(YOLO_TARGET)
OPENCV_CFLAGS ?= $(shell pkg-config --cflags opencv4)
OPENCV_LIBS ?= $(shell pkg-config --libs opencv4)
endif

CPPFLAGS += -I$(SDK_ROOT)/include
CXXFLAGS ?= -O2
CXXFLAGS += -std=c++14 -Wall -Wextra
LDFLAGS += -L$(SDK_LIB_DIR) -Wl,-rpath,'$$ORIGIN/vendor/$(SDK_TRIPLET)'
LDLIBS += -lAngstrongCameraSdk -pthread

.PHONY: all clean run run-preview run-rgb run-depth run-both record check install-udev

all: $(TARGETS)

$(CAMERA_TARGET): $(CAMERA_SOURCE)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< $(LDFLAGS) $(LDLIBS) -o $@

ifeq ($(ARCH),aarch64)
$(YOLO_TARGET): $(YOLO_SOURCES)
	$(CXX) -Iyolo11 -Iyolo11/include $(OPENCV_CFLAGS) $(CXXFLAGS) \
		$(YOLO_SOURCES) -L$(SDK_LIB_DIR) \
		-Wl,-rpath,'$$ORIGIN/vendor/$(SDK_TRIPLET)' \
		-lrknnrt $(OPENCV_LIBS) -pthread -o $@
endif

check: $(TARGETS)
	python3 -m py_compile npu_aux.py tools/*.py
	bash -n run_board.sh run_board_gui.sh replay_board.sh setup_board.sh tools/*.sh
	python3 check_pcb_model.py
	python3 -m py_compile hp60c_live_view.py
	PYTHONNOUSERSITE=1 python3 -m py_compile efficienttam_stream.py hp60c_efficienttam_worker.py tracking_protocol.py replay_efficienttam.py
	PYTHONNOUSERSITE=1 python3 -m py_compile hp60c_dataset_recorder.py
	PYTHONNOUSERSITE=1 python3 -m py_compile camera_exposure.py
	PYTHONNOUSERSITE=1 python3 test_camera_exposure.py
	PYTHONNOUSERSITE=1 python3 test_depth_fusion.py
	PYTHONNOUSERSITE=1 python3 test_rgb_outline.py
	PYTHONNOUSERSITE=1 python3 test_rgb_metrology.py
	PYTHONNOUSERSITE=1 python3 test_rgb_features.py
	PYTHONNOUSERSITE=1 python3 test_distance_display.py
	PYTHONNOUSERSITE=1 python3 -m py_compile center_distance.py replay_center_distance.py
	PYTHONNOUSERSITE=1 python3 test_center_distance.py
	PYTHONNOUSERSITE=1 python3 -m py_compile rgb_distance_fallbacks.py
	PYTHONNOUSERSITE=1 python3 test_rgb_distance_fallbacks.py
	PYTHONNOUSERSITE=1 python3 -m py_compile m6_geometry.py m6_serial.py m6_app.py vision_telemetry.py
	PYTHONNOUSERSITE=1 python3 test_m6_integration.py
	PYTHONNOUSERSITE=1 python3 test_preview_performance.py
	PYTHONNOUSERSITE=1 python3 test_size_prior.py
	PYTHONNOUSERSITE=1 python3 test_rgb_width.py
	PYTHONNOUSERSITE=1 python3 test_efficienttam_auxiliary.py
	PYTHONNOUSERSITE=1 python3 -m py_compile midas_metric.py midas_inference.py replay_midas.py
	PYTHONNOUSERSITE=1 python3 test_midas_metric.py
	PYTHONNOUSERSITE=1 python3 -m py_compile runtime_shutdown.py
	PYTHONNOUSERSITE=1 python3 test_runtime_shutdown.py
	PYTHONNOUSERSITE=1 python3 -m py_compile tam_distance.py
	PYTHONNOUSERSITE=1 python3 test_independent_distances.py
	file ./$(CAMERA_TARGET) $(SDK_LIB_DIR)/libAngstrongCameraSdk.so
	ldd ./$(CAMERA_TARGET) | grep -q 'libAngstrongCameraSdk.so'
	@! ldd ./$(CAMERA_TARGET) | grep -q 'not found'
ifeq ($(ARCH),aarch64)
	test -s model/pcb_yolo11n_rk3576_i8.rknn
	file ./$(YOLO_TARGET) $(SDK_LIB_DIR)/librknnrt.so
	ldd ./$(YOLO_TARGET) | grep -q 'librknnrt.so'
	@! ldd ./$(YOLO_TARGET) | grep -q 'not found'
endif

run: $(TARGETS)
	./hp60c_live_view.py --yolo-rgb on --yolo-depth off

run-preview: $(CAMERA_TARGET)
	./hp60c_live_view.py --yolo-rgb off --yolo-depth off

run-rgb: $(TARGETS)
	./hp60c_live_view.py --yolo-rgb on --yolo-depth off

run-depth: $(TARGETS)
	./hp60c_live_view.py --yolo-rgb off --yolo-depth on

run-both: $(TARGETS)
	./hp60c_live_view.py --yolo-rgb on --yolo-depth on

record: $(CAMERA_TARGET)
	./hp60c_dataset_recorder.py --output-dir ./hp60c_recordings

install-udev:
	install -Dm644 $(UDEV_RULE) /etc/udev/rules.d/$(UDEV_RULE)
	udevadm control --reload-rules
	udevadm trigger --subsystem-match=usb

clean:
	rm -f $(CAMERA_TARGET) $(YOLO_TARGET)
	rm -rf __pycache__
