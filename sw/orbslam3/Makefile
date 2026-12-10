CXX      := g++
CC       := gcc
CXXFLAGS := -O2 -std=c++17 -Wall -Wextra -I. -I../../hw/matcher/hls -I../../hw/matcher/model
CFLAGS   := -O2 -std=c99 -Wall -Wextra -I../../hw/matcher/hls -I../../hw/matcher/model

BUILD_DIR := ../../build
BIN       := $(BUILD_DIR)/test_cpp_driver
SMOKE_BIN := $(BUILD_DIR)/kr260_hw_smoke

C_OBJS   := $(BUILD_DIR)/orb_match_ref.o $(BUILD_DIR)/orb_host.o
CPP_SRCS := fpga_vslam_driver.cpp test_cpp_driver.cpp

.PHONY: all gen-cfg check-cfg check-polarity test smoke clean

all: $(BIN) $(SMOKE_BIN)

gen-cfg:
	python3 gen_cfg_header.py

check-cfg:
	python3 gen_cfg_header.py --check

check-polarity:
	python3 check_opencv_polarity.py

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/orb_match_ref.o: ../../hw/matcher/model/orb_match_ref.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/orb_host.o: ../../hw/matcher/model/orb_host.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(BIN): gen-cfg $(CPP_SRCS) fpga_vslam_driver.hpp fpga_orbslam3_runtime.hpp pl_interface_contract.hpp $(C_OBJS) | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(CPP_SRCS) $(C_OBJS) -lm -ldl -o $@

$(SMOKE_BIN): gen-cfg fpga_vslam_driver.cpp kr260_hw_smoke.cpp fpga_vslam_driver.hpp pl_interface_contract.hpp $(BUILD_DIR)/orb_host.o | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) fpga_vslam_driver.cpp kr260_hw_smoke.cpp $(BUILD_DIR)/orb_host.o -lm -ldl -o $@

smoke: $(SMOKE_BIN)

test: $(BIN) check-cfg
	./$(BIN)

clean:
	rm -f $(BIN) $(SMOKE_BIN) $(C_OBJS)
