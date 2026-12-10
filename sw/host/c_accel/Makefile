CXX      := g++
CXXFLAGS := -O3 -std=c++17 -shared -fPIC -Wall -Wextra

TARGET   := libvslam_ps_fast.so
SRC      := vslam_ps_fast.cpp

.PHONY: all test clean

all: $(TARGET)

$(TARGET): $(SRC)
	$(CXX) $(CXXFLAGS) $< -o $@

test: $(TARGET)
	python3 test_ps_fast.py

clean:
	rm -f $(TARGET)
