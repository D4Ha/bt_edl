# Build:
#   make
#
# Clean:
#   make clean

.PHONY: all clean

CXXFLAGS := -std=c++17 -O2 -Wall -Wextra -Wno-unused-parameter

CXX       := aarch64-linux-android35-clang++
LDFLAGS   := -static-libstdc++

SRCS := main.cpp     \
        util.cpp     \
        wcn3990.cpp  \
        wcn7880.cpp  \
        hci.cpp

OBJS := $(SRCS:.cpp=.o)

all: bt_edl_tool.arm64

bt_edl_tool.arm64: $(OBJS)
	$(CXX) $(CXXFLAGS) $(LDFLAGS) -o $@ $^

%.o: %.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

# Header dependencies
main.o:    util.h hci.h wcn3990.h wcn7880.h
util.o:    util.h hci.h
wcn3990.o: wcn3990.h util.h hci.h
wcn7880.o: wcn7880.h util.h
hci.o:     hci.h util.h wcn7880.h

clean:
	rm -f $(OBJS) bt_edl_tool.arm64
