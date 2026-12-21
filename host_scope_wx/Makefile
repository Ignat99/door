CXX      = g++
CXXFLAGS = -O2 -std=c++11 -Wall -Wextra $(shell wx-config --cxxflags)
LDFLAGS  = $(shell wx-config --libs core,base)

TARGET   = door_scope_wx
SRC      = door_scope_wx.cpp

all: $(TARGET)

$(TARGET): $(SRC)
	$(CXX) $(CXXFLAGS) $(SRC) -o $(TARGET) $(LDFLAGS)

clean:
	rm -f $(TARGET)
