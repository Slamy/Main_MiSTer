CXX ?= g++
BUILD ?= ../../bin/wiimote_viewer
CXXFLAGS ?= -O2 -Wall -Wextra -Werror -std=c++14

all: $(BUILD)/wiimote_viewer

$(BUILD)/font.h: ../../charrom.cpp
	mkdir -p $(BUILD)
	python3 -c 'import pathlib,re; s=pathlib.Path("../../charrom.cpp").read_text(); a=re.search(r"unsigned char charfont\[256\]\[8\] =\s*\{.*?\n\};",s,re.S); assert a; pathlib.Path("$(BUILD)/font.h").write_text("static " + a.group(0))'

$(BUILD)/wiimote_viewer: viewer.cpp gyro_analysis.h ../../wiimote_ir.h ../../wiimote_gyro.h $(BUILD)/font.h
	$(CXX) $(CXXFLAGS) -I$(BUILD) viewer.cpp -o $@

$(BUILD)/viewer_test: viewer_test.cpp gyro_analysis_test.h viewer.cpp gyro_analysis.h ../../wiimote_ir.h ../../wiimote_gyro.h $(BUILD)/font.h
	$(CXX) $(CXXFLAGS) -I$(BUILD) viewer_test.cpp -o $@

# Use a native CXX and a separate BUILD directory when cross-compiling the app.
check: $(BUILD)/viewer_test
	$(BUILD)/viewer_test

.PHONY: all check
