# Host test of the GDMA backend's drawing (bitplane_test.cpp). make check: compare with witness.txt.
LIB := ../../components/hub75
CXXFLAGS := -std=c++20 -O2 -Wall -Wextra -isystem stubs -isystem $(LIB)/include -isystem $(LIB)/src

bitplane_test: bitplane_test.cpp reference_draw.h target.h
	$(CXX) $(CXXFLAGS) -o $@ bitplane_test.cpp

check: bitplane_test
	./bitplane_test | diff -u witness.txt - && echo "witness: identical"

witness: bitplane_test
	./bitplane_test > witness.txt

clean:
	rm -f bitplane_test

.PHONY: check witness clean
