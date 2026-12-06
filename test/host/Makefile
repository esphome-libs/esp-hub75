# Host test of the GDMA backend's drawing (bitplane_test.cpp). make check: compare with witness.txt.
LIB := ../../components/hub75
CXXFLAGS := -std=c++20 -O2 -Wall -Wextra -isystem stubs -isystem $(LIB)/include -isystem $(LIB)/src

bitplane_test: bitplane_test.cpp reference_draw.h target.h $(LIB)/src/platforms/gdma/gdma_frame_writer.h
	$(CXX) $(CXXFLAGS) -o $@ bitplane_test.cpp

check: bitplane_test
	@./bitplane_test > witness.run; status=$$?; diff -u witness.txt witness.run; same=$$?; rm -f witness.run; \
	test $$status -eq 0 && test $$same -eq 0 && echo "witness: identical, fast writer: identical"

witness: bitplane_test
	./bitplane_test > witness.txt

clean:
	rm -f bitplane_test

.PHONY: check witness clean
