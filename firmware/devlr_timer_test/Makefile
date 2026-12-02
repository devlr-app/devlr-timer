# Host tests (g++ only, no Arduino): make
test: test_math
	./test_math
test_math: test_math.cpp ../devlr_timer/timer_math.h
	g++ -std=c++17 -Wall -O1 -o $@ test_math.cpp
clean:
	rm -f test_math
