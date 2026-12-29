CXX ?= c++
CXXFLAGS ?= -std=c++17 -O1 -g -Wall -Wextra -fsanitize=address,undefined

C = ../components/daikin_p1p2
LIB = $(C)/hbs_decoder.cpp $(C)/hbs_encoder.cpp $(C)/hbs_values.cpp
HDR = $(C)/hbs_decoder.h $(C)/hbs_encoder.h $(C)/hbs_values.h $(C)/room_source.h

test: test_decoder test_encoder test_values
	./test_decoder fixtures
	./test_encoder fixtures
	./test_values

test_decoder: test_decoder.cpp $(LIB) $(HDR)
	$(CXX) $(CXXFLAGS) -o $@ test_decoder.cpp $(LIB)

test_encoder: test_encoder.cpp $(LIB) $(HDR)
	$(CXX) $(CXXFLAGS) -o $@ test_encoder.cpp $(LIB)

test_values: test_values.cpp $(LIB) $(HDR)
	$(CXX) $(CXXFLAGS) -o $@ test_values.cpp $(LIB)

clean:
	rm -rf test_decoder test_encoder test_values *.dSYM

.PHONY: test clean
