# The commands of this repository. `make` alone shows them.

# More options for cmake
CMAKE_ARGS ?=
JOBS ?= $(shell nproc)
FILES := $(shell find include src examples tests -name '*.hpp' -o -name '*.cpp')

.PHONY: help build test sanitize sanitize-address sanitize-thread \
  format check-format cppcheck tidy check docs clean

help:  ## show this list
	@grep -hE '^[a-z-]+:.*##' $(MAKEFILE_LIST) | sed 's/:.*##/\t/' | expand -t 20

build:  ## build the library, the example and the tests
	cmake -S . -B build -DWITH_TESTS=ON $(CMAKE_ARGS)
	cmake --build build -j $(JOBS)

test: build  ## run the unit tests: they need no device
	ctest --test-dir build -j $(JOBS) --output-on-failure

sanitize: sanitize-address sanitize-thread  ## both of the next two, slow

# setarch -R: the thread check needs it on new kernels, also while it builds
sanitize-address sanitize-thread: sanitize-%:
	cmake -S . -B build/$* -DWITH_TESTS=ON -DWITH_EXAMPLES=OFF -DENABLE_SANITIZER=$* $(CMAKE_ARGS)
	setarch -R cmake --build build/$* -j $(JOBS)
	setarch -R ctest --test-dir build/$* -j $(JOBS) --output-on-failure

sanitize-address:  ## the unit tests with the memory check
sanitize-thread:  ## the unit tests with the thread check

format:  ## correct the format
	clang-format -i $(FILES)

check-format:  ## look at the format, change nothing
	clang-format --dry-run --Werror $(FILES)

cppcheck:  ## look for bugs, quick
	cppcheck --quiet --error-exitcode=1 --std=c++17 --language=c++ --library=googletest \
	  --enable=warning,performance,portability --inline-suppr --suppress=missingIncludeSystem \
	  $(filter %.cpp,$(FILES))

tidy:  ## look for deeper bugs and wrong names, slow
	cmake -S . -B build $(CMAKE_ARGS)
	run-clang-tidy -p build -quiet -j $(JOBS) '/src/'

check: check-format cppcheck test  ## everything quick: before a push

docs:  ## write the pages of the code: build/docs/html/index.html
	mkdir -p build/docs
	doxygen docs/Doxyfile
	mkdir -p build/docs/html/docs && cp -r docs/images build/docs/html/docs/

clean:  ## remove what these commands wrote
	rm -rf build
