# --- Kompilator i flagi
CXX      := g++
CXXFLAGS := -std=gnu++17 -Wall -Wextra -g3

# --- Pliki źródłowe/obiektowe i nazwa exe
SRCS := $(wildcard *.cpp)
OBJS := $(SRCS:.cpp=.o)
EXE  := main.exe

# --- Domyślny cel
all: $(EXE)

# --- Linkowanie
$(EXE): $(OBJS)
	$(CXX) $(CXXFLAGS) $(OBJS) -o $(EXE)

# --- Kompilacja pojedynczych plików .cpp -> .o
%.o: %.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

# --- Uruchom program
run: $(EXE)
	./$(EXE)

# --- Sprzątanie
clean:
	-$(RM) $(OBJS) $(EXE)

.PHONY: all run clean
