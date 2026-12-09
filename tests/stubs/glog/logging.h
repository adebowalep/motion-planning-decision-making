#pragma once
#include <cstdlib>
#include <iostream>
#define LOG(x) std::cerr
#define CHECK_NOTNULL(p) do { if ((p) == nullptr) std::abort(); } while (0)
#define CHECK_EQ(a, b) do { if (!((size_t)(a) == (size_t)(b))) std::abort(); } while (0)
