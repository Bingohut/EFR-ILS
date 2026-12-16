// One mt19937 stream for every draw.
#ifndef EFR_ILS_RANDOM_HPP
#define EFR_ILS_RANDOM_HPP

#include <iostream>
#include <random>
#include <algorithm>
#include <numeric>
#include <stdexcept>
#include "Config.hpp"

class Random {
private:
    std::mt19937 generator;

    // Uniform in [0, n) via rejection sampling.
    int boundedInt(int n) {
        const unsigned long long range = 1ull << 32;
        const unsigned long long limit = range - (range % static_cast<unsigned long long>(n));
        unsigned long long value = generator();
        while (value >= limit) value = generator();
        return static_cast<int>(value % static_cast<unsigned long long>(n));
    }
public:
    Random() = default;
    ~Random() = default;
    Random(int seed) {
        generator.seed(static_cast<std::mt19937::result_type>(seed));
    }

    int randomInt(int n) {
        if (n <= 0) throw std::invalid_argument("[ERROR] n must be positive");
        return boundedInt(n);
    }

    // Uniform in [a, b): 53 mantissa bits from two raw outputs.
    double randomDouble(double a, double b) {
        const unsigned long long hi = static_cast<unsigned long long>(generator()) >> 5;
        const unsigned long long lo = static_cast<unsigned long long>(generator()) >> 6;
        const double unit = (static_cast<double>(hi) * 67108864.0
                             + static_cast<double>(lo)) / 9007199254740992.0;
        return a + unit * (b - a);
    }

    template <typename T>
    void shuffle(std::vector<T> &vec) {
        std::shuffle(vec.begin(), vec.end(), generator);
    }

    std::vector<int> randomInts(int n) {
        std::vector<int> ints(n);
        std::iota(ints.begin(), ints.end(), 0);
        shuffle(ints);
        return ints;
    }

    void randomIntsInto(int n, std::vector<int> &out) {
        out.resize(n);
        std::iota(out.begin(), out.end(), 0);
        shuffle(out);
    }
};

#endif