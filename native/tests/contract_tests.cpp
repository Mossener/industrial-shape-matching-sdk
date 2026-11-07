#include "industrial_shape_native.h"
#include <algorithm>
#include <array>
#include <climits>
#include <cstdint>
#include <exception>
#include <iostream>
#include <random>
#include <stdexcept>
#include <thread>
#include <vector>

namespace {
constexpr int32_t untouched = 0x12345678;
int checks = 0;
void require(bool condition, const char* message) {
    ++checks;
    if (!condition) throw std::runtime_error(message);
}
struct Input {
    int width = 17, height = 13, wanted = 4;
    int min_x = 0, max_x = 16, min_y = 0, max_y = 12;
    std::vector<uint8_t> code = std::vector<uint8_t>(17 * 13, 0);
    std::vector<uint8_t> weights = std::vector<uint8_t>(180, 10);
    std::vector<int32_t> rows{0}, dx{0}, dy{0};
    std::vector<int32_t> hx{4, 8, 12, 4}, hy{4, 4, 4, 9};
    int call(std::vector<int32_t>& result) const {
        return cvp_vendor_local_topk_v1(code.data(), static_cast<int>(code.size()), width, height,
            weights.data(), static_cast<int>(weights.size()), rows.data(), dx.data(), dy.data(),
            static_cast<int>(rows.size()), hx.data(), hy.data(), static_cast<int>(hx.size()), wanted,
            min_x, max_x, min_y, max_y, result.data(), static_cast<int>(result.size()));
    }
};

// Deliberately simple independent oracle: direct bounds-checked point lookup
// for every pixel, then stable row-major maximum and ordered center suppression.
std::vector<int32_t> reference(const Input& in) {
    std::vector<int32_t> result;
    for (size_t h = 0; h < in.hx.size(); ++h) {
        int best = -1, bx = in.hx[h], by = in.hy[h];
        const int64_t left = std::max<int64_t>(in.min_x, int64_t(in.hx[h]) - 2);
        const int64_t right = std::min<int64_t>(in.max_x, int64_t(in.hx[h]) + 2);
        const int64_t top = std::max<int64_t>(in.min_y, int64_t(in.hy[h]) - 2);
        const int64_t bottom = std::min<int64_t>(in.max_y, int64_t(in.hy[h]) + 2);
        for (int64_t y = top; y <= bottom; ++y) {
            for (int64_t x = left; x <= right; ++x) {
                int score = 0;
                for (size_t k = 0; k < in.rows.size(); ++k) {
                    const int64_t px = x + in.dx[k], py = y + in.dy[k];
                    if (px < 0 || py < 0 || px >= in.width || py >= in.height) continue;
                    const unsigned code = in.code[static_cast<size_t>(py * in.width + px)];
                    if (code < 180) score += in.weights[static_cast<size_t>(in.rows[k]) + code];
                }
                if (score > best) { best = score; bx = static_cast<int>(x); by = static_cast<int>(y); }
            }
        }
        bool duplicate = false;
        for (size_t n = 0; n < result.size(); n += 3) {
            const int64_t x = int64_t(bx) - result[n + 1], y = int64_t(by) - result[n + 2];
            if (x >= -2 && x <= 2 && y >= -2 && y <= 2) duplicate = true;
        }
        if (!duplicate) result.insert(result.end(), {best, bx, by});
        if (result.size() / 3 >= static_cast<size_t>(in.wanted)) break;
    }
    return result;
}
bool equivalent(const Input& in) {
    const auto expected = reference(in);
    std::vector<int32_t> actual(std::min(in.wanted, static_cast<int>(in.hx.size())) * 3 + 6, untouched);
    const int kept = in.call(actual);
    if (kept < 0 || static_cast<size_t>(kept) * 3 != expected.size()) return false;
    if (!std::equal(expected.begin(), expected.end(), actual.begin())) return false;
    return std::all_of(actual.begin() + kept * 3, actual.end(), [](int32_t x) { return x == untouched; });
}
void deterministic_cases() {
    Input in;
    require(equivalent(in), "constant table ties and ordered suppression");
    std::vector<int32_t> result(18, untouched);
    require(in.call(result) == 4 && result[1] == 2 && result[2] == 2, "first row-major tie wins");
    in.hx = {0, 16, -2, 20}; in.hy = {0, 12, 6, 6}; in.dx = {-2}; in.dy = {3};
    require(equivalent(in), "border and completely off-image feature contributions");
    std::fill(in.code.begin(), in.code.end(), 255);
    require(equivalent(in), "invalid direction codes contribute zero");
    in.hx = {INT_MAX - 2, INT_MIN + 2}; in.hy = {INT_MAX - 2, INT_MIN + 2};
    in.min_x = INT_MIN; in.max_x = INT_MAX; in.min_y = INT_MIN; in.max_y = INT_MAX;
    require(equivalent(in), "extreme valid neighborhood endpoints");
    in.min_x = 5; in.max_x = -5;
    require(equivalent(in), "empty local windows preserve score minus one and original hit");
}

void invalid_contract() {
    Input in;
    std::vector<int32_t> out(18, untouched);
    auto rejected = [&](int count) {
        require(count == -1, "invalid input rejected");
        require(std::all_of(out.begin(), out.end(), [](int32_t x) { return x == untouched; }),
            "rejection leaves output unchanged");
    };
    // Corrupt each independently length-delimited dimension or budget.
    in.width = 0; rejected(in.call(out)); in.width = 17;
    in.height = 0; rejected(in.call(out)); in.height = 13;
    in.code.pop_back(); rejected(in.call(out)); in.code.push_back(0);
    in.wanted = 0; rejected(in.call(out)); in.wanted = 513; rejected(in.call(out)); in.wanted = 4;
    in.rows[0] = -1; rejected(in.call(out)); in.rows[0] = INT_MAX; rejected(in.call(out)); in.rows[0] = 0;
    in.weights.pop_back(); rejected(in.call(out)); in.weights.push_back(10);
    in.dy[0] = INT_MAX; rejected(in.call(out)); in.dy[0] = 0;
    in.hx[0] = INT_MAX; rejected(in.call(out)); in.hx[0] = 4;
    in.hy[0] = INT_MIN; rejected(in.call(out)); in.hy[0] = 4;
    out.resize(3); rejected(in.call(out)); out.resize(18, untouched);
    for (int pointer = 0; pointer < 9; ++pointer) {
        rejected(cvp_vendor_local_topk_v1(pointer == 0 ? nullptr : in.code.data(), 221, 17, 13,
            pointer == 1 ? nullptr : in.weights.data(), 180,
            pointer == 2 ? nullptr : in.rows.data(), pointer == 3 ? nullptr : in.dx.data(),
            pointer == 4 ? nullptr : in.dy.data(), 1,
            pointer == 5 ? nullptr : in.hx.data(), pointer == 6 ? nullptr : in.hy.data(),
            4, 4, 0, 16, 0, 12, pointer == 7 ? nullptr : out.data(), pointer == 8 ? 0 : 18));
    }
    rejected(cvp_vendor_local_topk_v1(in.code.data(), 221, 17, 13, in.weights.data(), 180,
        in.rows.data(), in.dx.data(), in.dy.data(), 0, in.hx.data(), in.hy.data(), 4, 4,
        0, 16, 0, 12, out.data(), 18));
    rejected(cvp_vendor_local_topk_v1(in.code.data(), 221, 17, 13, in.weights.data(), 180,
        in.rows.data(), in.dx.data(), in.dy.data(), 4097, in.hx.data(), in.hy.data(), 4, 4,
        0, 16, 0, 12, out.data(), 18));
    rejected(cvp_vendor_local_topk_v1(in.code.data(), 221, 17, 13, in.weights.data(), 180,
        in.rows.data(), in.dx.data(), in.dy.data(), 1, in.hx.data(), in.hy.data(), 0, 4,
        0, 16, 0, 12, out.data(), 18));
    rejected(cvp_vendor_local_topk_v1(in.code.data(), 221, 17, 13, in.weights.data(), 180,
        in.rows.data(), in.dx.data(), in.dy.data(), 1, in.hx.data(), in.hy.data(), 513, 4,
        0, 16, 0, 12, out.data(), 18));
}

Input random_input(std::mt19937& random, int points) {
    Input in;
    in.width = 5 + static_cast<int>(random() % 40); in.height = 5 + static_cast<int>(random() % 35);
    in.min_x = -4; in.max_x = in.width + 4; in.min_y = -4; in.max_y = in.height + 4;
    in.code.resize(in.width * in.height);
    for (auto& c : in.code) c = static_cast<uint8_t>(random() % 256);
    in.weights.resize(180 * 7);
    for (auto& w : in.weights) w = static_cast<uint8_t>(random() % 256);
    in.rows.resize(points); in.dx.resize(points); in.dy.resize(points);
    for (int n = 0; n < points; ++n) {
        in.rows[n] = static_cast<int>(random() % 7) * 180;
        in.dx[n] = static_cast<int>(random() % 13) - 6;
        in.dy[n] = static_cast<int>(random() % 13) - 6;
    }
    const int hits = 1 + static_cast<int>(random() % 24);
    in.hx.resize(hits); in.hy.resize(hits); in.wanted = 1 + static_cast<int>(random() % 12);
    for (int n = 0; n < hits; ++n) {
        in.hx[n] = static_cast<int>(random() % (in.width + 12)) - 6;
        in.hy[n] = static_cast<int>(random() % (in.height + 12)) - 6;
    }
    return in;
}
void randomized_cases() {
    std::mt19937 random(0x51A9C0DE);
    for (int points : {1, 4, 64, 255, 256, 257, 512, 4096}) {
        for (int repeat = 0; repeat < 24; ++repeat) {
            const auto in = random_input(random, points);
            require(equivalent(in), "random exact scalar parity across padded-table threshold");
        }
    }
}
void concurrent_cases() {
    std::array<bool, 8> ok{};
    std::vector<std::thread> jobs;
    for (size_t n = 0; n < ok.size(); ++n) jobs.emplace_back([&, n] {
        std::mt19937 random(static_cast<unsigned>(n + 37));
        bool pass = true;
        for (int repeat = 0; repeat < 12; ++repeat) pass = equivalent(random_input(random, 32 + int(n))) && pass;
        ok[n] = pass;
    });
    for (auto& job : jobs) job.join();
    for (bool pass : ok) require(pass, "concurrent independent calls preserve scalar results");
}
}

int main() {
    try {
        deterministic_cases(); invalid_contract(); randomized_cases(); concurrent_cases();
        std::cout << "PASS " << checks << " checks; 192 seeded random cases; 96 concurrent cases\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL after " << checks << " checks: " << error.what() << '\n';
        return 1;
    }
}
