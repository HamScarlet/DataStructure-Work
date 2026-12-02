#pragma once

// 极简断言：不引第三方测试框架，失败只累加计数、由 main 决定返回码。

#include <cmath>
#include <iostream>
#include <string>

namespace test {
    inline int& failure_count() {
        static int value = 0;
        return value;
    }

    inline void check(bool ok, const char* expression, const char* file, int line) {
        if (!ok) {
            ++failure_count();
            std::cerr << file << ":" << line << "  失败：" << expression << "\n";
        }
    }

    inline bool close(double a, double b, double epsilon = 1e-9) {
        return std::fabs(a - b) <= epsilon;
    }

    inline int report(const char* name) {
        if (failure_count() == 0) {
            std::cout << name << "：全部通过\n";
            return 0;
        }
        std::cerr << name << "：" << failure_count() << " 项失败\n";
        return 1;
    }
} // namespace test

#define CHECK(expr) ::test::check((expr), #expr, __FILE__, __LINE__)
