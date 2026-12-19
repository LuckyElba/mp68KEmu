#include "test_harness.hpp"

#include <cstdio>
#include <exception>
#include <print>

int main()
{
    const auto& tests = m68k_test::registry();
    int passed = 0;
    int failed = 0;

    for (const auto& tc : tests)
    {
        std::println("Running {}...", tc.name);
        std::fflush(stdout);
        try
        {
            tc.fn();
            ++passed;
            std::println("[PASS] {}", tc.name);
        }
        catch (const std::exception& ex)
        {
            ++failed;
            std::println(stderr, "[FAIL] {}: {}", tc.name, ex.what());
        }
    }

    std::println("Executed {} tests: {} passed, {} failed.", tests.size(), passed, failed);
    return (failed == 0) ? 0 : 1;
}
