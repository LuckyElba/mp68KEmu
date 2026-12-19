#pragma once

#include <functional>
#include <print>
#include <source_location>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace m68k_test
{
struct TestCase
{
    std::string name;
    std::function<void()> fn;
};

inline std::vector<TestCase>& registry()
{
    static std::vector<TestCase> tests;
    return tests;
}

struct Registrar
{
    Registrar(std::string name, std::function<void()> fn)
    {
        registry().push_back(TestCase{std::move(name), std::move(fn)});
    }
};

class AssertionFailure final : public std::runtime_error
{
public:
    using std::runtime_error::runtime_error;
};

template <typename A, typename B>
void expect_eq(const A& actual, const B& expected, std::string_view expr_a, std::string_view expr_b,
    const std::source_location& loc = std::source_location::current())
{
    if (!(actual == expected))
    {
        std::ostringstream oss;
        oss << loc.file_name() << ":" << loc.line() << " EXPECT_EQ failed: " << expr_a << " == " << expr_b
            << " (actual=" << actual << ", expected=" << expected << ")";
        throw AssertionFailure(oss.str());
    }
}

inline void expect_true(bool cond, std::string_view expr,
    const std::source_location& loc = std::source_location::current())
{
    if (!cond)
    {
        std::ostringstream oss;
        oss << loc.file_name() << ":" << loc.line() << " EXPECT_TRUE failed: " << expr;
        throw AssertionFailure(oss.str());
    }
}

inline void expect_false(bool cond, std::string_view expr,
    const std::source_location& loc = std::source_location::current())
{
    if (cond)
    {
        std::ostringstream oss;
        oss << loc.file_name() << ":" << loc.line() << " EXPECT_FALSE failed: " << expr;
        throw AssertionFailure(oss.str());
    }
}
} // namespace m68k_test

#define M68K_TEST(name) \
    static void test_fn_##name(); \
    static ::m68k_test::Registrar reg_##name(#name, &test_fn_##name); \
    static void test_fn_##name()

#define EXPECT_EQ(a, b) ::m68k_test::expect_eq((a), (b), #a, #b)
#define EXPECT_TRUE(cond) ::m68k_test::expect_true(static_cast<bool>(cond), #cond)
#define EXPECT_FALSE(cond) ::m68k_test::expect_false(static_cast<bool>(cond), #cond)
