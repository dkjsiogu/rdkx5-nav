#pragma once

// 极小的测试框架 (够用即可, 不引入第三方库, 交叉编译零麻烦)。

#include <cmath>
#include <cstdio>
#include <iostream>
#include <vector>

namespace testing {

struct Case {
  const char* name;
  void (*run)();
};
inline std::vector<Case>& cases() {
  static std::vector<Case> all;
  return all;
}
inline int& failures() {
  static int count = 0;
  return count;
}
struct Register {
  Register(const char* name, void (*run)()) { cases().push_back({name, run}); }
};

inline int run_all() {
  int failed = 0;
  for (const auto& c : cases()) {
    const int before = failures();
    c.run();
    const bool ok = failures() == before;
    failed += !ok;
    std::printf("[%s] %s\n", ok ? " OK " : "FAIL", c.name);
  }
  std::printf("%zu 项, 失败 %d\n", cases().size(), failed);
  return failed ? 1 : 0;
}

}  // namespace testing

#define TEST(suite, name)                                                   \
  static void suite##_##name();                                             \
  static const ::testing::Register suite##_##name##_register(#suite "." #name, &suite##_##name); \
  static void suite##_##name()

#define RDK_CHECK_(ok, text, on_fail)                                    \
  do {                                                                   \
    if (!(ok)) {                                                         \
      ++::testing::failures();                                           \
      std::cout << __FILE__ << ":" << __LINE__ << ": " << text << "\n";  \
      on_fail;                                                           \
    }                                                                    \
  } while (0)

#define RDK_BINARY_(a, op, b, on_fail)                                                    \
  do {                                                                                    \
    const auto va = (a);                                                                  \
    const auto vb = (b);                                                                  \
    RDK_CHECK_(va op vb, #a " " #op " " #b " 不成立: " << va << " vs " << vb, on_fail);    \
  } while (0)

#define EXPECT_TRUE(x) RDK_CHECK_((x), #x " 应为真", (void)0)
#define EXPECT_FALSE(x) RDK_CHECK_(!(x), #x " 应为假", (void)0)
#define ASSERT_TRUE(x) RDK_CHECK_((x), #x " 应为真", return)
#define EXPECT_EQ(a, b) RDK_BINARY_(a, ==, b, (void)0)
#define EXPECT_GE(a, b) RDK_BINARY_(a, >=, b, (void)0)
#define EXPECT_GT(a, b) RDK_BINARY_(a, >, b, (void)0)
#define EXPECT_LE(a, b) RDK_BINARY_(a, <=, b, (void)0)
#define EXPECT_LT(a, b) RDK_BINARY_(a, <, b, (void)0)
#define ASSERT_GE(a, b) RDK_BINARY_(a, >=, b, return)
#define EXPECT_NEAR(a, b, tol)                                                                 \
  do {                                                                                         \
    const double va = (a), vb = (b);                                                           \
    RDK_CHECK_(std::abs(va - vb) <= (tol), #a " 离 " #b " 超过 " #tol ": " << va << " vs " << vb, (void)0); \
  } while (0)

#define RDK_TEST_MAIN() \
  int main() { return ::testing::run_all(); }
