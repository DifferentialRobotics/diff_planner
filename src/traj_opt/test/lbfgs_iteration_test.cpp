#include <gtest/gtest.h>
#include <optimizer/lbfgs.hpp>

namespace {
constexpr int kMaxIterations = 200;

// From 1 + offset, the first step lands near offset. With offset = 1e-9,
// later steps satisfy the line search but have y^T s below DBL_EPSILON.
double flatMinimum(void *, const double *x, double *g, int)
{
    const double x2 = x[0] * x[0];
    g[0] = x[0] * (1.5 + 8.5 * x2);
    return 1.0 + x2 * (0.75 + 2.125 * x2);
}

int solve(int past, int &iterations, double offset = 1.0e-9, double tolerance = 0.0)
{
    lbfgs::lbfgs_parameter_t params;
    lbfgs::lbfgs_load_default_parameters(&params);
    params.g_epsilon = tolerance;
    params.max_iterations = kMaxIterations;
    params.past = past;
    params.delta = 1.0e-2;

    // Unlike the progress callback, the step bound is queried once per outer iteration.
    auto countStep = [](void *data, const double *, const double *, int) {
        // Stop a broken solver on its first attempt to exceed the budget.
        int &count = *static_cast<int *>(data);
        return ++count <= kMaxIterations ? 1.0e20 : 0.0;
    };
    double x = 1.0 + offset;
    return lbfgs::lbfgs_optimize(1, &x, nullptr, flatMinimum, countStep, nullptr, &iterations, &params);
}

TEST(LbfgsIteration, SkippedUpdatesCountTowardsLimit)
{
    int iterations = 0;
    EXPECT_EQ(lbfgs::LBFGSERR_MAXIMUMITERATION, solve(0, iterations));
    EXPECT_EQ(kMaxIterations, iterations);
}

TEST(LbfgsIteration, SkippedUpdatesAdvanceCostHistory)
{
    int iterations = 0;
    EXPECT_EQ(lbfgs::LBFGS_STOP, solve(3, iterations));
    EXPECT_EQ(4, iterations);
}

TEST(LbfgsIteration, AcceptedUpdateAfterSkipUsesOnlyValidHistory)
{
    // At this offset the second pair is skipped, but the third is accepted.
    int iterations = 0;
    EXPECT_EQ(lbfgs::LBFGS_CONVERGENCE, solve(0, iterations, 1.5e-8, 1.0e-15));
    EXPECT_EQ(4, iterations);
}
}  // namespace

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
