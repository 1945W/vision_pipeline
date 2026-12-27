#include "capture/capture_backoff.h"

#include <array>
#include <iostream>
#include <stdexcept>

int main()
{
    CaptureRetryBackoff backoff;
    constexpr std::array<int, 5> expected{250, 500, 1000, 2000, 4000};
    for (const int delay : expected)
        if (backoff.recordFailure() != delay)
            throw std::runtime_error("Capture retry backoff progression is incorrect");
    if (backoff.recordFailure() != 4000)
        throw std::runtime_error("Capture retry backoff exceeded its maximum");
    backoff.reset();
    if (backoff.currentDelayMs() != 0 || backoff.recordFailure() != 250)
        throw std::runtime_error("Capture retry backoff did not reset after success");
    std::cout << "Pipeline diagnostics tests passed\n";
    return 0;
}
