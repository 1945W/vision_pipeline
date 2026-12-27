#pragma once

#include <algorithm>

class CaptureRetryBackoff
{
public:
    static constexpr int InitialDelayMs = 250;
    static constexpr int MaximumDelayMs = 4000;

    int recordFailure()
    {
        currentDelayMs_ = nextDelayMs_;
        nextDelayMs_ = std::min(nextDelayMs_ * 2, MaximumDelayMs);
        return currentDelayMs_;
    }

    void reset()
    {
        currentDelayMs_ = 0;
        nextDelayMs_ = InitialDelayMs;
    }

    int currentDelayMs() const { return currentDelayMs_; }

private:
    int currentDelayMs_ = 0;
    int nextDelayMs_ = InitialDelayMs;
};
