#pragma once
#include <chrono>
#include <utility>

namespace pf {

// Adds the time between its creation and the end of its scope to `total`, in microseconds.
// One line at the top of a function times all of it, whichever return it leaves through.
class ScopedTimer {                                // W2
public:
    explicit ScopedTimer(double& total) : total_(total), begin_(Clock::now()) {}
    ~ScopedTimer() { total_ += std::chrono::duration<double, std::micro>(Clock::now() - begin_).count(); }
    ScopedTimer(const ScopedTimer&) = delete;
    ScopedTimer& operator=(const ScopedTimer&) = delete;
private:
    using Clock = std::chrono::steady_clock;       // never jumps, unlike the wall clock
    double& total_;
    Clock::time_point begin_;
};

// Times one call in microseconds, e.g. double us = timeIt([&] { path = findPath(...); });
template <typename F>
double timeIt(F&& f) {                             // W2
    double micros = 0;
    {
        ScopedTimer timer(micros);
        std::forward<F>(f)();
    }
    return micros;
}

}
