#pragma once
#include <cassert>
#include <functional>
#include <utility>
#include <vector>

namespace pf {

// The project's own priority queue: a binary heap kept in a vector.
// Works like std::priority_queue (push, pop, top, empty, size), with one difference: the
// SMALLEST item (by Compare) is on top, so the default std::less already gives a min-heap.
//
// Layout: the item at index i has its parent at (i - 1) / 2 and its children at 2i + 1 and 2i + 2.
// Every parent is no bigger than its children, so the smallest item is always at index 0.
template <typename T, typename Compare = std::less<T>>
class MinHeap {                                                      // W3
public:
    void push(const T& value) {
        data_.push_back(value);
        siftUp(size() - 1);
    }

    void pop() {
        assert(!empty());
        data_.front() = std::move(data_.back());   // the last item fills the hole at the top...
        data_.pop_back();
        if (!empty()) siftDown(0);                 // ...then sinks to where it belongs
    }

    const T& top() const {
        assert(!empty());
        return data_.front();
    }

    bool empty() const { return data_.empty(); }
    int size() const { return static_cast<int>(data_.size()); }

private:
    // Swap upward while the item is smaller than its parent
    void siftUp(int i) {
        while (i > 0) {
            const int parent = (i - 1) / 2;
            if (!less_(data_[i], data_[parent])) break;
            std::swap(data_[i], data_[parent]);
            i = parent;
        }
    }

    // Swap downward with the smaller child while that child is smaller
    void siftDown(int i) {
        const int n = size();
        while (true) {
            int smallest = i;
            const int left = 2 * i + 1, right = 2 * i + 2;
            if (left < n && less_(data_[left], data_[smallest])) smallest = left;
            if (right < n && less_(data_[right], data_[smallest])) smallest = right;
            if (smallest == i) break;
            std::swap(data_[i], data_[smallest]);
            i = smallest;
        }
    }

    std::vector<T> data_;
    Compare less_;
};

}
