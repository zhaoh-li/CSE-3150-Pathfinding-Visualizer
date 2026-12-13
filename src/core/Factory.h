#pragma once
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace pf {

// Makes objects of a base class by name. Used for algorithms (A) and problem modes (B).
// It's a template, so its code is here in the header.
template <typename Base>
class Factory {                                                      // W3
public:
    using Maker = std::function<std::unique_ptr<Base>()>;

    // The same name again replaces the old maker
    void add(const std::string& name, Maker make) { makers_[name] = std::move(make); }

    // nullptr if the name is unknown
    std::unique_ptr<Base> create(const std::string& name) const {
        const auto it = makers_.find(name);
        return it == makers_.end() ? nullptr : it->second();
    }

    // Sorted, because std::map keeps its keys in order
    std::vector<std::string> names() const {
        std::vector<std::string> result;
        for (const auto& entry : makers_) result.push_back(entry.first);
        return result;
    }

private:
    std::map<std::string, Maker> makers_;
};

}
