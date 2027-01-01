#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>

// Используется только в потоке Control. Удерживаем право на карту и во время co_await.
class MapAccess {
    struct Entry {
        unsigned readers{};
        bool writing{};
        bool uncertain{};
        bool unused() const { return !readers && !writing && !uncertain; }
    };
    using Entries = std::map<std::string, Entry>;
    std::shared_ptr<Entries> entries_ = std::make_shared<Entries>();

public:
    class Lease {
        friend class MapAccess;
        Lease(std::shared_ptr<Entries> owner, Entries::iterator it) : owner_(std::move(owner)), entry_(it) {}
        // Корутина может быть уничтожена при остановке io_context уже после MapStore.
        std::shared_ptr<Entries> owner_;
        Entries::iterator entry_;

    public:
        Lease(Lease&&) noexcept = default;
        ~Lease() {
            if (!owner_) return;
            auto& entry = entry_->second;
            if (entry.writing) entry.writing = false;
            else --entry.readers;
            if (entry.unused()) owner_->erase(entry_);
        }
    };

    [[nodiscard]] std::optional<Lease> position(const std::string& id) {
        const auto it = entries_->try_emplace(id).first;
        auto& entry = it->second;
        if (entry.writing || entry.uncertain) return {};
        ++entry.readers;
        return Lease{entries_, it};
    }

    [[nodiscard]] std::optional<Lease> edit(const std::string& id) {
        const auto it = entries_->try_emplace(id).first;
        if (!it->second.unused()) return {};
        it->second.writing = true;
        return Lease{entries_, it};
    }

    [[nodiscard]] bool editing(const std::string& id) const {
        const auto it = entries_->find(id);
        return it != entries_->end() && it->second.writing;
    }

    [[nodiscard]] bool uncertain(const std::string& id) const {
        const auto it = entries_->find(id);
        return it != entries_->end() && it->second.uncertain;
    }

    void mark_uncertain(const std::string& id) { (*entries_)[id].uncertain = true; }

    void reconciled(const std::string& id) {
        const auto it = entries_->find(id);
        if (it == entries_->end()) return;
        it->second.uncertain = false;
        if (it->second.unused()) entries_->erase(it);
    }
};
