#include "missions/TurnSearch.hpp"

namespace traffic {

TurnSearch::TurnSearch(const BranchGuard& guard, const TurnRoutes::Bases& bases,
                       RouteAlternatives& search, const Read& read) {
    std::vector<AlternativeRequest> requests;
    for (const auto& [id, turn] : guard.turns) {
        if (!turn.active || !turn.order || turn.epoch != guard.epoch) continue;
        auto input = read(turn);
        if (!input) continue;
        // Запрос хранит ссылки. Сначала помещаем путь в устойчивый узел map.
        const auto it = groups_.try_emplace(id, std::move(input->routes), requests.size()).first;
        requests.push_back(it->second.routes.request(input->graph, input->router, bases));
    }
    // Пустой проход тоже нужен. Он удаляет поиск для исчезнувших заявок.
    batch_ = search.cycle(requests);
}

std::optional<TurnSearch::Options> TurnSearch::ready(const std::string& mission) const {
    const auto it = groups_.find(mission);
    if (it == groups_.end()) return {};
    const auto& group = it->second;
    const auto& result = batch_.results.at(group.index);
    if (result.pending || result.paths.empty()) return {};
    return Options{group.routes, result};
}

} // namespace traffic
