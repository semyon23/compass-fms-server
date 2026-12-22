#include "ExtensionCommand.hpp"

fms::dispatch::v1::ExtendMissionRequest ExtensionCommand::prepare(
    const std::string& mission, std::size_t step, const fms::v1::MoveProgress& previous, std::size_t nodes) {
    constexpr auto max = std::numeric_limits<std::uint32_t>::max();
    if (nodes > max || previous.revision() == max)
        throw std::invalid_argument("extension index overflow");
    fms::dispatch::v1::ExtendMissionRequest request;
    request.set_mission_id(mission);
    request.set_move_node_id("s" + std::to_string(step));
    request.set_revision(previous.revision() + 1);
    request.set_released_nodes(static_cast<std::uint32_t>(nodes));
    return request;
}

ExtensionCommand::ExtensionCommand(fms::dispatch::v1::ExtendMissionRequest request,
                                   const fms::v1::MoveProgress& previous,
                                   std::optional<traffic::GrantTiming> timing)
    : request_(std::move(request)), timing_(timing) {

    if (request_.mission_id().empty() ||
        request_.move_node_id().empty() ||
        previous.released_nodes() == 0 ||
        previous.released_nodes() > previous.total_nodes() ||
        previous.revision() != previous.confirmed_revision() ||
        !previous.update_rejected().empty() ||
        previous.revision() ==
            std::numeric_limits<std::uint32_t>::max() ||
        request_.revision() != previous.revision() + 1) {
        throw std::invalid_argument(
            "invalid extension command or unconfirmed previous base");
    }

    const auto released = previous.released_nodes();
    released_nodes_ = request_.has_released_nodes() ? request_.released_nodes() : released;
    std::uint64_t total = previous.total_nodes();
    if (request_.has_replace_tail()) {
        const auto& tail = request_.replace_tail();
        const auto anchor = tail.from_index();
        if (released == total || !previous.waiting_for_release() || previous.last_node_index() != released - 1 ||
            anchor < released - 1 || anchor >= total || tail.edges_size() != tail.nodes_size()) {
            throw std::invalid_argument("invalid route replacement at the end of the base");
        }
        // Считаем узлы с сохранённой точкой стыка. Выдача может остаться прежней.
        total = std::uint64_t{anchor} + 1 + tail.nodes_size();
    } else if (released_nodes_ <= released) {
        throw std::invalid_argument("an extension without a replacement must release new nodes");
    }
    if (released_nodes_ < released || released_nodes_ > total ||
        total > std::numeric_limits<std::uint32_t>::max()) {
        throw std::invalid_argument("extension changes the already issued base or exceeds the route");
    }
    total_nodes_ = static_cast<std::uint32_t>(total);
}

void ExtensionCommand::block(std::string reason) {
    if (state_ == State::Confirmed || state_ == State::Blocked) {
        return;
    }

    reason_ = std::move(reason);
    state_ = State::Blocked;
}

void ExtensionCommand::observe(const fms::v1::MoveProgress &progress) {
    if (state_ == State::Confirmed || state_ == State::Blocked) {
        return;
    }

    if (progress.revision() < request_.revision()) {
        return;
    }

    if (progress.revision() != request_.revision() ||
        progress.released_nodes() != released_nodes_ ||
        progress.total_nodes() != total_nodes_ ||
        progress.confirmed_revision() > progress.revision()) {
        block("extension progress differs from saved command");
        return;
        }

    if (!progress.update_rejected().empty()) {
        block(progress.update_rejected());
        return;
    }

    state_ = progress.confirmed_revision() == request_.revision()
        ? State::Confirmed
        : State::RobotPending;
}

bool ExtensionCommand::install_tail(const fms::v1::MoveProgress& progress,
                                    std::vector<std::string>& nodes,
                                    std::vector<std::string>& edges) const {
    if (!request_.has_replace_tail() || state_ != State::Confirmed ||
        progress.revision() != request_.revision() || progress.confirmed_revision() != request_.revision() ||
        progress.total_nodes() != total_nodes_ || progress.released_nodes() != released_nodes_ ||
        progress.last_node_index() >= released_nodes_ || !progress.update_rejected().empty()) return false;

    const auto& tail = request_.replace_tail();
    const auto anchor = tail.from_index();
    if (anchor >= nodes.size() || progress.last_node_index() < anchor ||
        edges.size() + 1 != nodes.size()) return false;

    // Префикс остаётся на своих индексах, весь новый остаток берём из отправленной команды.
    std::vector<std::string> next_nodes(nodes.begin(), nodes.begin() + anchor + 1);
    std::vector<std::string> next_edges(edges.begin(), edges.begin() + anchor);
    for (const auto& node : tail.nodes()) next_nodes.push_back(node.node_id());
    for (const auto& edge : tail.edges()) next_edges.push_back(edge.edge_id());
    if (next_nodes.back() != nodes.back() || next_nodes[progress.last_node_index()] != progress.last_node_id())
        return false;

    nodes.swap(next_nodes);
    edges.swap(next_edges);
    return true;
}

const std::string &ExtensionCommand::reason() const {
    return reason_;
}

const fms::dispatch::v1::ExtendMissionRequest& ExtensionCommand::request() const {
    return request_;
}

ExtensionCommand::State ExtensionCommand::state() const {
    return state_;
}
