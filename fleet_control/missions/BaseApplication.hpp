#pragma once

#include "missions/BaseManager.hpp"
#include "missions/PassReservations.hpp"

namespace traffic {

// Ссылки действуют до конца синхронного прохода. Это резерв, подтверждение от робота ещё впереди.
struct AppliedBase {
    const ProtectedRoute& route;
    const ExtensionCommand& command;
};
using BaseResult = std::optional<AppliedBase>;

// Во время восстановления нет полного снимка. Допуск и установка команды остаются общими.
struct BaseApplication {
    BaseManager& manager;
    PassReservations* pass;

    [[nodiscard]] BaseResult apply(BaseGrant& grant, const BaseGrant::Progress& previous,
                                   std::uint32_t attempt, GrantDecision decision, auto&& admit) const {
        const bool recovery = decision.kind == GrantKind::Recovery;
        if (recovery != (pass == nullptr)) return {};

        const auto id = grant.request.mission_id();
        const auto held = manager.routes().find(grant.route.robot);
        if (held == manager.routes().end() || manager.commands().contains(id)) return {};
        const auto& base = held->second;
        if (pass && !pass->can_record(base)) return {};

        // Допуск может укоротить base. До его завершения не меняем ни один резерв.
        auto guards = admit();
        if (!guards) return {};
        // Подготовим копию до записи команды. После записи достаточно перемещения.
        auto accepted = pass ? std::optional(grant.route) : std::nullopt;
        if (!manager.reserve(std::move(grant), previous, attempt, decision, std::move(*guards)))
            return {};

        // BaseManager обновляет запись на месте. Следующая заявка должна видеть этот же участок.
        if (pass) pass->record(std::move(*accepted), previous.confirmed_revision());
        return AppliedBase{base, manager.commands().at(id)};
    }
};

} // namespace traffic
