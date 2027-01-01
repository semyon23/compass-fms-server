#ifndef FLEETMANAGERSYSTEM_DRAFT_MAP_HPP
#define FLEETMANAGERSYSTEM_DRAFT_MAP_HPP

#pragma once

#include <cstdint>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

// Координаты и связи черновика для редактора. Движение использует только подготовленную сеть ядра.
struct DraftNode {
    std::string id;
    double x = 0;                                // м, координаты карты
    double y = 0;
    std::optional<double> theta;                 // рад; нет — любая ориентация
    bool station = false;
    bool has_edges = false;                      // есть входящие или исходящие рёбра
    std::vector<uint32_t> interaction_nodes;     // станция: узлы, с которых к ней подъезжают
};

struct DraftEdge {
    uint32_t from = 0;                           // направленное ребро from → to
    uint32_t to = 0;                             // двусторонняя дорога содержит два ребра
    std::optional<double> max_speed;             // м/с
};

struct DraftMap {
    std::string map_id;
    uint32_t version = 0;
    std::vector<DraftNode> nodes;                             // waypoints, потом stations
    std::vector<DraftEdge> edges;
    std::unordered_map<std::string, uint32_t> node_index;     // id → номер

    std::optional<uint32_t> find_node(const std::string& id) const;

    // Куда приехать, чтобы «быть на» узле: сам узел — waypoint или станция с рёбрами;
    // станция без рёбер — её узлы взаимодействия (поиск выберет ближайший)
    std::vector<uint32_t> arrival_nodes(uint32_t node) const;
};

struct MapProblem {
    std::string object_type;
    std::string object_id;
    std::string field;
    std::string code;
    std::string related{};
    bool draft{};
};

struct MapCheck {
    std::vector<MapProblem> issues{};
    std::vector<std::string> errors;     // карту не сохранить: по ней не построить маршрут
    std::vector<std::string> warnings;   // сохранить можно
};

// Документ редактора: width, height, meta, waypoints, edges, stations, ...
MapCheck validate_map(const nlohmann::json& body);

// Только для документа, в котором validate_map не нашёл ошибок
DraftMap read_draft(const std::string& map_id, uint32_t version, const nlohmann::json& body);

#endif //FLEETMANAGERSYSTEM_DRAFT_MAP_HPP
