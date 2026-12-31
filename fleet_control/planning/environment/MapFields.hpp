#pragma once

#include "planning/environment/MapAdapter.hpp"

#include <nlohmann/json.hpp>

#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace fleet_control::planning::environment::detail {

namespace traffic = traffic_planning_core;

// Ошибка чтения содержит путь до исходного поля, включая индекс в массиве редактора.
struct Field {
    const nlohmann::json& value;
    std::string path;

    [[noreturn]] void reject(MapError code = MapError::InvalidValue) const;
    [[nodiscard]] bool has(std::string_view key) const;
    [[nodiscard]] Field member(std::string_view key) const;
    [[nodiscard]] std::size_t count() const;
    [[nodiscard]] Field item(std::size_t index) const;
    [[nodiscard]] std::string text() const;
    [[nodiscard]] bool flag() const;
    [[nodiscard]] double number() const;
    [[nodiscard]] std::optional<double> optional_number(std::string_view key) const;
    void require_v1() const;
};

class MapFrame {
public:
    explicit MapFrame(const Field& body);
    [[nodiscard]] traffic::Point position(const Field& point) const;

private:
    traffic::Point origin_;
    double height_;
    double resolution_;
    double cosine_;
    double sine_;
};

std::vector<std::string> actions(const Field& object);
traffic::Node waypoint(const Field& point, const MapFrame& frame);
traffic::Station station(const Field& point, const MapFrame& frame);
traffic::Edge road(const Field& edge, const std::map<std::string, traffic::Point>& positions);
traffic::Zone zone(const Field& area, const MapFrame& frame);

} // namespace fleet_control::planning::environment::detail
