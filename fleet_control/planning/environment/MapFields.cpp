#include "MapFields.hpp"

#include <cmath>

namespace fleet_control::planning::environment::detail {

void Field::reject(MapError code) const {
    throw MapIssue{code, {}, path};
}

bool Field::has(std::string_view key) const {
    if (!value.is_object()) reject();
    return value.contains(key);
}

Field Field::member(std::string_view key) const {
    const auto name = path.empty() ? std::string{key} : path + "." + std::string{key};
    if (!has(key)) throw MapIssue{MapError::MissingField, {}, name};
    return {value.at(key), name};
}

std::size_t Field::count() const {
    if (!value.is_array()) reject();
    return value.size();
}

Field Field::item(std::size_t index) const {
    if (index >= count()) reject();
    return {value.at(index), path + "[" + std::to_string(index) + "]"};
}

std::string Field::text() const {
    if (!value.is_string() || value.get_ref<const std::string&>().empty()) reject();
    return value.get<std::string>();
}

bool Field::flag() const {
    if (!value.is_boolean()) reject();
    return value.get<bool>();
}

double Field::number() const {
    if (!value.is_number()) reject();
    const auto result = value.get<double>();
    if (!std::isfinite(result)) reject();
    return result;
}

std::optional<double> Field::optional_number(std::string_view key) const {
    if (!has(key)) return {};
    return member(key).number();
}

void Field::require_v1() const {
    const auto version = member("version");
    if (!version.value.is_number_integer() || version.value != 1) version.reject(MapError::UnsupportedVersion);
}

namespace {

double positive(const Field& field) {
    const double value = field.number();
    if (value <= 0.) field.reject();
    return value;
}

} // namespace

MapFrame::MapFrame(const Field& body) {
    positive(body.member("width"));
    height_ = positive(body.member("height"));
    const auto meta = body.member("meta");
    resolution_ = positive(meta.member("resolution"));
    const auto origin = meta.member("origin");
    if (origin.count() != 2 && origin.count() != 3) origin.reject();
    origin_ = {origin.item(0).number(), origin.item(1).number()};
    const auto angle = origin.count() == 3 ? origin.item(2).number() : 0.;
    cosine_ = std::cos(angle);
    sine_ = std::sin(angle);
}

traffic::Point MapFrame::position(const Field& point) const {
    const double x = point.member("u").number() * resolution_;
    const double y = (height_ - point.member("v").number()) * resolution_;
    return {origin_.x + (cosine_ * x - sine_ * y), origin_.y + (sine_ * x + cosine_ * y)};
}

std::vector<std::string> actions(const Field& object) {
    std::vector<std::string> result;
    if (!object.has("actions")) return result;
    const auto entries = object.member("actions");
    for (std::size_t i = 0; i < entries.count(); ++i)
        result.push_back(entries.item(i).member("actionType").text());
    return result;
}

} // namespace fleet_control::planning::environment::detail
