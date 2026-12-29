#pragma once

#include "traffic_planning_core/model/Geometry.hpp"

namespace traffic_planning_core::geometry {

long double turn(Point a, Point b, Point c);
bool between(Point a, Point b, Point c);
bool intersects(Point a, Point b, Point c, Point d);
bool simple_polygon(const Polygon& points);
bool touches_polygon(Point a, Point b, const Polygon& polygon);
bool within_distance(const Polygon& first, const Polygon& second, double margin);
Polygon convex_hull(Polygon points);
Polygon transform(const Polygon& shape, Pose pose);

} // namespace traffic_planning_core::geometry
