#include "include/motion/RobotDriveController.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

RobotDriveController::RobotDriveController(MotionConfig config, const InitialStateConfig& initial) : config_(config) {
    set_pose(initial.x, initial.y, initial.theta);
}

void RobotDriveController::set_path(std::vector<DriveWaypoint> wps){
    path_.assign(wps.begin(), wps.end());
    if (!path_.empty())
        path_.back().stop = true;
}

void RobotDriveController::append_path(std::vector<DriveWaypoint> wps){
    if (wps.empty())
        return;

    // По VDA 5050 первая вершина order update совпадает с последней вершиной
    // прошлой base. Если робот ещё не доехал до неё, она уже в очереди:
    // обновляем её параметры и не дублируем.
    if (!path_.empty() && path_.back().node_id == wps.front().node_id) {
        // Стыковочный узел уже хранит лимит выданного входящего ребра.
        path_.back().stop = wps.front().stop;
        path_.back().theta = wps.front().theta;
        wps.erase(wps.begin());
    }
    path_.insert(path_.end(), wps.begin(), wps.end());
    if (!path_.empty())
        path_.back().stop = true;
}

void RobotDriveController::set_target(double x, double y, std::optional<double> theta,const std::string& node_id){
    set_path({DriveWaypoint{x, y, node_id, true, theta}});
}

void RobotDriveController::standstill(){
    path_.clear();
    speed_ = 0.0;
    omega_ = 0.0;
    vx_ = 0.0;
    vy_ = 0.0;
}

bool RobotDriveController::path_finished() const{
    return path_.empty();
}

std::size_t RobotDriveController::remaining_nodes() const{
    return path_.size();
}

void RobotDriveController::set_on_node_reached(NodeReachedCallback cb){
    on_node_reached_ = std::move(cb);
}

double RobotDriveController::normalize_angle(double a){
    constexpr double pi = std::numbers::pi;
    a = std::fmod(a + pi, 2.0 * pi);
    if (a < 0.0)
        a += 2.0 * pi;
    return a - pi;
}

double RobotDriveController::remaining_to_stop() const{
    double d = 0.0;
    double px = x_, py = y_;
    for (const auto& wp : path_) {
        d += std::hypot(wp.x - px, wp.y - py);
        if (wp.stop)
            break;
        px = wp.x;
        py = wp.y;
    }
    return d;
}

// Допустимая скорость прохождения вершины path_[i] с учётом угла поворота
double RobotDriveController::corner_speed(std::size_t i) const{
    if (i >= path_.size() || path_[i].stop || i + 1 >= path_.size())
        return 0.0;

    const double px = (i == 0) ? x_ : path_[i - 1].x;
    const double py = (i == 0) ? y_ : path_[i - 1].y;
    const auto& a = path_[i];
    const auto& b = path_[i + 1];

    const double h_in = std::atan2(a.y - py, a.x - px);
    const double h_out = std::atan2(b.y - a.y, b.x - a.x);
    const double turn = std::abs(normalize_angle(h_out - h_in));  // 0 — прямо, PI — разворот

    // прямо -> max_speed, 90° -> ~0.7 max_speed, разворот -> min_corner_speed
    return std::max(config_.max_speed * std::cos(turn / 2.0), config_.min_corner_speed);
}

double RobotDriveController::edge_speed_limit(const DriveWaypoint& waypoint) const {
    return std::min(config_.max_speed, waypoint.maximum_speed.value_or(config_.max_speed));
}

double RobotDriveController::speed_limit_ahead(double dt) const {
    double limit = edge_speed_limit(path_.front());
    const double dv = config_.max_accel * dt;
    double distance = 0.0;
    double previous_radius = 0.0;
    double x = x_;
    double y = y_;

    for (std::size_t i = 0; i + 1 < path_.size() && !path_[i].stop; ++i) {
        const auto& waypoint = path_[i];
        // Контроллер может перейти на следующее ребро внутри радиуса узла.
        // Берём самый ранний переход, который возможен при лимите этого ребра.
        const double radius = std::max(config_.switch_radius, edge_speed_limit(waypoint) * 0.5);
        distance += std::max(0.0, std::hypot(waypoint.x - x, waypoint.y - y) - previous_radius - radius);
        const double next_limit = edge_speed_limit(path_[i + 1]);
        if (next_limit < limit) {
            // За тик пройдём v * dt. После него нужен запас для торможения с v до next_limit.
            const double braking_speed = std::sqrt(dv * dv + next_limit * next_limit +
                                                   2.0 * config_.max_accel * distance) - dv;
            limit = std::min(limit, std::max(next_limit, braking_speed));
        }
        previous_radius = radius;
        x = waypoint.x;
        y = waypoint.y;
    }
    return limit;
}

// Проезжаем транзитные вершины: вошли в радиус переключения — берём следующую
void RobotDriveController::pass_transit_nodes(std::vector<std::string>& reached){
    while (!path_.empty() && !path_.front().stop) {
        auto& wp = path_.front();
        const double r = std::max(config_.switch_radius, speed_ * 0.5);  // на скорости раньше
        if (std::hypot(wp.x - x_, wp.y - y_) > r)
            break;
        if (path_.size() > 1 && speed_ > edge_speed_limit(path_[1]) + 1e-9) {
            // При позднем продлении сохраняем остановку перед более медленным ребром.
            wp.stop = true;
            break;
        }
        reached.push_back(wp.node_id);
        path_.pop_front();
    }
}


void RobotDriveController::update_position(double dt){
    if (dt <= 0.0)
        return;

    std::vector<std::string> reached;
    pass_transit_nodes(reached);

    double desired_speed = 0.0;
    double desired_omega = 0.0;
    const double max_dv = config_.max_accel * dt;

    if (!path_.empty()) {
        const auto& wp = path_.front();
        const double dx = wp.x - x_;
        const double dy = wp.y - y_;
        const double dist = std::hypot(dx, dy);
        const double bearing = normalize_angle(std::atan2(dy, dx) - theta_);

        // Для остановки применяем заданный линейный допуск даже после перелёта.
        const bool at_stop = wp.stop && dist <= config_.lin_tol;

        if (!at_stop) {
            // За текущий тик новая скорость действует целиком. Оставляем
            // путь на этот тик и на торможение после него:
            // v * dt + v² / (2 * max_accel) <= расстояние до остановки.
            const double v_stop = std::sqrt(max_dv * max_dv +
                                            2.0 * config_.max_accel * remaining_to_stop())
                                  - max_dv;

            // Допустимая скорость к моменту переключения транзитной вершины.
            const double v_corner = corner_speed(0);
            const double r = wp.stop ? 0.0 : std::max(config_.switch_radius, speed_ * 0.5);
            const double d_corner = std::max(0.0, dist - r);
            const double v_turn = std::sqrt(v_corner * v_corner + 2.0 * config_.max_accel * d_corner);

            desired_speed = std::min({speed_limit_ahead(dt), v_stop, v_turn})
                            * std::max(0.0, std::cos(bearing));
            // Даже в нескольких сантиметрах от цели робот должен иметь
            // возможность развернуться и доехать до неё.
            desired_omega = bearing * config_.k_omega;
        } else if (speed_ == 0.0) {
            // Сначала затормозить внутри допуска, затем довернуть на месте.
            const double angle_error = wp.theta ? normalize_angle(*wp.theta - theta_) : 0.0;
            if (std::abs(angle_error) <= config_.ang_tol) {
                reached.push_back(wp.node_id);
                path_.pop_front();
            } else {
                desired_omega = angle_error * config_.k_omega;
                if (std::abs(desired_omega) < 0.1)
                    desired_omega = std::copysign(0.1, angle_error);
                // Не перелететь нужный угол за один шаг.
                const double max_turn_rate = std::abs(angle_error) / dt;
                desired_omega = std::clamp(desired_omega, -max_turn_rate, max_turn_rate);
            }
        }
    }

    // Ограничение ускорения действует и при торможении внутри допуска.
    speed_ += std::clamp(desired_speed - speed_, -max_dv, max_dv);
    if (path_.empty() && std::abs(speed_) < 1e-3)
        speed_ = 0.0;

    omega_ = std::clamp(desired_omega, -config_.max_omega, config_.max_omega);
    vx_ = std::cos(theta_) * speed_;
    vy_ = std::sin(theta_) * speed_;
    x_ += vx_ * dt;
    y_ += vy_ * dt;
    theta_ = normalize_angle(theta_ + omega_ * dt);

    if (on_node_reached_)
        for (const auto& id : reached)
            on_node_reached_(id);
}


void RobotDriveController::set_pose(double x, double y, double theta){
    x_ = x;
    y_ = y;
    theta_ = normalize_angle(theta);
}

// void RobotDriveController::set_params(const DiffDriveParams& params){
//     p_ = params;
// }

double RobotDriveController::x() const      { return x_; }
double RobotDriveController::y() const      { return y_; }
double RobotDriveController::theta() const  { return theta_; }
double RobotDriveController::vx() const     { return vx_; }
double RobotDriveController::vy() const     { return vy_; }
double RobotDriveController::speed() const  { return speed_; }
double RobotDriveController::omega() const  { return omega_; }

bool RobotDriveController::is_moving() const{
    return std::abs(speed_) > 1e-3 || std::abs(omega_) > 1e-3;
}
