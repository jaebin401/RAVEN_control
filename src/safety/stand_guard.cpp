#include "raven_control/safety/stand_guard.hpp"

#include "raven_control/runtime/robot_state.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace raven_control::safety {
namespace {

using dynamics::JointVector;
using dynamics::Vector3;
using runtime::radians_per_degree;
constexpr auto home_tolerance_rad = 3.0 * radians_per_degree;

bool finite(const Vector3& values) noexcept
{
    return std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); });
}

double norm(const Vector3& vector) noexcept
{
    return std::hypot(vector[0], vector[1], vector[2]);
}

double dot(const Vector3& a, const Vector3& b) noexcept
{
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

Vector3 transform(const RigidPose& base, const Vector3& point) noexcept
{
    Vector3 result{};
    for (std::size_t i = 0; i < 3; ++i)
        result[i] = base.translation[i] + dot(base.rotation[i], point);
    return result;
}

RigidPose compose(const RigidPose& a, const RigidPose& b) noexcept
{
    RigidPose result;
    result.translation = transform(a, b.translation);
    for (std::size_t row = 0; row < 3; ++row)
        for (std::size_t col = 0; col < 3; ++col)
            result.rotation[row][col] = a.rotation[row][0]*b.rotation[0][col] +
                a.rotation[row][1]*b.rotation[1][col] + a.rotation[row][2]*b.rotation[2][col];
    return result;
}

RigidPose revolve(const Vector3& axis, double q) noexcept
{
    RigidPose result;
    const double c = std::cos(q);
    const double s = std::sin(q);
    for (std::size_t i = 0; i < 3; ++i)
        for (std::size_t j = 0; j < 3; ++j)
            result.rotation[i][j] = (i == j ? c : 0.0) + (1-c)*axis[i]*axis[j];
    result.rotation[0][1] -= s*axis[2];
    result.rotation[0][2] += s*axis[1];
    result.rotation[1][0] += s*axis[2];
    result.rotation[1][2] -= s*axis[0];
    result.rotation[2][0] -= s*axis[1];
    result.rotation[2][1] += s*axis[0];
    return result;
}

bool validPose(const RigidPose& pose) noexcept
{
    constexpr double epsilon = 1e-9;
    if (!finite(pose.translation) || norm(pose.translation) > 5.0)
        return false;
    for (std::size_t i = 0; i < 3; ++i) {
        if (!finite(pose.rotation[i]))
            return false;
        for (std::size_t j = 0; j <= i; ++j)
            if (std::abs(dot(pose.rotation[i], pose.rotation[j]) - (i == j ? 1.0 : 0.0)) > epsilon)
                return false;
    }
    return true;
}

}  // namespace

StandGuard::StandGuard(const StandGeometry& geometry, const StandKinematics& kinematics)
    : kinematics_(kinematics), table_z_m_(geometry.table_z_m),
      clearance_m_(geometry.required_clearance_m), access_j1_rad_(geometry.access_j1_rad)
{
    if (!(std::abs(table_z_m_) <= 5.0) || !(clearance_m_ > 0 && clearance_m_ <= 5.0) ||
        !(access_j1_rad_ >= -60*radians_per_degree && access_j1_rad_ <= -15*radians_per_degree) ||
        geometry.boxes.empty() || geometry.boxes.size() > 32)
        throw std::invalid_argument("Invalid stand measurement");

    for (std::size_t i = 0; i < 3; ++i) {
        if (!validPose(kinematics_.parent_to_joint[i]) ||
            !finite(kinematics_.axes[i]) || std::abs(norm(kinematics_.axes[i]) - 1.0) > 1e-9)
            throw std::invalid_argument("Invalid revolute kinematics");
    }
    for (const auto& box : geometry.boxes) {
        if (!(norm(box.center_m) <= 5.0) || !(norm(box.size_m) <= 10.0) || !std::isfinite(box.yaw_rad) ||
            std::any_of(box.size_m.begin(), box.size_m.end(), [](double size) { return size <= 0; }))
            throw std::invalid_argument("Invalid measured stand box");
        boxes_.push_back({box, std::cos(box.yaw_rad), std::sin(box.yaw_rad)});
    }

    for (std::size_t link = 0; link < links_.size(); ++link) {
        const auto& joint_to_link = kinematics_.joint_to_link[link];
        if (!validPose(joint_to_link) || geometry.links[link].empty() || geometry.links[link].size() > 32)
            throw std::invalid_argument("Invalid measured link envelope");
        for (const auto& capsule : geometry.links[link]) {
            Vector3 delta{};
            for (std::size_t axis = 0; axis < 3; ++axis)
                delta[axis] = capsule.b_m[axis] - capsule.a_m[axis];
            const double length = norm(delta);
            if (!(norm(capsule.a_m) <= 5.0) || !(norm(capsule.b_m) <= 5.0) ||
                !(capsule.radius_m > 0 && capsule.radius_m <= 5.0) || !(length <= 5.0))
                throw std::invalid_argument("Invalid measured link capsule");
            const auto steps = std::max(1U, static_cast<unsigned>(std::ceil(length / 0.020)));
            const double radius = std::hypot(capsule.radius_m, length / (2.0 * steps));
            for (unsigned i = 0; i <= steps; ++i) {
                Sphere sphere{capsule.a_m, radius, {}};
                for (std::size_t axis = 0; axis < 3; ++axis)
                    sphere.center_m[axis] += delta[axis] * i / steps;
                auto reach = norm(transform(joint_to_link, sphere.center_m)) + sphere.radius_m;
                // Joint 1 moves the upper arm. Joint 2 also moves the forearm.
                for (std::size_t j = link + 2; j-- > 0;) {
                    sphere.reach_m[j] = reach;
                    reach_m_[j] = std::max(reach_m_[j], reach);
                    reach += norm(kinematics_.parent_to_joint[j].translation);
                }
                links_[link].push_back(sphere);
            }
        }
    }
    const auto min_clearance = 0.010 + radians_per_degree * (reach_m_[0] + reach_m_[1] + reach_m_[2]);
    if (!(clearance_m_ >= min_clearance))
        throw std::invalid_argument("Insufficient allowance for measurement and tracking error");

    if (clearance({0, access_j1_rad_, 0}) < clearance_m_)
        throw std::invalid_argument("Home approach center is obstructed");
    for (double j0 : {-home_tolerance_rad, home_tolerance_rad})
        for (double j2 : {-home_tolerance_rad, home_tolerance_rad})
            if (clearance({j0, access_j1_rad_, j2}) < clearance_m_)
                throw std::invalid_argument("Home approach corner is obstructed");
}

double StandGuard::clearance(const JointVector& q) const noexcept
{
    return clearance(q, true);
}

double StandGuard::clearance(const JointVector& q, bool check_stand) const noexcept
{
    if (!finite(q) || std::any_of(q.begin(), q.end(),
        [](double angle) { return std::abs(angle) > 26; }))
        return -std::numeric_limits<double>::infinity();
    double result = std::numeric_limits<double>::infinity();
    RigidPose world;
    for (std::size_t joint = 0; joint < 3; ++joint) {
        world = compose(compose(world, kinematics_.parent_to_joint[joint]),
                        revolve(kinematics_.axes[joint], q[joint]));
        if (joint == 0)
            continue;
        const auto link_pose = compose(world, kinematics_.joint_to_link[joint-1]);
        for (const auto& sphere : links_[joint-1]) {
            const auto center = transform(link_pose, sphere.center_m);
            result = std::min(result, center[2] - table_z_m_ - sphere.radius_m);
            if (!check_stand)
                continue;
            for (const auto& box : boxes_) {
                const double x = center[0] - box.geometry.center_m[0];
                const double y = center[1] - box.geometry.center_m[1];
                const Vector3 relative{box.cos_yaw*x + box.sin_yaw*y,
                    -box.sin_yaw*x + box.cos_yaw*y, center[2] - box.geometry.center_m[2]};
                Vector3 distance{};
                for (std::size_t i = 0; i < 3; ++i)
                    distance[i] = std::max(0.0, std::abs(relative[i]) - box.geometry.size_m[i]/2.0);
                result = std::min(result, norm(distance) - sphere.radius_m);
            }
        }
    }
    return result;
}

bool StandGuard::certifies(const JointVector& from, const JointVector& to, std::size_t budget, double* certified_minimum_m) const noexcept
{
    if (!finite(from) || !finite(to) || clearance(from) < clearance_m_ || clearance(to) < clearance_m_)
        return false;
    return certifies(from, to, true, budget, certified_minimum_m);
}

bool StandGuard::certifies(const JointVector& from, const JointVector& to,
                           bool check_stand, std::size_t& budget, double* certified_minimum_m) const noexcept
{
    if (budget == 0)
        return false;
    --budget;
    JointVector center{};
    double movement_bound_m = 0;
    for (std::size_t i = 0; i < center.size(); ++i) {
        center[i] = from[i] + 0.5*(to[i] - from[i]);
        movement_bound_m += reach_m_[i] * 0.5 * std::abs(to[i] - from[i]);
    }
    const double distance_m = clearance(center, check_stand);
    if (distance_m - movement_bound_m >= clearance_m_) {
        if(certified_minimum_m)*certified_minimum_m=std::min(*certified_minimum_m,distance_m-movement_bound_m);
        return true;
    }
    if (distance_m < clearance_m_ || movement_bound_m < 0.001)
        return false;
    return certifies(from, center, check_stand, budget,certified_minimum_m) &&
           certifies(center, to, check_stand, budget,certified_minimum_m);
}

std::optional<HomeRoute> StandGuard::planHome(const JointVector& from,
                                               const JointVector& low,
                                               const JointVector& high) const noexcept
{
    constexpr auto margin_rad = 2 * radians_per_degree;
    const auto in_limits = [&](const JointVector& pose, double margin) {
        for (std::size_t i = 0; i < pose.size(); ++i)
            if (!(pose[i] >= low[i]+margin && pose[i] <= high[i]-margin))
                return false;
        return true;
    };
    if (!in_limits(from, 0) || !in_limits({}, margin_rad))
        return std::nullopt;

    HomeRoute route;
    auto start = from;
    const auto append = [&](const JointVector& end, double speed, bool approach) {
        if (start == end)
            return true;
        const bool corridor_leg = inHomeCorridor(start) && inHomeCorridor(end) &&
            start[0] == end[0] && start[2] == end[2];
        const bool lifting = corridor_leg && end[1] < start[1];
        for (std::size_t i = 0; i < end.size(); ++i) {
            const double margin = lifting && i != 1 ? 0 : margin_rad;
            if (!(end[i] >= low[i]+margin && end[i] <= high[i]-margin))
                return false;
        }
        std::size_t budget = 4096;
        const bool check_stand = !corridor_leg;
        double bound=std::numeric_limits<double>::infinity();
        if (clearance(start, check_stand) < clearance_m_ ||
            clearance(end, check_stand) < clearance_m_ ||
            !certifies(start, end, check_stand, budget,&bound))
            return false;
        route.legs[route.count++] = {end, speed, approach,bound};
        start = end;
        return true;
    };
    if (from == JointVector{})
        return route;
    if (start[1] > access_j1_rad_ &&
        !append({start[0], access_j1_rad_, start[2]}, inHomeCorridor(start) ? 0.15 : 0.35, false))
        return std::nullopt;
    if (!append({0, start[1], 0}, 0.35, false) ||
        !append({0, access_j1_rad_, 0}, 0.35, false) ||
        !append({0, -10*radians_per_degree, 0}, 0.20, true) ||
        !append({}, 0.08, true))
        return std::nullopt;
    return route;
}

std::optional<HomeLeg> StandGuard::HomePlanner::lift(const JointVector& from,
    const JointVector& low, const JointVector& high) const noexcept
{
    if (!guard_.inHomeCorridor(from)) return std::nullopt;
    auto end=from;
    end[1]=guard_.access_j1_rad_;
    for(std::size_t i=0;i<3;++i) {
        const auto margin=i==1 ? 2*radians_per_degree : 0;
        if (!(from[i]>=low[i] && from[i]<=high[i] && end[i]>=low[i]+margin && end[i]<=high[i]-margin))
            return std::nullopt;
    }
    std::size_t budget=4096;
    double bound=std::numeric_limits<double>::infinity();
    if (guard_.clearance(from,false)<guard_.clearance_m_ || guard_.clearance(end,false)<guard_.clearance_m_ ||
        !guard_.certifies(from,end,false,budget,&bound)) return std::nullopt;
    return HomeLeg{end,0.15,false,bound};
}

bool StandGuard::certifiesRecoveryJog(const JointVector& from,const JointVector& to) const noexcept
{
    if(inHomeCorridor(from))return false;
    std::size_t moving=3;
    for(std::size_t i=0;i<3;++i) if(from[i]!=to[i]) {
        if(moving!=3 || std::abs(std::abs(to[i]-from[i])-radians_per_degree)>1e-12)return false;
        moving=i;
    }
    if(moving==3)return false;
    const double initial=clearance(from);
    if(!(initial>0 && initial<clearance_m_))return false;
    const auto intervals=static_cast<std::size_t>(std::ceil(std::max(10.0,
        reach_m_[moving]*std::abs(to[moving]-from[moving])/.001)));
    double previous=initial;
    for(std::size_t n=1;n<=intervals;++n) {
        auto end=from,mid=from;
        end[moving]+=(to[moving]-from[moving])*n/intervals;
        mid[moving]+=(to[moving]-from[moving])*(n-.5)/intervals;
        const double distance=clearance(end),center=clearance(mid);
        const double bound=reach_m_[moving]*.5*std::abs(to[moving]-from[moving])/intervals;
        if(distance<previous || center-bound<=0 || center-bound<initial-.001)return false;
        previous=distance;
    }
    return true;
}

bool StandGuard::inHomeCorridor(const JointVector& q) const noexcept
{
    return std::abs(q[0]) <= home_tolerance_rad && std::abs(q[2]) <= home_tolerance_rad &&
        q[1] >= access_j1_rad_ && q[1] <= home_tolerance_rad;
}

}  // namespace raven_control::safety
