#include "pinocchio/fwd.hpp"

#include "raven_control/dynamics/pinocchio_gravity_model.hpp"

#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/parsers/urdf.hpp"

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <system_error>
#include <unordered_set>
#include <utility>

namespace raven_control::dynamics {
namespace {

struct LoadedModel {
    pinocchio::Model model;
    std::array<Eigen::Index, RAVEN_JOINT_COUNT> q_indices{};
    std::array<Eigen::Index, RAVEN_JOINT_COUNT> v_indices{};
};

void validateFinite(const Vector3& value, const char* field_name)
{
    for (double element : value) {
        if (!std::isfinite(element)) {
            throw std::invalid_argument(
                std::string(field_name) + " must be finite");
        }
    }
}

LoadedModel loadModel(
    const std::string& urdf_path,
    const std::array<std::string, RAVEN_JOINT_COUNT>& joint_names,
    const Vector3& gravity_base_m_s2)
{
    if (urdf_path.empty())
        throw std::invalid_argument("URDF path must not be empty");

    std::error_code filesystem_error;
    if (!std::filesystem::is_regular_file(urdf_path, filesystem_error)) {
        throw std::runtime_error(
            "URDF file does not exist or is not a regular file: " +
            urdf_path);
    }
    validateFinite(gravity_base_m_s2, "Gravity vector");

    LoadedModel loaded;
    try {
        // RAVEN is a fixed-base manipulator, so no free-flyer root joint is
        // added here.
        pinocchio::urdf::buildModel(urdf_path, loaded.model);
    } catch (const std::exception& error) {
        throw std::runtime_error(
            "Failed to build Pinocchio model from URDF '" + urdf_path +
            "': " + error.what());
    }

    loaded.model.gravity.linear() = Eigen::Vector3d(
        gravity_base_m_s2[0],
        gravity_base_m_s2[1],
        gravity_base_m_s2[2]);
    loaded.model.gravity.angular().setZero();

    std::unordered_set<std::string> unique_names;
    for (std::size_t index = 0; index < joint_names.size(); ++index) {
        const std::string& joint_name = joint_names[index];
        if (joint_name.empty())
            throw std::invalid_argument("URDF joint name must not be empty");
        if (!unique_names.insert(joint_name).second) {
            throw std::invalid_argument(
                "Duplicate URDF joint name: " + joint_name);
        }

        if (!loaded.model.existJointName(joint_name)) {
            throw std::runtime_error(
                "Required joint '" + joint_name +
                "' was not found in URDF '" + urdf_path + "'");
        }
        const pinocchio::JointIndex joint_id =
            loaded.model.getJointId(joint_name);

        const auto& joint = loaded.model.joints[joint_id];
        if (joint.nq() != 1 || joint.nv() != 1) {
            throw std::runtime_error(
                "Joint '" + joint_name +
                "' must have exactly one configuration and velocity DOF");
        }

        loaded.q_indices[index] =
            static_cast<Eigen::Index>(joint.idx_q());
        loaded.v_indices[index] =
            static_cast<Eigen::Index>(joint.idx_v());
    }

    if (loaded.model.nq != static_cast<int>(RAVEN_JOINT_COUNT) ||
        loaded.model.nv != static_cast<int>(RAVEN_JOINT_COUNT)) {
        throw std::runtime_error(
            "RAVEN gravity model expects exactly " +
            std::to_string(RAVEN_JOINT_COUNT) +
            " configuration and velocity DOFs, but URDF provides nq=" +
            std::to_string(loaded.model.nq) + " and nv=" +
            std::to_string(loaded.model.nv));
    }

    return loaded;
}

}  // namespace

class PinocchioGravityModel::Impl {
public:
    Impl(
        std::string urdf_path,
        std::array<std::string, RAVEN_JOINT_COUNT> joint_names,
        const Vector3& gravity_base_m_s2)
        : urdf_path_(std::move(urdf_path)),
          joint_names_(std::move(joint_names)),
          loaded_(loadModel(
              urdf_path_, joint_names_, gravity_base_m_s2)),
          data_(loaded_.model),
          configuration_(Eigen::VectorXd::Zero(loaded_.model.nq))
    {
    }

    JointVector compute(const JointVector& joint_positions_rad) const
    {
        for (std::size_t index = 0;
             index < joint_positions_rad.size();
             ++index) {
            if (!std::isfinite(joint_positions_rad[index])) {
                throw std::invalid_argument(
                    "Joint positions must be finite");
            }
            configuration_[loaded_.q_indices[index]] =
                joint_positions_rad[index];
        }

        const auto& gravity_torque =
            pinocchio::computeGeneralizedGravity(
                loaded_.model,
                data_,
                configuration_);

        JointVector result{};
        for (std::size_t index = 0; index < result.size(); ++index)
            result[index] = gravity_torque[loaded_.v_indices[index]];
        return result;
    }

    std::string urdf_path_;
    std::array<std::string, RAVEN_JOINT_COUNT> joint_names_;
    LoadedModel loaded_;
    mutable pinocchio::Data data_;
    mutable Eigen::VectorXd configuration_;
};

PinocchioGravityModel::PinocchioGravityModel(
    std::string urdf_path,
    std::array<std::string, RAVEN_JOINT_COUNT> joint_names,
    Vector3 gravity_base_m_s2)
    : impl_(std::make_unique<Impl>(
          std::move(urdf_path),
          std::move(joint_names),
          gravity_base_m_s2))
{
}

PinocchioGravityModel::~PinocchioGravityModel() = default;

PinocchioGravityModel::PinocchioGravityModel(
    PinocchioGravityModel&&) noexcept = default;

PinocchioGravityModel& PinocchioGravityModel::operator=(
    PinocchioGravityModel&&) noexcept = default;

JointVector PinocchioGravityModel::compute(
    const JointVector& joint_positions_rad) const
{
    return impl_->compute(joint_positions_rad);
}

JointVector PinocchioGravityModel::conservativeTorqueBounds(
    const JointVector& lower, const JointVector& upper) const
{
    const auto& model = impl_->loaded_.model;
    if (model.njoints != 4)
        throw std::invalid_argument("Only a fixed-base three-revolute serial chain is certified");

    JointVector derivative_bound{};
    for (std::size_t axis = 0; axis < lower.size(); ++axis) {
        const auto j = static_cast<pinocchio::JointIndex>(axis + 1);
        const auto name = model.joints[j].shortname();
        if (model.parents[j] != j-1 || model.names[j] != impl_->joint_names_[axis] ||
            (name != "JointModelRX" && name != "JointModelRY" &&
             name != "JointModelRZ" && name != "JointModelRevoluteUnaligned"))
            throw std::invalid_argument("URDF joint order or revolute serial chain mismatch");

        // In a serial revolute chain each link point is a sum of rotated
        // translations. A first or mixed second angle derivative of each
        // product of rotations has operator norm <= 1.
        double reach = 0;
        for (auto link = j; link < 4; ++link) {
            if (link != j)
                reach += model.jointPlacements[link].translation().norm();
            const auto& inertia = model.inertias[link];
            const double mass = inertia.mass();
            if (!(mass >= 0 && std::isfinite(mass)))
                throw std::invalid_argument("URDF mass must be finite and nonnegative");
            derivative_bound[axis] += model.gravity.linear().norm() * mass *
                (reach + inertia.lever().norm());
        }
    }
    std::array<unsigned, 3> cells{};
    JointVector step{};
    std::size_t points = 1;
    double max_radius = 0;
    for (std::size_t i = 0; i < step.size(); ++i) {
        const double width = upper[i] - lower[i];
        if (!(width > 0 && width <= 26))
            throw std::invalid_argument("Gravity verification interval out of range");
        cells[i] = static_cast<unsigned>(std::ceil(width / 0.03));
        step[i] = width / cells[i];
        points *= cells[i];
        max_radius += step[i] * 0.5;
    }
    // Cover both measured RAVEN limit sets without coarsening the grid.
    constexpr std::size_t sample_budget = 10'000'000;
    if (points > sample_budget)
        throw std::invalid_argument("Gravity sample grid exceeds safety budget");

    JointVector bounds{};
    for (unsigned i = 0; i < cells[0]; ++i) {
        for (unsigned j = 0; j < cells[1]; ++j) {
            for (unsigned k = 0; k < cells[2]; ++k) {
                const auto torque = compute({lower[0] + (i+0.5)*step[0],
                                             lower[1] + (j+0.5)*step[1],
                                             lower[2] + (k+0.5)*step[2]});
                for (std::size_t axis = 0; axis < bounds.size(); ++axis) {
                    if (!std::isfinite(torque[axis]) || !std::isfinite(derivative_bound[axis]))
                        throw std::invalid_argument("Nonfinite gravity bound");
                    bounds[axis] = std::max(bounds[axis], std::abs(torque[axis]));
                }
            }
        }
    }
    for (std::size_t axis = 0; axis < bounds.size(); ++axis)
        bounds[axis] += derivative_bound[axis] * max_radius + 1e-9;
    return bounds;
}

const std::string& PinocchioGravityModel::urdfPath() const noexcept
{
    return impl_->urdf_path_;
}

const std::array<std::string, RAVEN_JOINT_COUNT>&
PinocchioGravityModel::jointNames() const noexcept
{
    return impl_->joint_names_;
}

}  // namespace raven_control::dynamics
