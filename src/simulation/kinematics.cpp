#include "simulation/kinematics.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stack>
#include "Eigen/Dense"
#include "Eigen/SVD"
#include "acclaim/bone.h"
#include "util/helper.h"

namespace kinematics {
namespace {
constexpr double kConvergeEpsilon = 1e-3;
constexpr double kTiny = 1e-6;
constexpr int kMaxIteration = 1000;
constexpr double kJacobianIKStepSize = 0.3;
constexpr double kCCDIKStepSize = 0.3;

/**
 * @brief Required context to perform IK on chain.
 *
 * @param target_pos 
 * @param start_bone This bone is the last bone you can move while doing IK
 * @param posture The original AMC motion's reference, you need to modify this
 * @param jointChains A 2D vector containing multiple 1D vectors, each of which holds pointers to Eigen::Vector4d
 * constituting a chain.
 * @param boneChains A 2D vector containing multiple 1D vectors, each of which holds pointers to acclaim::Bone
 * constituting a chain.
 * @param currentBasePos The base of the current chain.
 */

struct IKChainContext {
    Eigen::Vector4d target;                 // The position where `end_bone` (idx = 0 in the chain) will move to.
    acclaim::Bone* rootBone;                // Pointer to the root bone.
    acclaim::Posture& posture;              // The original AMC motion's reference, you need to modify this.
    JointChain jointChain;                  // 1D vector which holds pointers to Eigen::Vector4d constituting a chain.
    BoneChain boneChain;                    // 1D vector which holds pointers to acclaim::Bone constituting a chain.
    const Eigen::Vector4d& currentBasePos;  // The base of the current chain.
    int chainIdx = 0;                       // Chain index of the current chain.
    int boneNum = 0;                        // Number of bones in the chain.
};

/**
 * @brief Returns true if all end effectors reaches corresponding targets, otherwise false.
 */
bool IKConverged(const std::vector<Eigen::Vector4d>& targets, JointChains& jointChains) {
    if (targets.size() != jointChains.size()) {
        return false;
    }

    for (std::size_t i = 0; i < targets.size(); ++i) {
        if (jointChains[i].empty() || jointChains[i][0] == nullptr) {
            return false;
        }

        if ((targets[i] - *jointChains[i][0]).head<3>().norm() > kConvergeEpsilon) {
            return false;
        }
    }
    return true;
}

Eigen::Vector4d clampBoneRotation(Eigen::Vector4d rotation, const acclaim::Bone* bone) {
    if (bone == nullptr || bone->idx == 0) {
        rotation[3] = 0.0;
        return rotation;
    }

    rotation[0] = bone->dofrx ? std::clamp(rotation[0], static_cast<double>(bone->rxmin),
                                           static_cast<double>(bone->rxmax))
                              : 0.0;
    rotation[1] = bone->dofry ? std::clamp(rotation[1], static_cast<double>(bone->rymin),
                                           static_cast<double>(bone->rymax))
                              : 0.0;
    rotation[2] = bone->dofrz ? std::clamp(rotation[2], static_cast<double>(bone->rzmin),
                                           static_cast<double>(bone->rzmax))
                              : 0.0;
    rotation[3] = 0.0;
    return rotation;
}

Eigen::VectorXd pseudoInverseLinearSolver(const Eigen::Matrix4Xd& Jacobian, const Eigen::Vector4d& target) {
    if (Jacobian.cols() == 0) {
        return Eigen::VectorXd();
    }

    Eigen::MatrixXd dynamicJacobian = Jacobian;
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(dynamicJacobian, Eigen::ComputeThinU | Eigen::ComputeThinV);
    const Eigen::VectorXd& singularValues = svd.singularValues();
    Eigen::VectorXd inverseSingularValues = Eigen::VectorXd::Zero(singularValues.size());

    if (singularValues.size() > 0) {
        const double threshold =
            kTiny * static_cast<double>(std::max(Jacobian.rows(), Jacobian.cols())) * singularValues[0];
        for (int i = 0; i < singularValues.size(); ++i) {
            if (singularValues[i] > threshold) {
                inverseSingularValues[i] = 1.0 / singularValues[i];
            }
        }
    }

    return svd.matrixV() * inverseSingularValues.asDiagonal() * svd.matrixU().transpose() * target;
}

Eigen::Matrix3d getParentToBoneFrame(const acclaim::Bone* bone) {
    if (bone == nullptr || bone->parent == nullptr) {
        return Eigen::Matrix3d::Identity();
    }
    return (bone->parent->rotation * bone->rot_parent_current).rotation();
}

double toDegree(const double radians) { return radians * 180.0 / util::PI; }

Eigen::Vector4d rotationMatrixToDegreeZYX(const Eigen::Matrix3d& rotation) {
    const double sinY = std::clamp(-rotation(2, 0), -1.0, 1.0);
    const double y = std::asin(sinY);
    const double cosY = std::cos(y);

    double x = 0.0;
    double z = 0.0;
    if (std::abs(cosY) > kTiny) {
        x = std::atan2(rotation(2, 1), rotation(2, 2));
        z = std::atan2(rotation(1, 0), rotation(0, 0));
    } else {
        z = std::atan2(-rotation(0, 1), rotation(1, 1));
    }

    Eigen::Vector4d eulerRadians(x, y, z, 0.0);
    return util::toDegree(eulerRadians);
}

bool hasRotationDOF(const acclaim::Bone* bone, const int axis) {
    if (bone == nullptr) {
        return false;
    }
    if (bone->idx == 0) {
        return true;
    }
    if (axis == 0) return bone->dofrx;
    if (axis == 1) return bone->dofry;
    return bone->dofrz;
}

void applyFKAndFixBase(IKChainContext& chain) {
    forwardSolver(chain.posture, chain.rootBone);
    if (chain.chainIdx == 0 && chain.boneNum < static_cast<int>(chain.jointChain.size()) &&
        chain.jointChain[chain.boneNum] != nullptr) {
        chain.posture.bone_translations[0] += (chain.currentBasePos - *chain.jointChain[chain.boneNum]);
        forwardSolver(chain.posture, chain.rootBone);
    }
}

void JacobianChainSolver(IKChainContext& chain) {
    if (chain.boneNum <= 0 || chain.jointChain.empty() || chain.jointChain[0] == nullptr) {
        return;
    }

    for (int iter = 0; iter < kMaxIteration; ++iter) {
        Eigen::Vector4d targetDelta = chain.target - *chain.jointChain[0];
        targetDelta[3] = 0.0;
        if (targetDelta.head<3>().norm() <= kConvergeEpsilon) {
            break;
        }

        Eigen::Matrix4Xd jacobian = Eigen::Matrix4Xd::Zero(4, 3 * chain.boneNum);
        const Eigen::Vector3d endPosition = chain.jointChain[0]->head<3>();

        for (int i = 0; i < chain.boneNum; ++i) {
            const acclaim::Bone* bone = chain.boneChain[i];
            if (bone == nullptr) {
                continue;
            }

            const Eigen::Vector3d pivot = bone->start_position.head<3>();
            const Eigen::Vector3d effectorOffset = endPosition - pivot;
            const Eigen::Matrix3d boneAxes = bone->rotation.rotation();

            for (int axis = 0; axis < 3; ++axis) {
                if (!hasRotationDOF(bone, axis)) {
                    continue;
                }
                jacobian.block<3, 1>(0, 3 * i + axis) = boneAxes.col(axis).cross(effectorOffset);
            }
        }

        const Eigen::VectorXd deltaRadians =
            kJacobianIKStepSize * pseudoInverseLinearSolver(jacobian, targetDelta);

        for (int i = 0; i < chain.boneNum; ++i) {
            const acclaim::Bone* bone = chain.boneChain[i];
            if (bone == nullptr) {
                continue;
            }

            Eigen::Vector4d rotation = chain.posture.bone_rotations[bone->idx];
            for (int axis = 0; axis < 3; ++axis) {
                rotation[axis] += toDegree(deltaRadians[3 * i + axis]);
            }
            chain.posture.bone_rotations[bone->idx] = clampBoneRotation(rotation, bone);
        }

        applyFKAndFixBase(chain);
    }
}

void CCDChainSolver(IKChainContext& chain) {
    if (chain.boneNum <= 0 || chain.jointChain.empty() || chain.jointChain[0] == nullptr) {
        return;
    }

    for (int iter = 0; iter < kMaxIteration; ++iter) {
        if ((chain.target - *chain.jointChain[0]).head<3>().norm() <= kConvergeEpsilon) {
            break;
        }

        for (int i = 0; i < chain.boneNum; ++i) {
            acclaim::Bone* bone = chain.boneChain[i];
            if (bone == nullptr || (!hasRotationDOF(bone, 0) && !hasRotationDOF(bone, 1) && !hasRotationDOF(bone, 2))) {
                continue;
            }

            const Eigen::Vector3d pivot = bone->start_position.head<3>();
            const Eigen::Vector3d endVector = chain.jointChain[0]->head<3>() - pivot;
            const Eigen::Vector3d targetVector = chain.target.head<3>() - pivot;
            const double endLength = endVector.norm();
            const double targetLength = targetVector.norm();
            if (endLength <= kTiny || targetLength <= kTiny) {
                continue;
            }

            const Eigen::Vector3d endDirection = endVector / endLength;
            const Eigen::Vector3d targetDirection = targetVector / targetLength;
            Eigen::Vector3d rotationAxis = endDirection.cross(targetDirection);
            const double axisLength = rotationAxis.norm();
            const double cosAngle = std::clamp(endDirection.dot(targetDirection), -1.0, 1.0);
            if (axisLength <= kTiny && cosAngle > 0.0) {
                continue;
            }

            if (axisLength <= kTiny) {
                rotationAxis = endDirection.unitOrthogonal();
            } else {
                rotationAxis /= axisLength;
            }
            const double angle = kCCDIKStepSize * std::acos(cosAngle);
            if (std::abs(angle) <= kTiny) {
                continue;
            }

            const Eigen::Matrix3d worldRotationDelta = Eigen::AngleAxisd(angle, rotationAxis).toRotationMatrix();
            const Eigen::Matrix3d parentToBoneFrame = getParentToBoneFrame(bone);
            const Eigen::Matrix3d desiredLocalRotation =
                parentToBoneFrame.inverse() * worldRotationDelta * bone->rotation.rotation();
            const Eigen::Vector4d desiredLocalEuler = rotationMatrixToDegreeZYX(desiredLocalRotation);
            chain.posture.bone_rotations[bone->idx] = clampBoneRotation(desiredLocalEuler, bone);

            applyFKAndFixBase(chain);
        }

        if ((chain.target - *chain.jointChain[0]).head<3>().norm() <= kConvergeEpsilon) {
            break;
        }
    }
}

}  // namespace

bool inverseIKSolver(const std::vector<Eigen::Vector4d>& targets, acclaim::Bone* endBone, acclaim::Posture& posture,
                     JointChains& jointChains, BoneChains& boneChains, const Eigen::Vector4d& currentBasePos,
                     IKAlgorithm algorithm, bool enableConvergenceTest) {
    acclaim::Bone* rootBone = endBone - endBone->idx;
    acclaim::Posture originalPosture(posture);
    for (int chainIdx = 0; chainIdx < static_cast<int>(boneChains.size()); ++chainIdx) {
        IKChainContext chainContext{
            targets[chainIdx],    rootBone,       posture,  jointChains[chainIdx],
            boneChains[chainIdx], currentBasePos, chainIdx, static_cast<int>(boneChains[chainIdx].size())};
        if (algorithm == IKAlgorithm::CCD) {
            CCDChainSolver(chainContext);
        } else {
            JacobianChainSolver(chainContext);
        }
    }

    if (enableConvergenceTest && !IKConverged(targets, jointChains)) {
        posture = originalPosture;
        forwardSolver(posture, rootBone);
        return false;
    }
    return true;
}

void forwardSolver(const acclaim::Posture& posture, acclaim::Bone* bone) {
    while (bone != nullptr) {
        Eigen::Quaterniond local_rotation = util::rotateDegreeZYX(posture.bone_rotations[bone->idx]);
        local_rotation.normalize();
        Eigen::Affine3d rot_local;
        rot_local = local_rotation.toRotationMatrix();

        if (bone->parent == nullptr) {
            bone->rotation = rot_local;
            bone->start_position = bone->end_position = posture.bone_translations[0];
        } else {
            bone->rotation = bone->parent->rotation * bone->rot_parent_current * rot_local;
            bone->start_position = bone->end_position = bone->parent->end_position;
            bone->end_position += posture.bone_translations[bone->idx];
            bone->end_position += bone->rotation * bone->dir * bone->length;
        }
        forwardSolver(posture, bone->child);
        bone = bone->sibling;
    }
}
}  // namespace kinematics
