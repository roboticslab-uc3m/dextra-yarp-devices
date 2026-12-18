// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "DextraRawControlBoard.hpp"

#include <cstring>

#include <algorithm>

using namespace roboticslab;

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getAxes(std::size_t & ax)
{
    ax = Synapse::DATA_POINTS;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::positionMoveRaw(int j, double ref)
{
    CHECK_JOINT(j);

    Synapse::Setpoints setpoints;
    getSetpoints(setpoints);
    setpoints[j] = ref;

    if (!synapse->writeSetpointList(setpoints))
    {
        return yarp::dev::ReturnValue_error_method_failed;
    }

    setSetpoint(j, ref);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::positionMoveRaw(const double * refs)
{
    Synapse::Setpoints setpoints;
    std::copy(refs, refs + Synapse::DATA_POINTS, std::begin(setpoints));

    if (!synapse->writeSetpointList(setpoints))
    {
        return yarp::dev::ReturnValue_error_method_failed;
    }

    setSetpoints(setpoints);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::positionMoveRaw(int n_joint, const int * joints, const double * refs)
{
    double encs[Synapse::DATA_POINTS];

    if (!getEncodersRaw(encs))
    {
        return yarp::dev::ReturnValue_error_method_failed;
    }

    for (int i = 0; i < n_joint; i++)
    {
        encs[joints[i]] = refs[i];
    }

    return positionMoveRaw(encs);
}

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::relativeMoveRaw(int j, double delta)
{
    CHECK_JOINT(j);

    double ref;

    if (!getEncoderRaw(j, &ref))
    {
        return yarp::dev::ReturnValue_error_method_failed;
    }

    return positionMoveRaw(j, ref + delta);
}

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::relativeMoveRaw(const double * deltas)
{
    double encs[Synapse::DATA_POINTS];

    if (!getEncodersRaw(encs))
    {
        return yarp::dev::ReturnValue_error_method_failed;
    }

    for (int j = 0; j < Synapse::DATA_POINTS; j++)
    {
        encs[j] += deltas[j];
    }

    return positionMoveRaw(encs);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::relativeMoveRaw(int n_joint, const int * joints, const double * deltas)
{
    double encs[Synapse::DATA_POINTS];

    if (!getEncodersRaw(encs))
    {
        return yarp::dev::ReturnValue_error_method_failed;
    }

    for (int i = 0; i < n_joint; i++)
    {
        encs[joints[i]] += deltas[i];
    }

    return positionMoveRaw(encs);
}

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::checkMotionDoneRaw(int j, bool & flag)
{
    CHECK_JOINT(j);
    flag = true;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::checkMotionDoneRaw(bool & flag)
{
    bool ok = true;

    for (int j = 0; j < Synapse::DATA_POINTS; j++)
    {
        bool localFlag;
        ok &= checkMotionDoneRaw(j, localFlag);
        flag &= localFlag;
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::checkMotionDoneRaw(const std::vector<int> & joints, bool & flag)
{
    bool ok = true;

    for (int i = 0; i < joints.size(); i++)
    {
        bool localFlag;
        ok &= checkMotionDoneRaw(joints[i], localFlag);
        flag &= localFlag;
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::setTrajSpeedRaw(int j, double sp)
{
    CHECK_JOINT(j);
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::setTrajSpeedsRaw(const double * spds)
{
    bool ok = true;

    for (int j = 0; j < Synapse::DATA_POINTS; j++)
    {
        ok &= setTrajSpeedRaw(j, spds[j]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::setTrajSpeedsRaw(int n_joint, const int * joints, const double * spds)
{
    bool ok = true;

    for (int i = 0; i < n_joint; i++)
    {
        ok &= setTrajSpeedRaw(joints[i], spds[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::setTrajAccelerationRaw(int j, double acc)
{
    CHECK_JOINT(j);
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::setTrajAccelerationsRaw(const double * accs)
{
    bool ok = true;

    for (int j = 0; j < Synapse::DATA_POINTS; j++)
    {
        ok &= setTrajAccelerationRaw(j, accs[j]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::setTrajAccelerationsRaw(int n_joint, const int * joints, const double * accs)
{
    bool ok = true;

    for (int i = 0; i < n_joint; i++)
    {
        ok &= setTrajAccelerationRaw(joints[i], accs[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getTrajSpeedRaw(int j, double * ref)
{
    CHECK_JOINT(j);
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getTrajSpeedsRaw(double * spds)
{
    bool ok = true;

    for (int j = 0; j < Synapse::DATA_POINTS; j++)
    {
        ok &= getTrajSpeedRaw(j, &spds[j]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getTrajSpeedsRaw(int n_joint, const int * joints, double * spds)
{
    bool ok = true;

    for (int i = 0; i < n_joint; i++)
    {
        ok &= getTrajSpeedRaw(joints[i], &spds[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getTrajAccelerationRaw(int j, double * acc)
{
    CHECK_JOINT(j);
    return yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getTrajAccelerationsRaw(double * accs)
{
    bool ok = true;

    for (int j = 0; j < Synapse::DATA_POINTS; j++)
    {
        ok &= getTrajAccelerationRaw(j, &accs[j]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getTrajAccelerationsRaw(int n_joint, const int * joints, double * accs)
{
    bool ok = true;

    for (int i = 0; i < n_joint; i++)
    {
        ok &= getTrajAccelerationRaw(joints[i], &accs[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::stopRaw(int j)
{
    CHECK_JOINT(j);
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::stopRaw()
{
    bool ok = true;

    for (int j = 0; j < Synapse::DATA_POINTS; j++)
    {
        ok &= stopRaw(j);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::stopRaw(int n_joint, const int * joints)
{
    bool ok = true;

    for (int i = 0; i < n_joint; i++)
    {
        ok &= stopRaw(joints[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getTargetPositionRaw(int joint, double * ref)
{
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getTargetPositionsRaw(double * refs)
{
    bool ok = true;

    for (int j = 0; j < Synapse::DATA_POINTS; j++)
    {
        ok &= getTargetPositionRaw(j, &refs[j]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getTargetPositionsRaw(int n_joint, const int * joints, double * refs)
{
    bool ok = true;

    for (int i = 0; i < n_joint; i++)
    {
        ok &= getTargetPositionRaw(joints[i], &refs[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------
