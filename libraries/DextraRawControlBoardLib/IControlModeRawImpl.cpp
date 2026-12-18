// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "DextraRawControlBoard.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getAvailableControlModesRaw(int j, std::vector<yarp::dev::SelectableControlModeEnum> & avail)
{
    CHECK_JOINT(j);
    avail = {yarp::dev::SelectableControlModeEnum::VOCAB_CM_POSITION_DIRECT};
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getControlModeRaw(int j, yarp::dev::ControlModeEnum & mode)
{
    CHECK_JOINT(j);
    mode = yarp::dev::ControlModeEnum::VOCAB_CM_POSITION;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getControlModesRaw(std::vector<yarp::dev::ControlModeEnum> & modes)
{
    bool ok = true;

    modes.resize(Synapse::DATA_POINTS);

    for (int j = 0; j < Synapse::DATA_POINTS; j++)
    {
        ok &= getControlModeRaw(j, modes[j]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getControlModesRaw(const std::vector<int> & joints, std::vector<yarp::dev::ControlModeEnum> & modes)
{
    bool ok = true;

    modes.resize(joints.size());

    for (int i = 0; i < joints.size(); i++)
    {
        ok &= getControlModeRaw(joints[i], modes[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::setControlModeRaw(int j, yarp::dev::SelectableControlModeEnum mode)
{
    CHECK_JOINT(j);
    return yarp::dev::ReturnValue_error_method_failed; // don't allow any control modes other than position direct, for now
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::setControlModesRaw(const std::vector<yarp::dev::SelectableControlModeEnum> & modes)
{
    bool ok = true;

    for (int j = 0; j < Synapse::DATA_POINTS; j++)
    {
        ok &= setControlModeRaw(j, modes[j]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::setControlModesRaw(const std::vector<int> & joints, const std::vector<yarp::dev::SelectableControlModeEnum> & modes)
{
    bool ok = true;

    for (int i = 0; i < joints.size(); i++)
    {
        ok &= setControlModeRaw(joints[i], modes[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------
