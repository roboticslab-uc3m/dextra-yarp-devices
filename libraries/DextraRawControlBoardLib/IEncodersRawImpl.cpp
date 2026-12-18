// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "DextraRawControlBoard.hpp"

#include <algorithm>

#include <yarp/os/SystemClock.h>

using namespace roboticslab;

// ------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::resetEncoderRaw(int j)
{
    return setEncoderRaw(j, 0.0);
}

// ------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::resetEncodersRaw()
{
    Synapse::Setpoints setpoints = {0};
    setSetpoints(setpoints);
    return yarp::dev::ReturnValue_ok;
}

// ------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::setEncoderRaw(int j, double val)
{
    CHECK_JOINT(j);
    setSetpoint(j, val);
    return yarp::dev::ReturnValue_ok;
}

// ------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::setEncodersRaw(const double * vals)
{
    Synapse::Setpoints setpoints;
    std::copy(vals, vals + Synapse::DATA_POINTS, std::begin(setpoints));
    setSetpoints(setpoints);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getEncoderRaw(int j, double * v)
{
    CHECK_JOINT(j);
    *v = getSetpoint(j);
    return yarp::dev::ReturnValue_ok;
}

// ------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getEncodersRaw(double * encs)
{
    Synapse::Setpoints setpoints;
    getSetpoints(setpoints);
    std::copy(std::cbegin(setpoints), std::cend(setpoints), encs);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getEncoderSpeedRaw(int j, double * sp)
{
    CHECK_JOINT(j);
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// ------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getEncoderSpeedsRaw(double * spds)
{
    bool ok = true;

    for (int j = 0; j < Synapse::DATA_POINTS; j++)
    {
        ok &= getEncoderSpeedRaw(j, &spds[j]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// ------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getEncoderAccelerationRaw(int j, double * accs)
{
    CHECK_JOINT(j);
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getEncoderAccelerationsRaw(double * accs)
{
    bool ok = true;

    for (int j = 0; j < Synapse::DATA_POINTS; j++)
    {
        ok &= getEncoderAccelerationRaw(j, &accs[j]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getEncoderTimedRaw(int j, double * enc, double * time)
{
    CHECK_JOINT(j);
    *time = yarp::os::SystemClock::nowSystem();
    return getEncoderRaw(j, enc);
}

// ------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getEncodersTimedRaw(double * encs, double * time)
{
    auto now = yarp::os::SystemClock::nowSystem();

    for (int j = 0; j < Synapse::DATA_POINTS; j++)
    {
        time[j] = now;
    }

    return getEncodersRaw(encs);
}

// -----------------------------------------------------------------------------
