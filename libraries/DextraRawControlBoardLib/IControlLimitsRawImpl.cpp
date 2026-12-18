// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "DextraRawControlBoard.hpp"

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::setPosLimitsRaw(int axis, double min, double max)
{
    CHECK_JOINT(axis);
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getPosLimitsRaw(int axis, double * min, double * max)
{
    CHECK_JOINT(axis);

    const auto & [_min, _max] = Synapse::LIMITS[axis];
    *min = _min;
    *max = _max;

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::setVelLimitsRaw(int axis, double min, double max)
{
    yCIWarning(DEXTRA, id()) << "setVelLimitsRaw() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getVelLimitsRaw(int axis, double * min, double * max)
{
    yCIWarning(DEXTRA, id()) << "getVelLimitsRaw() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------
