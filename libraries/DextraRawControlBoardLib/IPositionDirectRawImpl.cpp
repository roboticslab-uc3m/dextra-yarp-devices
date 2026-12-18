// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "DextraRawControlBoard.hpp"

using namespace roboticslab;

// ----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::setPositionRaw(int j, double ref)
{
    return positionMoveRaw(j, ref);
}

// ----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::setPositionsRaw(const double * refs)
{
    return positionMoveRaw(refs);
}

// ----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::setPositionsRaw(int n_joint, const int * joints, const double * refs)
{
    return positionMoveRaw(n_joint, joints, refs);
}

// ----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getRefPositionRaw(int j, double * ref)
{
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// ----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getRefPositionsRaw(double * refs)
{
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// ----------------------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getRefPositionsRaw(int n_joint, const int * joints, double * refs)
{
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// ----------------------------------------------------------------------------------------
