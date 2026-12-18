// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "DextraRawControlBoard.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getAxisNameRaw(int axis, std::string & name)
{
    CHECK_JOINT(axis);
    name = axisPrefix + Synapse::LABELS[axis];
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue DextraRawControlBoard::getJointTypeRaw(int axis, yarp::dev::JointTypeEnum & type)
{
    CHECK_JOINT(axis);
    type = yarp::dev::JointTypeEnum::VOCAB_JOINTTYPE_REVOLUTE;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
