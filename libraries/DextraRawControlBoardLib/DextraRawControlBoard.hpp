// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#ifndef __DEXTRA_RAW_CONTROL_BOARD_HPP__
#define __DEXTRA_RAW_CONTROL_BOARD_HPP__

#include <mutex>
#include <string>

#include <yarp/dev/DeviceDriver.h>
#include <yarp/dev/IAxisInfo.h>
#include <yarp/dev/IControlLimits.h>
#include <yarp/dev/IControlMode.h>
#include <yarp/dev/IEncodersTimed.h>
#include <yarp/dev/IPositionControl.h>
#include <yarp/dev/IPositionDirect.h>

#include "Synapse.hpp"

#define CHECK_JOINT(j) do { if ((j) < 0 || (j) >= Synapse::DATA_POINTS) return yarp::dev::ReturnValue_error_input_out_of_bounds; } while (0)

namespace roboticslab
{

/**
 * @ingroup yarp_devices_libraries
 * @defgroup DextraRawControlBoard
 * @brief Contains roboticslab::DextraRawControlBoard.
 */

/**
 * @ingroup DextraRawControlBoard
 * @brief Base implementation for the custom UC3M Dextra Hand control board interfaces.
 */
class DextraRawControlBoard : public yarp::dev::DeviceDriver,
                              public yarp::dev::IAxisInfoRaw,
                              public yarp::dev::IControlLimitsRaw,
                              public yarp::dev::IControlModeRaw,
                              public yarp::dev::IEncodersTimedRaw,
                              public yarp::dev::IPositionControlRaw,
                              public yarp::dev::IPositionDirectRaw
{
public:
    ~DextraRawControlBoard() override = default;

    void acquireSynapseHandle(Synapse * synapse);
    void destroySynapse();

    //  --------- DeviceDriver declarations. Implementation in DeviceDriverImpl.cpp ---------

    bool open(yarp::os::Searchable & config) override;

    //  --------- IAxisInfoRaw declarations. Implementation in IAxisInfoRawImpl.cpp ---------

    yarp::dev::ReturnValue getAxisNameRaw(int axis, std::string & name) override;
    yarp::dev::ReturnValue getJointTypeRaw(int axis, yarp::dev::JointTypeEnum & type) override;

    //  --------- IControlLimitsRaw declarations. Implementation in IControlLimitsRawImpl.cpp ---------

    yarp::dev::ReturnValue setPosLimitsRaw(int axis, double min, double max) override;
    yarp::dev::ReturnValue getPosLimitsRaw(int axis, double * min, double * max) override;
    yarp::dev::ReturnValue setVelLimitsRaw(int axis, double min, double max) override;
    yarp::dev::ReturnValue getVelLimitsRaw(int axis, double * min, double * max) override;

    //  --------- IControlModeRaw declarations. Implementation in IControlModeRawImpl.cpp ---------

    yarp::dev::ReturnValue getAvailableControlModesRaw(int j, std::vector<yarp::dev::SelectableControlModeEnum> & modes) override;
    yarp::dev::ReturnValue getControlModeRaw(int j, yarp::dev::ControlModeEnum & mode) override;
    yarp::dev::ReturnValue getControlModesRaw(std::vector<yarp::dev::ControlModeEnum> & modes) override;
    yarp::dev::ReturnValue getControlModesRaw(const std::vector<int> & joints, std::vector<yarp::dev::ControlModeEnum> & modes) override;
    yarp::dev::ReturnValue setControlModeRaw(int j, yarp::dev::SelectableControlModeEnum mode) override;
    yarp::dev::ReturnValue setControlModesRaw(const std::vector<yarp::dev::SelectableControlModeEnum> & modes) override;
    yarp::dev::ReturnValue setControlModesRaw(const std::vector<int> & joints, const std::vector<yarp::dev::SelectableControlModeEnum> & modes) override;

    //  ---------- IEncodersRaw declarations. Implementation in IEncodersRawImpl.cpp ----------

    yarp::dev::ReturnValue getAxes(std::size_t & ax) override;
    yarp::dev::ReturnValue resetEncoderRaw(int j) override;
    yarp::dev::ReturnValue resetEncodersRaw() override;
    yarp::dev::ReturnValue setEncoderRaw(int j, double val) override;
    yarp::dev::ReturnValue setEncodersRaw(const double * vals) override;
    yarp::dev::ReturnValue getEncoderRaw(int j, double * v) override;
    yarp::dev::ReturnValue getEncodersRaw(double * encs) override;
    yarp::dev::ReturnValue getEncoderSpeedRaw(int j, double * sp) override;
    yarp::dev::ReturnValue getEncoderSpeedsRaw(double * spds) override;
    yarp::dev::ReturnValue getEncoderAccelerationRaw(int j, double * spds) override;
    yarp::dev::ReturnValue getEncoderAccelerationsRaw(double * accs) override;
    yarp::dev::ReturnValue getEncoderTimedRaw(int j, double * encs, double * time) override;
    yarp::dev::ReturnValue getEncodersTimedRaw(double * encs, double * time) override;

    // ------- IPositionControlRaw declarations. Implementation in IPositionControlRawImpl.cpp -------

    yarp::dev::ReturnValue positionMoveRaw(int j, double ref) override;
    yarp::dev::ReturnValue positionMoveRaw(const double * refs) override;
    yarp::dev::ReturnValue positionMoveRaw(int n_joint, const int * joints, const double * refs) override;
    yarp::dev::ReturnValue relativeMoveRaw(int j, double delta) override;
    yarp::dev::ReturnValue relativeMoveRaw(const double * deltas) override;
    yarp::dev::ReturnValue relativeMoveRaw(int n_joint, const int * joints, const double * deltas) override;
    yarp::dev::ReturnValue checkMotionDoneRaw(int j, bool & flag) override;
    yarp::dev::ReturnValue checkMotionDoneRaw(bool & flag) override;
    yarp::dev::ReturnValue checkMotionDoneRaw(const std::vector<int> & joints, bool & flag) override;
    yarp::dev::ReturnValue setTrajSpeedRaw(int j, double sp) override;
    yarp::dev::ReturnValue setTrajSpeedsRaw(const double * spds) override;
    yarp::dev::ReturnValue setTrajSpeedsRaw(int n_joint, const int * joints, const double * spds) override;
    yarp::dev::ReturnValue setTrajAccelerationRaw(int j, double acc) override;
    yarp::dev::ReturnValue setTrajAccelerationsRaw(const double * accs) override;
    yarp::dev::ReturnValue setTrajAccelerationsRaw(int n_joint, const int * joints, const double * accs) override;
    yarp::dev::ReturnValue getTrajSpeedRaw(int j, double * ref) override;
    yarp::dev::ReturnValue getTrajSpeedsRaw(double * spds) override;
    yarp::dev::ReturnValue getTrajSpeedsRaw(int n_joint, const int * joints, double * spds) override;
    yarp::dev::ReturnValue getTrajAccelerationRaw(int j, double * acc) override;
    yarp::dev::ReturnValue getTrajAccelerationsRaw(double * accs) override;
    yarp::dev::ReturnValue getTrajAccelerationsRaw(int n_joint, const int * joints, double * accs) override;
    yarp::dev::ReturnValue stopRaw(int j) override;
    yarp::dev::ReturnValue stopRaw() override;
    yarp::dev::ReturnValue stopRaw(int n_joint, const int * joints) override;
    yarp::dev::ReturnValue getTargetPositionRaw(int joint, double * ref) override;
    yarp::dev::ReturnValue getTargetPositionsRaw(double * refs) override;
    yarp::dev::ReturnValue getTargetPositionsRaw(int n_joint, const int * joints, double * refs) override;

    // ------- IPositionDirectRaw declarations. Implementation in IPositionDirectRawImpl.cpp -------

    yarp::dev::ReturnValue setPositionRaw(int j, double ref) override;
    yarp::dev::ReturnValue setPositionsRaw(const double * refs) override;
    yarp::dev::ReturnValue setPositionsRaw(int n_joint, const int * joints, const double * refs) override;
    yarp::dev::ReturnValue getRefPositionRaw(int j, double * ref) override;
    yarp::dev::ReturnValue getRefPositionsRaw(double * refs) override;
    yarp::dev::ReturnValue getRefPositionsRaw(int n_joint, const int * joints, double * refs) override;

protected:
    Synapse * synapse {nullptr};
    std::string axisPrefix;

private:
    double getSetpoint(int j);
    void getSetpoints(Synapse::Setpoints & setpoints);
    void setSetpoint(int j, Synapse::setpoint_t setpoint);
    void setSetpoints(const Synapse::Setpoints & setpoints);

    Synapse::Setpoints setpoints;
    mutable std::mutex setpointMutex;
};

} // namespace roboticslab

#endif // __DEXTRA_RAW_CONTROL_BOARD_HPP__
