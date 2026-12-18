/*
# (C) Copyright 2024-2025 Adorno-Lab software developments
#
#    This file is part of sas_robot_driver_unitree_b1.
#
#    This is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 3 of the License, or
#    (at your option) any later version.
#
#    This software is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with this software.  If not, see <https://www.gnu.org/licenses/>.
#
# ################################################################
#
#   Author: Juan Jose Quiroz Omana, email: juanjose.quirozomana@manchester.ac.uk
#
# ################################################################*/

#include "DriverUnitreeB1.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <thread>
#include <unitree_legged_sdk/comm.h>
#include <unitree_legged_sdk/quadruped.h>
#include <unitree_legged_sdk/safety.h>
#include <unitree_legged_sdk/udp.h>


bool flag_in_custom_flags(const DriverUnitreeB1::CUSTOM_FLAGS& flag,
                          const std::vector<DriverUnitreeB1::CUSTOM_FLAGS>& flags)
{
    return std::count(flags.begin(), flags.end(), flag) > 0;
}

class DriverUnitreeB1::Impl
{
public:
    std::shared_ptr<UNITREE_LEGGED_SDK::Safety> safe_;
    std::shared_ptr<UNITREE_LEGGED_SDK::UDP>    udp_;
    UNITREE_LEGGED_SDK::LowCmd low_cmd_{};
    UNITREE_LEGGED_SDK::LowState low_state_{};

    UNITREE_LEGGED_SDK::HighCmd high_cmd_{};
    UNITREE_LEGGED_SDK::HighState high_state_{};

    std::vector<int> FR_index_ = {UNITREE_LEGGED_SDK::FR_0, UNITREE_LEGGED_SDK::FR_1, UNITREE_LEGGED_SDK::FR_2};
    std::vector<int> FL_index_ = {UNITREE_LEGGED_SDK::FL_0, UNITREE_LEGGED_SDK::FL_1, UNITREE_LEGGED_SDK::FL_2};
    std::vector<int> RL_index_ = {UNITREE_LEGGED_SDK::RL_0, UNITREE_LEGGED_SDK::RL_1, UNITREE_LEGGED_SDK::RL_2};
    std::vector<int> RR_index_ = {UNITREE_LEGGED_SDK::RR_0, UNITREE_LEGGED_SDK::RR_1, UNITREE_LEGGED_SDK::RR_2};

    Impl()
    {

    };
};


/**
 * @brief DriverUnitreeB1::DriverUnitreeB1 constructor of the class
 * @param shutdown_signaler The shutdown is requested through it if an exception is thrown in a thread of the
 *              driver (the robot is also commanded to stop). It is usually the one called by the SIGINT handler.
 * @param mode  The operation mode. Select the control strategy to command the robot.
 * @param level The control level to be used. HIGH or LOW.
 *              The HIGH level is used to send task space commands
 *              to the robot. The robot constraints are handled by the robot itself using a Unitree internal controller.
 *              The LOW mode is used to send joint position, velocity or torque commands. In this case, you must take into account
 *              all constraints in your controller (joint limits, control input limits, robot balance, self-collision avoidance, etc).
 * @param verbosity Use true (default) to display more information in the terminal.
 * @param TIMEOUT_IN_MILLISECONDS The max time in milliseconds to establish communication with the robot before throwing an exception.
 * @param LIE_DOWN_ROBOT_WHEN_DEINITIALIZE Use this flag to put the robot on the ground when the driver is deinitialized.
 * @param TARGET_IP The IP address of the B1 robot to perform the communication. You can use a
 *                  LAN cable connection or a WiFI network to establish the communication.
 *
 * @param TARGET_PORT The default port of the B1 robot.
 * @param LOCAL_PORT The communication port of the PC that is running the code.
 * @param custom_flags Additional flags to modify the robot behaviour.
 *
 *
 *
 *
 * Example:
 *
 *          // This class follows the SmartArmStack driver principles, in which four methods are required to
 *          // start and finish the robot communication.
 *
            DriverUnitreeB1 B1(shutdown_signaler,
                            DriverUnitreeB1::MODE::VelocityControl, // Driver mode
                            DriverUnitreeB1::LEVEL::HIGH,       // Level mode
                            true,   //verbosity
                            2000,   // TIMEOUT in ms
                            false, // LIE DOWN ROBOT WHEN DEINITIALIZE
                            "192.168.123.220",  // Target IP   //192.168.123.10 for low-level mode
                            8082,              // Target port  //8007 for low-level mode
                            8090);             // Local port


            B1.connect();     // First method to be called.
            B1.initialize();  // Second method to be called. It is required to connect before initialising.

            //Your code here
            B1.set_high_level_speed(-0.03, 0, 0.0);  //0.03 is the minimum value in forward speed.
            //

            B1.deinitialize();  // Third method to be called.
            B1.disconnect();    // Fourth method to be called. It is required to deinitialize before disconnecting.

 */
DriverUnitreeB1::DriverUnitreeB1(const std::shared_ptr<marinholab::sas::core::ShutdownSignaler> &shutdown_signaler,
                                           const MODE &mode,
                                           const LEVEL &level,
                                           const bool &verbosity,
                                           const int &TIMEOUT_IN_MILLISECONDS,
                                           const bool &LIE_DOWN_ROBOT_WHEN_DEINITIALIZE,
                                           const string &TARGET_IP,
                                           const int &TARGET_PORT,
                                           const int &LOCAL_PORT,
                                           const std::vector<CUSTOM_FLAGS>& custom_flags):
    shutdown_signaler_{shutdown_signaler},
    custom_flags_{custom_flags},
    ip_{TARGET_IP},
    port_{TARGET_PORT},
    verbosity_{verbosity},
    timeout_in_milliseconds_{TIMEOUT_IN_MILLISECONDS},
    LIE_DOWN_ROBOT_WHEN_DEINITIALIZE_{LIE_DOWN_ROBOT_WHEN_DEINITIALIZE}
{
    if (!shutdown_signaler_)
        throw std::invalid_argument("DriverUnitreeB1::DriverUnitreeB1. The shutdown signaler is null.");

    impl_        = std::make_shared<DriverUnitreeB1::Impl>();
    impl_->safe_ = std::make_shared<UNITREE_LEGGED_SDK::Safety>(UNITREE_LEGGED_SDK::LeggedType::B1);
    impl_->udp_  = std::make_shared<UNITREE_LEGGED_SDK::UDP>
        (level == LEVEL::LOW ? UNITREE_LEGGED_SDK::LOWLEVEL : UNITREE_LEGGED_SDK::HIGHLEVEL,LOCAL_PORT,TARGET_IP.c_str(), TARGET_PORT);


    current_status_ = STATUS::IDLE;
    status_msg_ = std::string("Idle.");
    _set_driver_mode(mode, level);

    if (level == LEVEL::LOW)
        impl_->udp_->InitCmdData(impl_->low_cmd_);
    else
        impl_->udp_->InitCmdData(impl_->high_cmd_);

    // Locks the process memory (mlockall) and requests real-time scheduling for the calling thread.
    UNITREE_LEGGED_SDK::InitEnvironment();

    ip_ = TARGET_IP;
    port_ = TARGET_PORT;
    std::cerr<<"ROBOT_IP: "<<ip_<<std::endl;
    std::cerr<<"ROBOT_PORT: "<<port_<<std::endl;


}

/**
 * @brief DriverUnitreeB1::~DriverUnitreeB1 stops the threads before the members they use are destroyed.
 *        This matters only if deinitialize() was not called (e.g. an exception was thrown).
 */
DriverUnitreeB1::~DriverUnitreeB1()
{
    _stop_control_thread();
    _stop_state_thread();
}

/**
 * @brief DriverUnitreeB1::get_target_ip returns the Robot IP (TARGET_IP) address. For high-level mode,
 *                  the IP address is usually "192.168.123.220" and "192.168.123.10" for low-level mode.
 * @return The robot IP address.
 */
std::string DriverUnitreeB1::get_target_ip() const
{
    return ip_;
}


/**
 * @brief DriverUnitreeB1::get_target_port returns the robot port (target port). Usually this value
 *                  corresponds to 8082 for high-level mode and 8007 for low-level driver.
 * @return
 */
int DriverUnitreeB1::get_target_port() const
{
    return port_;
}


/**
 * @brief DriverUnitreeB1::get_motiontime returns the elapsed time in the control loop thread.
 * @return
 */
int DriverUnitreeB1::get_motiontime() const
{
    return motiontime_;
}

/**
 * @brief DriverUnitreeB1::get_realtime_controller returns the elapsed time in the low-level controller.
 * @return
 */
uint32_t DriverUnitreeB1::get_realtime_controller() const
{
    std::scoped_lock lock(data_mutex_);
    return tick_;
}

/**
 * @brief DriverUnitreeB1::get_state_of_charge returns the state of charge of the B1 battery.
 * @return A value from 0-100%
 */
int DriverUnitreeB1::get_state_of_charge() const
{
    std::scoped_lock lock(data_mutex_);
    return state_of_charge_;
}

/**
 * @brief DriverUnitreeB1::is_state_of_charge_available returns true once the state of charge comes from a message of
 *        the robot (get_state_of_charge() returns 0 before).
 * @return true if get_state_of_charge() returns a reading of the robot.
 */
bool DriverUnitreeB1::is_state_of_charge_available() const
{
    std::scoped_lock lock(data_mutex_);
    return state_of_charge_received_;
}

/**
 * @brief DriverUnitreeB1::get_status_message returns the status message of the driver.
 * @return
 */
std::string DriverUnitreeB1::get_status_message() const
{
    return status_msg_;
}


/**
 * @brief DriverUnitreeB1::get_udp_status returns the UDP communication status.
 * @return a 7-dimensional vector containing the UDP communication status. The vector contains
 *      the following ordered data:
 *
 *       unsigned long long TotalCount;	  // total loop count
 *       unsigned long long SendCount;	  // total send count
 *       unsigned long long RecvCount;	  // total receive count
 *       unsigned long long SendError;	  // total send error
 *       unsigned long long FlagError;	  // total flag error
 *       unsigned long long RecvCRCError;  // total reveive CRC error
 *       unsigned long long RecvLoseError; // total lose package count
 */
std::vector<unsigned long long> DriverUnitreeB1::get_udp_status()
{
    std::scoped_lock lock(udp_status_mutex_);
    return upd_status_;
}

/**
 * @brief DriverUnitreeB1::get_connection_status returns a flag that represents the connection status.
 * @return The connection status flag. Returns true if the connection was successful. False otherwise.
 */
bool DriverUnitreeB1::get_connection_status()
{
    return communication_established_;
}

/**
 * @brief DriverUnitreeB1::_update_udp_status updates the UDP status if the data is initialised.
 *
 */
void DriverUnitreeB1::_update_udp_status()
{
    std::scoped_lock lock(udp_status_mutex_);
    upd_status_.at(0) = impl_->udp_->udpState.TotalCount >0 ? impl_->udp_->udpState.TotalCount : 0;
    upd_status_.at(1) = impl_->udp_->udpState.SendCount  >0 ? impl_->udp_->udpState.SendCount : 0;
    upd_status_.at(2) = impl_->udp_->udpState.RecvCount  >0 ? impl_->udp_->udpState.RecvCount : 0;
    upd_status_.at(3) = impl_->udp_->udpState.SendError  >0 ? impl_->udp_->udpState.SendError : 0;
    upd_status_.at(4) = impl_->udp_->udpState.FlagError  >0 ? impl_->udp_->udpState.FlagError : 0;
    upd_status_.at(5) = impl_->udp_->udpState.RecvCRCError >0 ? impl_->udp_->udpState.RecvCRCError : 0;
    upd_status_.at(6) = impl_->udp_->udpState.RecvLoseError >0 ? impl_->udp_->udpState.RecvLoseError : 0;
}


/**
 * @brief DriverUnitreeB1::_set_driver_mode sets the driver mode.
 * @param mode The operation mode. Select the control strategy to command the robot.
 * @param level The control level to be used. HIGH or LOW.
 *              The HIGH level is used to send task space commands
 *              to the robot. The robot constraints are handled by the robot itself using a Unitree internal controller.
 *              The LOW mode is used to send joint position, velocity or torque commands. In this case, you must take into account
 *              all constraints in your controller (joint limits, control input limits, robot balance, self-collision avoidance, etc).
 */
void DriverUnitreeB1::_set_driver_mode(const MODE &mode, const LEVEL &level)
{
    switch (mode)
    {
        case MODE::None:
            std::cerr<<"RobotDriverUnitreeB1::_set_driver_mode. Driver is set to Mode::None. "<<std::endl;
            break;
        case MODE::PositionControl:
            if (level == LEVEL::LOW)
            {
                throw std::runtime_error(std::string("RobotDriverUnitreeB1::_set_driver_mode. PositionControl in low-level mode is not available. "));
            }else { //HIGH LEVEL
                throw std::runtime_error(std::string("RobotDriverUnitreeB1::_set_driver_mode. PositionControl in high-level mode is not available. "));
            }

            break;
        case MODE::VelocityControl:
            if (level == LEVEL::LOW)
            {
                throw std::runtime_error(std::string("RobotDriverUnitreeB1::_set_driver_mode. VelocityControl in low-level mode is not available. "));
            }else { //HIGH LEVEL
                std::cerr<<"RobotDriverUnitreeB1::_set_driver_mode. VelocityControl in high-level mode is experimental. "<<std::endl;
                _initialize_high_cmd_variable();
            }
            break;
        case MODE::ForceControl:
            if (level == LEVEL::LOW)
            {
                throw std::runtime_error(std::string("RobotDriverUnitreeB1::_set_driver_mode. ForceControl in low-level mode is not available. "));
            }else { //HIGH LEVEL
                throw std::runtime_error(std::string("RobotDriverUnitreeB1::_set_driver_mode. ForceControl in high-level mode is not available. "));
            }

            break;
    }
    mode_ = mode;
    level_ = level;
}


/**
 * @brief DriverUnitreeB1::_initialize_high_cmd_variable sets the high_cmd_ (UNITREE_LEGGED_SDK::HighCmd struct) attribute with zeros.
 */
void DriverUnitreeB1::_initialize_high_cmd_variable()
{
    impl_->high_cmd_.mode = 0; // 0:idle, default stand      1:forced stand     2:walk continuously
    impl_->high_cmd_.gaitType = 0;
    impl_->high_cmd_.speedLevel = 0;
    impl_->high_cmd_.footRaiseHeight = 0;
    impl_->high_cmd_.bodyHeight = 0;
    impl_->high_cmd_.euler[0] = 0;
    impl_->high_cmd_.euler[1] = 0;
    impl_->high_cmd_.euler[2] = 0;
    impl_->high_cmd_.velocity[0] = 0.0f;
    impl_->high_cmd_.velocity[1] = 0.0f;
    impl_->high_cmd_.yawSpeed = 0.0f;
    impl_->high_cmd_.reserve = 0;
}

/**
 * @brief DriverUnitreeB1::are_approximately_equal returns true if two doubles are approximately equal
 * @param a A double
 * @param b A double
 * @param epsilon the tolerance
 * @return Returns true if two doubles are approximately equal. False otherwise
 */
bool DriverUnitreeB1::are_approximately_equal(const double &a, const double &b, const double &epsilon)
{
    return std::abs(a - b) < epsilon;
}

/**
 * @brief DriverUnitreeB1::connect This method starts the threads related to the UPD communication between the PC running the
 *                          controller and the B1 hardware (motors, sensors, battery, etc). Furthermore, a thread to update the robot state
 *                          is started automatically. At this stage, there are no control loops running, and consequently, the robot
 *                          will not perform any movement.
 */
void DriverUnitreeB1::connect()
{
    if (current_status_ == STATUS::IDLE)
    {
        _start_state_thread();

        status_msg_ = "connecting...";
        for (int i=0;i<timeout_in_milliseconds_;i++)
        {
            if (get_udp_status().at(2) > 0)
                break;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        _show_status();
        if (get_udp_status().at(2) > 0)
        {
            current_status_ = STATUS::CONNECTED;
            status_msg_ = "connected!";
            communication_established_ = true;
            _show_status();

        }else
        {
            current_status_ = STATUS::IDLE;
            status_msg_ = "Connection failed!";
            _stop_state_thread();
            _show_status();
            throw std::runtime_error("DriverUnitreeB1::connect. Unestablished connection with the B1 robot at "
                                     + ip_ + ":" + std::to_string(port_) + " after "
                                     + std::to_string(timeout_in_milliseconds_) + " ms.");
        }


    }
}

/**
 * @brief DriverUnitreeB1::initialize starts the appropriate threads based on the selected mode of operation.
 *                  This method requires established communication with the robot, i.e. the user must call connect()
 *                  before calling initialize().
 *                  If the operation mode is different from None, the robot may move!
 *                  WARNING: Be prepared to stop the robot with an emergency stop protocol!
 */
void DriverUnitreeB1::initialize()
{
    if (current_status_ == STATUS::CONNECTED)
    {
        switch (mode_)
        {
            case MODE::None:
                break;
            case MODE::PositionControl:
                if (level_ == LEVEL::LOW)
                {
                    std::cerr<<"RobotDriverUnitreeB1::initialize. PositionControl  in low-level mode is not available. "<<std::endl;
                    deinitialize();
                }else{ //HIGH LEVEL
                    std::cerr<<"RobotDriverUnitreeB1::initialize. PositionControl  in high-level mode is not available. "<<std::endl;
                    deinitialize();
                    }
                break;
            case MODE::VelocityControl:

                if (level_ == LEVEL::LOW)
                {
                    std::cerr<<"RobotDriverUnitreeB1::initialize. VelocityControl in low-level mode is not available. "<<std::endl;
                    deinitialize();
                }else { //HIGH LEVEL
                        status_msg_ = "finishing state thread.";
                        _show_status();
                        _stop_state_thread();
                        _start_control_thread();
                        status_msg_ = "starting control thread.";
                        _show_status();
                    }
                break;
            case MODE::ForceControl:
                if (level_ == LEVEL::LOW)
                {
                    std::cerr<<"RobotDriverUnitreeB1::initialize. ForceControl in low-level mode is not available. "<<std::endl;
                    deinitialize();
                }else{
                    std::cerr<<"RobotDriverUnitreeB1::initialize. ForceControl in high-level mode is not available. "<<std::endl;
                    deinitialize();
                }
                break;
        }
        current_status_ = STATUS::INITIALIZED;
        status_msg_ = "Initialized!";
    }else{
        std::cerr<<"RobotDriverUnitreeB1::initialize. The driver must be connected before being initialised. "<<std::endl;
    }
}


/**
 * @brief DriverUnitreeB1::deinitialize stops all communication threads.
 *                  This method requires initialised communication with the robot, i.e. the user must call both connect(),
 *                  and initialize() before calling deinitialize().
 */
void DriverUnitreeB1::deinitialize()
{
    // Without a successful connect(), no thread is running to finish the motion. This happens, for instance,
    // when the SAS driver calls deinitialize() after connect() threw, or when deinitialize() is called twice.
    if (current_status_ != STATUS::CONNECTED && current_status_ != STATUS::INITIALIZED)
    {
        std::cerr<<"DriverUnitreeB1::deinitialize. The driver is not connected. Nothing to deinitialize."<<std::endl;
        return;
    }

    //wait to finish;
    finish_motion_to_deinitialize_ = true;
    std::cerr<<"Waiting to deinitialize..."<<std::endl;

    // The timeout only triggers if the thread that finishes the motion is no longer running.
    const unsigned long long timeout_in_milliseconds = (LIE_DOWN_ROBOT_WHEN_DEINITIALIZE_ ?
                                                        4*lie_down_phase_duration_ : quick_stop_duration_)
                                                       + stand_exit_duration_ + deinitialize_timeout_margin_;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_in_milliseconds);
    while(!the_robot_is_ready_to_deinitialize_){
        if (std::chrono::steady_clock::now() > deadline)
        {
            std::cerr<<"DriverUnitreeB1::deinitialize. The robot did not finish the motion after "
                     <<timeout_in_milliseconds<<" ms. Stopping the threads anyway."<<std::endl;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    };

    std::cerr<<"We are ready to deinitialize!"<<std::endl;
    _stop_control_thread();
    _stop_state_thread();

    status_msg_ = "All threads are stopped!";
    _show_status();

    current_status_ = STATUS::DEINITIALIZED;
    status_msg_ = "Deinitialized!";
    _show_status();
}

/**
 * @brief DriverUnitreeB1::disconnect
 */
void DriverUnitreeB1::disconnect()
{
    current_status_ = STATUS::DISCONNECTED;
    status_msg_ = "Disconnected!";
    _show_status();
}

/**
 * @brief DriverUnitreeB1::get_leg_joint_positions returns the joint positions of the robot legs.
 * @return A tuple containing the robot configuration legs in the following order: Front Right, Front Left, Rear Right, Rear Left.
 */
std::tuple<VectorXd, VectorXd, VectorXd, VectorXd> DriverUnitreeB1::get_leg_joint_positions() const
{
    std::scoped_lock lock(data_mutex_);
    //uFR, uFL, uRR, uRL
    return {qFR_, qFL_, qRR_, qRL_};
}

/**
 * @brief DriverUnitreeB1::get_joint_positions returns the joint positions of the specified leg.
 * @param branch The desired branch (leg). You can use FR (forward right), FL (forward left), RR (rear right), or RL (rear left).
 * @return the current joint positions (unit: radian)
 */
VectorXd DriverUnitreeB1::get_joint_positions(const BRANCH &branch) const
{
    std::scoped_lock lock(data_mutex_);
    switch (branch){

    case BRANCH::FR:
        return qFR_;
    case BRANCH::FL:
        return qFL_;
    case BRANCH::RR:
        return qRR_;
    case BRANCH::RL:
        return qRL_;
    default: // This line is required in GNU/Linux
        throw std::runtime_error("Wrong arguments in RobotDriverUnitreeB1::get_joint_positions");
        break;
    }
}

/**
 * @brief DriverUnitreeB1::get_joint_velocities returns the joint velocities of the specified leg.
 * @param branch The desired branch (leg). You can use FR (forward right), FL (forward left), RR (rear right), or RL (rear left).
 * @return the current joint velocities (unit: radian/second)
 */
VectorXd DriverUnitreeB1::get_joint_velocities(const BRANCH &branch) const
{
    std::scoped_lock lock(data_mutex_);
    switch (branch){

    case BRANCH::FR:
        return qFR_dot_;
    case BRANCH::FL:
        return qFL_dot_;
    case BRANCH::RR:
        return qRR_dot_;
    case BRANCH::RL:
        return qRL_dot_;
    default: // This line is required in GNU/Linux
        throw std::runtime_error("Wrong arguments in RobotDriverUnitreeB1::get_joint_velocities");
        break;
    }
}


/**
 * @brief DriverUnitreeB1::get_joint_accelerations returns the joint accelerations of the specified leg.
 * @param branch The desired branch (leg). You can use FR (forward right), FL (forward left), RR (rear right), or RL (rear left).
 * @return the current joint accelerations (unit: radian/second^2)
 */
VectorXd DriverUnitreeB1::get_joint_accelerations(const BRANCH &branch) const
{
    std::scoped_lock lock(data_mutex_);
    switch (branch){

    case BRANCH::FR:
        return qFR_ddot_;
    case BRANCH::FL:
        return qFL_ddot_;
    case BRANCH::RR:
        return qRR_ddot_;
    case BRANCH::RL:
        return qRL_ddot_;
    default: // This line is required in GNU/Linux
        throw std::runtime_error("Wrong arguments in RobotDriverUnitreeB1::get_joint_accelerations");
        break;
    }

}

/**
 * @brief DriverUnitreeB1::get_joint_estimated_torques returns the estimated joint torques of the specified leg.
 * @param branch The desired branch (leg). You can use FR (forward right), FL (forward left), RR (rear right), or RL (rear left).
 * @return the estimated joint torques (unit: N.m)
 */
VectorXd DriverUnitreeB1::get_joint_estimated_torques(const BRANCH &branch) const
{
    std::scoped_lock lock(data_mutex_);
    switch (branch){

    case BRANCH::FR:
        return tauFR_;
    case BRANCH::FL:
        return tauFL_;
    case BRANCH::RR:
        return tauRR_;
    case BRANCH::RL:
        return tauRL_;
    default: // This line is required in GNU/Linux
        throw std::runtime_error("Wrong arguments in RobotDriverUnitreeB1::get_joint_estimated_torques");
        break;
    }
}


/**
 * @brief DriverUnitreeB1::get_joint_temperatures returns the motor temperatures of the specified leg.
 * @param branch The desired branch (leg). You can use FR (forward right), FL (forward left), RR (rear right), or RL (rear left).
 * @return The motor temperatures.
 */
VectorXd DriverUnitreeB1::get_joint_temperatures(const BRANCH &branch) const
{
    std::scoped_lock lock(data_mutex_);
    switch (branch){

    case BRANCH::FR:
        return temperatureFR_;
    case BRANCH::FL:
        return temperatureFL_;
    case BRANCH::RR:
        return temperatureRR_;
    case BRANCH::RL:
        return temperatureRL_;
    default: // This line is required in GNU/Linux
        throw std::runtime_error("Wrong arguments in RobotDriverUnitreeB1::get_joint_estimated_temperatures");
        break;
    }
}

/**
 * @brief DriverUnitreeB1::get_IMU_orientation returns the IMU-based estimated orientation.
 * @return A unit quaternion, or DQ(0) until the first message of the robot arrives.
 */
DQ DriverUnitreeB1::get_IMU_orientation() const
{
    std::scoped_lock lock(data_mutex_);
    return IMU_orientation_;
}

/**
 * @brief DriverUnitreeB1::get_IMU_rpy_angles returns the roll, pitch, and yaw angles reported by the IMU.
 * @return The angles (unit: rad) in the order roll, pitch, yaw.
 */
Vector3d DriverUnitreeB1::get_IMU_rpy_angles() const
{
    std::scoped_lock lock(data_mutex_);
    return IMU_rpy_;
}

/**
 * @brief DriverUnitreeB1::get_last_IMU_orientation_when_robot_stopped returns the IMU orientation recorded while
 *        the commanded high-level speeds are zero. While the robot walks, it keeps the last recorded value.
 * @return The IMU orientation. It is DQ(1) before the control thread runs.
 */
DQ DriverUnitreeB1::get_last_IMU_orientation_when_robot_stopped() const
{
    std::scoped_lock lock(data_mutex_);
    return last_IMU_orientation_when_robot_stopped_;
}

/**
 * @brief DriverUnitreeB1::get_IMU_gyroscope returns the IMU-based estimated velocities.
 * @return
 */
DQ DriverUnitreeB1::get_IMU_gyroscope() const
{
    std::scoped_lock lock(data_mutex_);
    return IMU_gyroscope_;
}

/**
 * @brief DriverUnitreeB1::get_IMU_accelerometer returns the IMU-based estimated accelerations.
 * @return
 */
DQ DriverUnitreeB1::get_IMU_accelerometer() const
{
    std::scoped_lock lock(data_mutex_);
    return IMU_accelerometer_;
}

/**
 * @brief DriverUnitreeB1::get_odometry_position returns the IMU-based estimated robot position.
 * @return
 */
DQ DriverUnitreeB1::get_odometry_position() const
{
    std::scoped_lock lock(data_mutex_);
    return odometry_position_;
}

/**
 * @brief DriverUnitreeB1::get_body_height returns the estimated body height.
 * @return
 */
double DriverUnitreeB1::get_body_height() const
{
    std::scoped_lock lock(data_mutex_);
    return body_height_;
}

/**
 * @brief DriverUnitreeB1::get_IMU_pose returns the estimated robot pose at the IMU body frame.
 *                         This value is computed using the odometry data (subjected to drift), the body height,
 *                         and the IMU orientation.
 * @return
 */
DQ DriverUnitreeB1::get_IMU_pose() const
{
    DQ r;
    VectorXd vec_auxp;
    double body_height;
    {
        std::scoped_lock lock(data_mutex_);
        r = IMU_orientation_;
        vec_auxp = odometry_position_.vec4();
        body_height = body_height_;
    }

    // This value is used to match the height in the CoppeliaSim model
    const double hoffset = 0.025;
    const double x = vec_auxp(1);
    const double y = vec_auxp(2);
    const double z = body_height + hoffset;
    const DQ p = x*i_ + y*j_ + z*k_;

    return (r + E_*0.5*p*r).normalize();
}


/**
 * @brief DriverUnitreeB1::get_mobile_platform_configuration_from_IMU_pose returns the configuration of the holonomic mobile platform.
 * @return A vector containing the x-position, y-position, and the rotation (yaw) angle.
 */
VectorXd DriverUnitreeB1::get_mobile_platform_configuration_from_IMU_pose() const
{
    auto x = get_IMU_pose();
    auto axis = x.rotation_axis().vec4();
    if (axis(3)<0)
        x = -x;
    auto p = x.translation().vec3();
    auto rangle = x.P().rotation_angle();
    return (VectorXd(3)<< p(0), p(1), rangle).finished();
}


/**
 * @brief DriverUnitreeB1::get_high_level_angular_velocity returns the angular velocities when in High level mode
 * @return The angular velocity (yaw_speed*k_)
 */

DQ DriverUnitreeB1::get_high_level_angular_velocity() const
{
    std::scoped_lock lock(data_mutex_);
    return high_level_angular_velocity_;
}

/**
 * @brief DriverUnitreeB1::get_high_level_linear_velocity returns the linear velocities when in High level mode
 * @return The planar joint velocties (x_dot*i_ + y_dot*j_)
 */
DQ DriverUnitreeB1::get_high_level_linear_velocity() const
{
    std::scoped_lock lock(data_mutex_);
    return high_level_linear_velocity_;
}


/**
 * @brief DriverUnitreeB1::set_high_level_forward_speed sets the target forward speed of the holonomic mobile platform.
 * @param forward_speed The desired forward speed. This method is used when the driver is set in high-level.
 */
void DriverUnitreeB1::set_high_level_forward_speed(const double &forward_speed)
{
    double side_speed;
    double yaw_speed;
    {
        std::scoped_lock lock(data_mutex_);
        side_speed = high_level_side_speed_;
        yaw_speed = high_level_yaw_speed_;
    }
    set_high_level_speed(forward_speed, side_speed, yaw_speed);
}

/**
 * @brief DriverUnitreeB1::set_high_level_yaw_speed sets the yaw speed of the holonomic mobile platform.
 * @param yaw_speed The desired yaw speed. This method is used when the driver is set in high-level.
 */
void DriverUnitreeB1::set_high_level_yaw_speed(const double &yaw_speed)
{
    double forward_speed;
    double side_speed;
    {
        std::scoped_lock lock(data_mutex_);
        forward_speed = high_level_forward_speed_;
        side_speed = high_level_side_speed_;
    }
    set_high_level_speed(forward_speed, side_speed, yaw_speed);
}

/**
 * @brief DriverUnitreeB1::set_high_level_forward_and_yaw_speed sets the target forward and yaw speeds of the holonomic mobile platform.
 *                         This method is used when the driver is set in high-level.
 * @param forward_speed The desired forward speed.
 * @param yaw_speed The desired yaw speed.
 */
void DriverUnitreeB1::set_high_level_forward_and_yaw_speed(const double &forward_speed, const double &yaw_speed)
{
    double side_speed;
    {
        std::scoped_lock lock(data_mutex_);
        side_speed = high_level_side_speed_;
    }
    set_high_level_speed(forward_speed, side_speed, yaw_speed);
}

/**
 * @brief DriverUnitreeB1::set_high_level_speed sets the target forward, side and yaw speeds of the holonomic mobile platform.
 *                         This method is used when the driver is set in high-level. The speeds are saturated to the
 *                         ranges of the HighCmd struct: forward [-0.8, 1.2] m/s, side [-0.25, 0.25] m/s, and
 *                         yaw [-0.75, 0.75] rad/s.
 * @param forward_speed The desired forward speed.
 * @param side_speed  The desired side speed.
 * @param yaw_speed The desired yaw speed.
 * @throws std::invalid_argument if any speed is not finite. In that case, all speeds are set to zero.
 */
void DriverUnitreeB1::set_high_level_speed(const double &forward_speed, const double &side_speed, const double &yaw_speed)
{
    std::scoped_lock lock(data_mutex_);
    if (!std::isfinite(forward_speed) || !std::isfinite(side_speed) || !std::isfinite(yaw_speed))
    {
        high_level_forward_speed_ = 0;
        high_level_side_speed_ = 0;
        high_level_yaw_speed_ = 0;
        throw std::invalid_argument("DriverUnitreeB1::set_high_level_speed. The speeds must be finite. The robot is commanded to stop.");
    }
    high_level_forward_speed_ = std::clamp(forward_speed, min_forward_speed_, max_forward_speed_);
    high_level_side_speed_ = std::clamp(side_speed, -max_side_speed_, max_side_speed_);
    high_level_yaw_speed_ = std::clamp(yaw_speed, -max_yaw_speed_, max_yaw_speed_);
}

/**
 * @brief DriverUnitreeB1::get_high_level_forward_speed_reference returns the mobile platform velocities.
 * @return
 */
double DriverUnitreeB1::get_high_level_forward_speed_reference() const
{
    std::scoped_lock lock(data_mutex_);
    return high_level_forward_speed_;
}

/**
 * @brief DriverUnitreeB1::get_high_level_yaw_speed_reference returns the yaw speed of the mobile platform.
 * @return
 */
double DriverUnitreeB1::get_high_level_yaw_speed_reference() const
{
    std::scoped_lock lock(data_mutex_);
    return high_level_yaw_speed_;
}

/**
 * @brief DriverUnitreeB1::set_target_behavior sets what the robot does in MODE::VelocityControl: walk with the
 *        target speeds (TARGET_BEHAVIOR::VELOCITY), or stop and stand with the target pose (TARGET_BEHAVIOR::STAND).
 *        A change of the target behavior resets the target speeds and the target pose to zero (neutral pose), so
 *        that an old target is never applied after the change. See _command_stand_or_leave_it() for the transitions.
 * @param target_behavior The target behavior.
 */
void DriverUnitreeB1::set_target_behavior(const TARGET_BEHAVIOR &target_behavior)
{
    std::scoped_lock lock(data_mutex_);
    if (target_behavior == target_behavior_)
        return;
    target_behavior_ = target_behavior;
    high_level_forward_speed_ = 0;
    high_level_side_speed_ = 0;
    high_level_yaw_speed_ = 0;
    stand_roll_ = 0;
    stand_pitch_ = 0;
    stand_yaw_ = 0;
    stand_body_height_delta_ = 0;
}

/**
 * @brief DriverUnitreeB1::get_target_behavior returns the target behavior.
 * @return The target behavior.
 */
DriverUnitreeB1::TARGET_BEHAVIOR DriverUnitreeB1::get_target_behavior() const
{
    std::scoped_lock lock(data_mutex_);
    return target_behavior_;
}

/**
 * @brief DriverUnitreeB1::set_high_level_stand_euler_angles sets the target roll, pitch, and yaw angles of the
 *        body while the robot stands (TARGET_BEHAVIOR::STAND). They are saturated to the ranges of the HighCmd
 *        struct: roll [-0.3, 0.3], pitch [-0.3, 0.3], and yaw [-0.6, 0.6] rad.
 * @param roll The roll angle (rad).
 * @param pitch The pitch angle (rad).
 * @param yaw The yaw angle (rad).
 * @throws std::invalid_argument if any angle is not finite. In that case, all angles are set to zero.
 */
void DriverUnitreeB1::set_high_level_stand_euler_angles(const double &roll, const double &pitch, const double &yaw)
{
    std::scoped_lock lock(data_mutex_);
    if (!std::isfinite(roll) || !std::isfinite(pitch) || !std::isfinite(yaw))
    {
        stand_roll_ = 0;
        stand_pitch_ = 0;
        stand_yaw_ = 0;
        throw std::invalid_argument("DriverUnitreeB1::set_high_level_stand_euler_angles. The angles must be finite. "
                                    "The angles are set to zero.");
    }
    stand_roll_ = std::clamp(roll, -max_stand_roll_, max_stand_roll_);
    stand_pitch_ = std::clamp(pitch, -max_stand_pitch_, max_stand_pitch_);
    stand_yaw_ = std::clamp(yaw, -max_stand_yaw_, max_stand_yaw_);
}

/**
 * @brief DriverUnitreeB1::set_high_level_stand_body_height sets the target body height while the robot stands
 *        (TARGET_BEHAVIOR::STAND), with respect to the default height of the robot. It is saturated to the range
 *        of the HighCmd struct, [-0.16, 0.16] m.
 * @param body_height_delta The body height with respect to the default height (m).
 * @throws std::invalid_argument if the height is not finite. In that case, it is set to zero.
 */
void DriverUnitreeB1::set_high_level_stand_body_height(const double &body_height_delta)
{
    std::scoped_lock lock(data_mutex_);
    if (!std::isfinite(body_height_delta))
    {
        stand_body_height_delta_ = 0;
        throw std::invalid_argument("DriverUnitreeB1::set_high_level_stand_body_height. The height must be finite. "
                                    "The height is set to zero.");
    }
    stand_body_height_delta_ = std::clamp(body_height_delta, -max_stand_body_height_delta_, max_stand_body_height_delta_);
}

/**
 * @brief DriverUnitreeB1::get_high_level_stand_pose_reference returns the target pose while the robot stands.
 * @return {roll, pitch, yaw, body height delta}, after the saturation.
 */
std::tuple<double, double, double, double> DriverUnitreeB1::get_high_level_stand_pose_reference() const
{
    std::scoped_lock lock(data_mutex_);
    return {stand_roll_, stand_pitch_, stand_yaw_, stand_body_height_delta_};
}

/**
 * @brief DriverUnitreeB1::is_standing returns true while the robot is commanded in FORCE_STAND because of
 *        TARGET_BEHAVIOR::STAND, including the time in the neutral pose before walking again.
 * @return true while the robot stands.
 */
bool DriverUnitreeB1::is_standing() const
{
    return standing_;
}

/**
 * @brief DriverUnitreeB1::show_high_mode displays the current high-level mode
 */
void DriverUnitreeB1::show_high_mode() const
{
    HIGH_LEVEL_MODE current_high_level_mode;
    {
        std::scoped_lock lock(data_mutex_);
        current_high_level_mode = current_high_level_mode_;
    }
    switch(current_high_level_mode){

    case HIGH_LEVEL_MODE::IDLE_DEFAULT_STAND:
        std::cerr<<"IDLE_DEFAULT_STAND"<<std::endl;
        break;
    case HIGH_LEVEL_MODE::FORCE_STAND:
        std::cerr<<"FORCE_STAND"<<std::endl;
        break;
    case HIGH_LEVEL_MODE::TARGET_VELOCITY_WALKING:
        std::cerr<<"TARGET_VELOCITY_WALKING"<<std::endl;
        break;
    case HIGH_LEVEL_MODE::PATH_MODE_WALKING:
        std::cerr<<"PATH_MODE_WALKING"<<std::endl;
        break;
    case HIGH_LEVEL_MODE::POSITION_STAND_DOWN:
        std::cerr<<"POSITION_STAND_DOWN"<<std::endl;
        break;
    case HIGH_LEVEL_MODE::POSITION_STAND_UP:
        std::cerr<<"POSITION_STAND_UP"<<std::endl;
        break;
    case HIGH_LEVEL_MODE::DAMPING_MODE:
        std::cerr<<"DAMPING_MODE"<<std::endl;
        break;
    case HIGH_LEVEL_MODE::RECOVERY_STAND:
        std::cerr<<"RECOVERY_STAND"<<std::endl;
        break;
    }
}

/**
 * @brief DriverUnitreeB1::get_current_high_mode returns the high-level mode reported by the robot.
 * @return The current high-level mode.
 */
DriverUnitreeB1::HIGH_LEVEL_MODE DriverUnitreeB1::get_current_high_mode() const
{
    std::scoped_lock lock(data_mutex_);
    return current_high_level_mode_;
}

/**
 * @brief DriverUnitreeB1::get_current_gait_type returns the gait type reported by the robot.
 * @return The current gait type.
 */
DriverUnitreeB1::GAIT_TYPE DriverUnitreeB1::get_current_gait_type() const
{
    std::scoped_lock lock(data_mutex_);
    return current_gait_type_;
}

/**
 * @brief DriverUnitreeB1::high_level_mode_to_string converts a high-level mode to a string.
 * @param mode The high-level mode.
 * @return The name of the mode, e.g. "TARGET_VELOCITY_WALKING".
 */
std::string DriverUnitreeB1::high_level_mode_to_string(const HIGH_LEVEL_MODE &mode)
{
    switch (mode) {
    case HIGH_LEVEL_MODE::IDLE_DEFAULT_STAND: return "IDLE_DEFAULT_STAND";
    case HIGH_LEVEL_MODE::FORCE_STAND: return "FORCE_STAND";
    case HIGH_LEVEL_MODE::TARGET_VELOCITY_WALKING: return "TARGET_VELOCITY_WALKING";
    case HIGH_LEVEL_MODE::PATH_MODE_WALKING: return "PATH_MODE_WALKING";
    case HIGH_LEVEL_MODE::POSITION_STAND_DOWN: return "POSITION_STAND_DOWN";
    case HIGH_LEVEL_MODE::POSITION_STAND_UP: return "POSITION_STAND_UP";
    case HIGH_LEVEL_MODE::DAMPING_MODE: return "DAMPING_MODE";
    case HIGH_LEVEL_MODE::RECOVERY_STAND: return "RECOVERY_STAND";
    }
    return "UNKNOWN";
}

/**
 * @brief DriverUnitreeB1::gait_type_to_string converts a gait type to a string.
 * @param gait_type The gait type.
 * @return The name of the gait type, e.g. "TROT".
 */
std::string DriverUnitreeB1::gait_type_to_string(const GAIT_TYPE &gait_type)
{
    switch (gait_type) {
    case GAIT_TYPE::IDLE: return "IDLE";
    case GAIT_TYPE::TROT: return "TROT";
    case GAIT_TYPE::TROT_RUNNING: return "TROT_RUNNING";
    case GAIT_TYPE::CLIMB_STAIR: return "CLIMB_STAIR";
    case GAIT_TYPE::TROT_OBSTACLE: return "TROT_OBSTACLE";
    }
    return "UNKNOWN";
}

/**
 * @brief DriverUnitreeB1::get_motion_time returns the elapsed time of the thread control loop.
 * @return
 */
unsigned long long DriverUnitreeB1::get_motion_time() const
{
    return motiontime_;
}




/**
 * @brief DriverUnitreeB1::_robot_control updates the robot state and sets the command according to the operation mode.
 *        It is used by the control thread.
 */
void DriverUnitreeB1::_robot_control()
{
    motiontime_ += motiontime_increment_;
    _update_data_from_robot_state();
    switch (mode_)
    {
    case MODE::None:
        break;
    case MODE::PositionControl:
        break;
    case MODE::VelocityControl:
        // The constructor rejects VelocityControl in low-level mode.
        if (level_ == LEVEL::HIGH)
        {
            if (!finish_motion_to_deinitialize_)
            {
                double forward_speed;
                double side_speed;
                double yaw_speed;
                double w;
                double vx;
                double vy;
                TARGET_BEHAVIOR target_behavior;
                {
                    std::scoped_lock lock(data_mutex_);
                    forward_speed = high_level_forward_speed_;
                    side_speed = high_level_side_speed_;
                    yaw_speed = high_level_yaw_speed_;
                    w = high_level_angular_velocity_.vec3()(2);
                    const VectorXd vec_linear_velocity = high_level_linear_velocity_.vec3();
                    vx = vec_linear_velocity(0);
                    vy = vec_linear_velocity(1);
                    target_behavior = target_behavior_;
                }
                // Standing (or leaving the stand pose) takes priority over the target speeds.
                if (_command_stand_or_leave_it(target_behavior, w, vx, vy))
                    break;

                bool all_speeds_are_zero = are_approximately_equal(forward_speed, 0.0) &&
                                           are_approximately_equal(side_speed, 0.0) &&
                                           are_approximately_equal(yaw_speed, 0.0);
                if (all_speeds_are_zero)
                {
                    std::scoped_lock lock(data_mutex_);
                    last_IMU_orientation_when_robot_stopped_ = IMU_orientation_;
                }
                bool force_stand_mode = flag_in_custom_flags(CUSTOM_FLAGS::FORCE_STAND_MODE_WHEN_HIGH_LEVEL_VELOCITIES_ARE_ZERO, custom_flags_);
                if (all_speeds_are_zero)
                {
                    if (force_stand_mode)
                    {
                        // It the robot velocities are higher than a threshold, the FORCE_STAND mode can not stop the robot.
                        // Therefore, I first use TARGET_VELOCITY_WALKING to stop the robot and FORCE_STAND to stop the gait.
                        if (std::abs(w) >= speed_threshold_to_force_stand_mode_ ||
                            std::abs(vx)>= speed_threshold_to_force_stand_mode_ ||
                            std::abs(vy)>= speed_threshold_to_force_stand_mode_)
                            _command_in_high_level_mode(HIGH_LEVEL_MODE::TARGET_VELOCITY_WALKING, 0.0,0.0,0.0);
                        else
                            _command_in_high_level_mode(HIGH_LEVEL_MODE::FORCE_STAND, 0.0, 0.0, 0.0);
                    }
                    else
                        _command_in_high_level_mode(HIGH_LEVEL_MODE::TARGET_VELOCITY_WALKING, 0.0,0.0,0.0);
                }
                else
                {
                    _command_in_high_level_mode(HIGH_LEVEL_MODE::TARGET_VELOCITY_WALKING, forward_speed,
                                                                                          side_speed,
                                                                                          yaw_speed);
                }


            }else{
                // This part of the code is executed when the driver is deinitialized.
                // A standing robot first goes back to the neutral pose, so that it never walks with a tilted body.
                if (_command_stand_or_leave_it(TARGET_BEHAVIOR::VELOCITY, 0.0, 0.0, 0.0))
                    break;

                // The start time belongs to this object (a function-local static would be shared by every
                // instance and would never be reset).
                if (!deinitialize_sequence_started_)
                {
                    deinitialize_start_time_ = motiontime_;
                    deinitialize_sequence_started_ = true;
                }
                const unsigned long long frozen_time = deinitialize_start_time_;
                const unsigned long long elapsed_time = motiontime_ - frozen_time;

                // This thread runs every 2 ms with real-time priority, so each phase is reported only once.
                auto enter_phase = [this](const int& phase, const std::string& message)
                {
                    const bool is_new_phase = (phase != deinitialize_phase_);
                    if (is_new_phase)
                    {
                        deinitialize_phase_ = phase;
                        if (verbosity_)
                            std::cerr<<message<<std::endl;
                    }
                    return is_new_phase;
                };

                if (!LIE_DOWN_ROBOT_WHEN_DEINITIALIZE_)
                {
                    // FAST PATH: no lie-down requirement.
                    // Just kill the walking velocity for a short window, then go idle.
                    if (elapsed_time < quick_stop_duration_)
                    {
                        enter_phase(0, "Stopping (fast deinit)...");
                        _command_in_high_level_mode(HIGH_LEVEL_MODE::TARGET_VELOCITY_WALKING, 0, 0, 0);
                    }
                    else
                    {
                        enter_phase(1, "IDLE (fast deinit)");
                        _command_in_high_level_mode(HIGH_LEVEL_MODE::IDLE_DEFAULT_STAND, 0, 0, 0);
                        the_robot_is_ready_to_deinitialize_ = true;
                    }
                }
                else{
                    // Original full sequence: stop -> stand up -> stand down -> damping -> idle
                    const unsigned long long deltatime = lie_down_phase_duration_;
                    if (elapsed_time < deltatime)
                    {
                        enter_phase(0, "Stopping...");
                        _command_in_high_level_mode(HIGH_LEVEL_MODE::TARGET_VELOCITY_WALKING, 0, 0, 0);
                    }
                    else if (elapsed_time < 2*deltatime)
                    {
                        HIGH_LEVEL_MODE current_high_level_mode;
                        {
                            std::scoped_lock lock(data_mutex_);
                            current_high_level_mode = current_high_level_mode_;
                        }
                        if (current_high_level_mode == HIGH_LEVEL_MODE::DAMPING_MODE)
                        {
                            enter_phase(1, "ROBOT IS DAMPING MODE. I WILL IGNORE THE POSITION_STAND_UP...");
                        }else
                        {
                            enter_phase(1, "POSITION_STAND_UP...");
                            _command_in_high_level_mode(HIGH_LEVEL_MODE::POSITION_STAND_UP, 0, 0, 0);
                        }
                    }
                    else if (elapsed_time < 3*deltatime)
                    {
                        enter_phase(2, "POSITION_STAND_DOWN...");
                        _command_in_high_level_mode(HIGH_LEVEL_MODE::POSITION_STAND_DOWN, 0, 0, 0);
                    }
                    else if (elapsed_time < 4*deltatime)
                    {
                        enter_phase(3, "DAMPING_MODE...");
                        _command_in_high_level_mode(HIGH_LEVEL_MODE::DAMPING_MODE, 0, 0, 0);
                    }
                    else{
                        if (enter_phase(4, "IDLE"))
                            show_high_mode();
                        _command_in_high_level_mode(HIGH_LEVEL_MODE::IDLE_DEFAULT_STAND, 0, 0, 0);
                        the_robot_is_ready_to_deinitialize_ = true;
                    }
                }
            }
        }
        break;
    case MODE::ForceControl:
        break;
    }
}

/**
 * @brief DriverUnitreeB1::_command_in_high_level_mode sets the high_cmd_ struct with the desired target velocities and sents to the robot.
 * @param high_level_mode The high level mode. This can be
 *       IDLE_DEFAULT_STAND,
 *       FORCE_STAND,
 *       TARGET_VELOCITY_WALKING,
 *       PATH_MODE_WALKING,
 *       POSITION_STAND_DOWN,
 *       POSITION_STAND_UP,
 *       DAMPING_MODE,
 *       RECOVERY_STAND
 *
 *
 * @param forward_vel The target forward velocity.
 * @param side_vel The target side velocity.
 * @param yaw_speed The target yaw velocity.
 */
void DriverUnitreeB1::_command_in_high_level_mode(const HIGH_LEVEL_MODE& high_level_mode,
                                                       const double& forward_vel,
                                                       const double &side_vel,
                                                       const double& yaw_speed)
{
    _initialize_high_cmd_variable();
    impl_->high_cmd_.mode = high_level_mode_map_.at(high_level_mode);
    impl_->high_cmd_.velocity[0] = forward_vel;
    impl_->high_cmd_.velocity[1] = side_vel;
    impl_->high_cmd_.yawSpeed = yaw_speed;
    impl_->udp_->SetSend(impl_->high_cmd_);
}


/**
 * @brief DriverUnitreeB1::_command_force_stand sets the high_cmd_ struct to FORCE_STAND with the given pose and
 *        sends it to the robot. The pose must already be within the ranges of the robot.
 * @param roll The roll angle (rad).
 * @param pitch The pitch angle (rad).
 * @param yaw The yaw angle (rad).
 * @param body_height_delta The body height with respect to the default height of the robot (m).
 */
void DriverUnitreeB1::_command_force_stand(const double &roll, const double &pitch, const double &yaw,
                                           const double &body_height_delta)
{
    _initialize_high_cmd_variable();
    impl_->high_cmd_.mode = high_level_mode_map_.at(HIGH_LEVEL_MODE::FORCE_STAND);
    impl_->high_cmd_.euler.at(0) = roll;
    impl_->high_cmd_.euler.at(1) = pitch;
    impl_->high_cmd_.euler.at(2) = yaw;
    impl_->high_cmd_.bodyHeight = body_height_delta;
    impl_->udp_->SetSend(impl_->high_cmd_);
}

/**
 * @brief DriverUnitreeB1::_command_stand_or_leave_it commands the robot while it stands, or while it leaves the
 *        stand pose. It is used by the control thread.
 *
 *        - TARGET_BEHAVIOR::STAND: the robot walks with zero velocity until its velocities are below
 *          speed_threshold_to_force_stand_mode_ (FORCE_STAND cannot stop a moving robot). From then on, it stands
 *          (FORCE_STAND) with the target pose, whatever its measured velocities.
 *        - TARGET_BEHAVIOR::VELOCITY after standing: the robot stands in the neutral pose for stand_exit_duration_,
 *          as in unitree_legged_sdk/example/example_walk.cpp, so that it does not start walking with a tilted body.
 *
 * @param target_behavior The target behavior.
 * @param w The measured yaw rate.
 * @param vx The measured forward velocity.
 * @param vy The measured side velocity.
 * @return true if the robot was commanded; false if the robot neither stands nor leaves the stand pose, so the
 *         caller commands it.
 */
bool DriverUnitreeB1::_command_stand_or_leave_it(const TARGET_BEHAVIOR &target_behavior,
                                                 const double &w, const double &vx, const double &vy)
{
    if (target_behavior == TARGET_BEHAVIOR::STAND)
    {
        leaving_stand_ = false;
        if (!standing_)
        {
            if (std::abs(w) >= speed_threshold_to_force_stand_mode_ ||
                std::abs(vx)>= speed_threshold_to_force_stand_mode_ ||
                std::abs(vy)>= speed_threshold_to_force_stand_mode_)
            {
                _command_in_high_level_mode(HIGH_LEVEL_MODE::TARGET_VELOCITY_WALKING, 0.0, 0.0, 0.0);
                return true;
            }
            standing_ = true;
            if (verbosity_)
                std::cerr<<"DriverUnitreeB1. The robot is stopped. FORCE_STAND."<<std::endl;
            // The orientation of the robot when it starts standing (the frame F_f of sas_tools).
            std::scoped_lock lock(data_mutex_);
            last_IMU_orientation_when_robot_stopped_ = IMU_orientation_;
        }

        double roll;
        double pitch;
        double yaw;
        double body_height_delta;
        {
            std::scoped_lock lock(data_mutex_);
            roll = stand_roll_;
            pitch = stand_pitch_;
            yaw = stand_yaw_;
            body_height_delta = stand_body_height_delta_;
        }
        _command_force_stand(roll, pitch, yaw, body_height_delta);
        return true;
    }

    if (!standing_)
        return false;

    if (!leaving_stand_)
    {
        leaving_stand_ = true;
        leave_stand_start_time_ = motiontime_;
        if (verbosity_)
            std::cerr<<"DriverUnitreeB1. Leaving FORCE_STAND: neutral pose for "<<stand_exit_duration_<<" ms."<<std::endl;
    }
    if (motiontime_ - leave_stand_start_time_ < stand_exit_duration_)
    {
        _command_force_stand(0.0, 0.0, 0.0, 0.0);
        return true;
    }
    standing_ = false;
    leaving_stand_ = false;
    return false;
}


/**
 * @brief DriverUnitreeB1::_show_status displays the driver status if the verbosity flag is enabled.
 */
void DriverUnitreeB1::_show_status()
{
    if (verbosity_)
        std::cerr<<status_msg_<<std::endl;
}

/**
 * @brief DriverUnitreeB1::_update_data_from_robot_state callback method used in the thread related to the robot state.
 *        It must be called without holding data_mutex_.
 */
void DriverUnitreeB1::_update_data_from_robot_state()
{
    if (level_ == LEVEL::LOW)
    {
        impl_->udp_->GetRecv(impl_->low_state_);
        std::scoped_lock lock(data_mutex_);
        _update_joint_data(impl_->low_state_);
        _update_battery_data(impl_->low_state_);
        _update_IMU_data(impl_->low_state_);

        // real-time from motion controller
        tick_ = impl_->low_state_.tick;
    }else{
        impl_->udp_->GetRecv(impl_->high_state_);
        std::scoped_lock lock(data_mutex_);
        _update_joint_data(impl_->high_state_);
        _update_battery_data(impl_->high_state_);
        _update_IMU_data(impl_->high_state_);
        odometry_position_ = impl_->high_state_.position.at(0)*i_+
                             impl_->high_state_.position.at(1)*j_+
                             impl_->high_state_.position.at(2)*k_;
        body_height_ = impl_->high_state_.bodyHeight;
        // An exception here would terminate the process from the thread. Thus, a mode or gait type that is
        // not in the map (e.g., an undocumented value of the firmware) keeps the last known value.
        const auto mode = high_level_mode_map_inv_.find(impl_->high_state_.mode);
        if (mode != high_level_mode_map_inv_.end())
            current_high_level_mode_ = mode->second;
        const auto gait_type = gait_type_map_inv_.find(impl_->high_state_.gaitType);
        if (gait_type != gait_type_map_inv_.end())
            current_gait_type_ = gait_type->second;

        high_level_linear_velocity_  = impl_->high_state_.velocity.at(0)*i_+
                                       impl_->high_state_.velocity.at(1)*j_;

        // this value impl_->high_state_.velocity.at(2)*k_ is not working. Therefore, I extracted the angular
        // velocity from yawSpeed.
        high_level_angular_velocity_ = impl_->high_state_.yawSpeed*k_;
    }
}


/**
 * @brief DriverUnitreeB1::_robot_update This method updates the robot state. This includes the
 *        joint positions, velocities, accelerations, torques, and temperatures.
 */
void DriverUnitreeB1::_robot_update()
{
    motiontime_ += motiontime_increment_;
    _update_data_from_robot_state();
    if (finish_motion_to_deinitialize_)
        the_robot_is_ready_to_deinitialize_ = true;
}




/**
 * @brief DriverUnitreeB1::_start_state_thread starts the thread that receives the robot state. This thread
 *        sends the current command without changing it, so it can not move the robot.
 */
void DriverUnitreeB1::_start_state_thread()
{
    if (state_thread_ && state_thread_->is_running())
        return;

    state_thread_ = std::make_unique<marinholab::sas::core::ThreadManager>(
        "b1_state",
        dt_,
        [this](){_state_loop_callback();},
        thread_priority_,
        -1);
    state_thread_->start();
}

/**
 * @brief DriverUnitreeB1::_stop_state_thread stops and releases the state thread, if one is running.
 */
void DriverUnitreeB1::_stop_state_thread()
{
    if (state_thread_)
    {
        state_thread_->stop();
        state_thread_.reset();
    }
}

/**
 * @brief DriverUnitreeB1::_state_loop_callback runs one tick of the state thread: receives the robot state,
 *        updates the robot data, and sends the current command.
 */
void DriverUnitreeB1::_state_loop_callback()
{
    try
    {
        impl_->udp_->Recv();
        _robot_update();
        impl_->udp_->Send();
        _update_udp_status();
    }
    catch (const std::exception& e)
    {
        // Nothing can catch an exception thrown from this thread.
        _report_loop_exception("state", e.what());
    }
}

/**
 * @brief DriverUnitreeB1::_start_control_thread starts the thread that commands the robot.
 */
void DriverUnitreeB1::_start_control_thread()
{
    if (control_thread_ && control_thread_->is_running())
        return;

    control_thread_ = std::make_unique<marinholab::sas::core::ThreadManager>(
        "b1_control",
        dt_,
        [this](){_control_loop_callback();},
        thread_priority_,
        -1);
    control_thread_->start();
}

/**
 * @brief DriverUnitreeB1::_stop_control_thread stops and releases the control thread, if one is running.
 *        When this method returns, the control thread no longer commands the robot.
 */
void DriverUnitreeB1::_stop_control_thread()
{
    if (control_thread_)
    {
        control_thread_->stop();
        control_thread_.reset();
    }
}

/**
 * @brief DriverUnitreeB1::_control_loop_callback runs one tick of the control thread: receives the robot state,
 *        sets the command according to the operation mode, and sends it. If an exception is thrown, the robot
 *        is commanded to stop walking.
 */
void DriverUnitreeB1::_control_loop_callback()
{
    try
    {
        impl_->udp_->Recv();
        _robot_control();
    }
    catch (const std::exception& e)
    {
        // Nothing can catch an exception thrown from this thread. Thus, the safest action is to stop the robot.
        _report_loop_exception("control", e.what());
        try
        {
            _command_in_high_level_mode(HIGH_LEVEL_MODE::TARGET_VELOCITY_WALKING, 0, 0, 0);
        }
        catch (const std::exception& e_stop)
        {
            _report_loop_exception("control", e_stop.what());
        }
    }
    impl_->udp_->Send();
    _update_udp_status();
}

/**
 * @brief DriverUnitreeB1::_report_loop_exception reports the first exception caught in a thread callback and
 *        requests the shutdown. The callbacks run every 2 ms, so the following exceptions are not reported.
 * @param thread_name The name of the thread.
 * @param what The message of the exception.
 */
void DriverUnitreeB1::_report_loop_exception(const std::string &thread_name, const std::string &what)
{
    if (!loop_exception_reported_.exchange(true))
    {
        std::cerr<<"DriverUnitreeB1::_report_loop_exception. Exception in the "<<thread_name
                 <<" thread: "<<what<<". Requesting shutdown."<<std::endl;
        shutdown_signaler_->shutdown();
    }
}


/**
 * @brief DriverUnitreeB1::_update_joint_data updates the robot state related to the legs. This includes the joint positions, velocities,
 *                      accelerations, torques, and motor temperatures.
 * @param state The high-level or low-level structure to store the robot data.
 */
template<typename T>
void DriverUnitreeB1::_update_joint_data(const T &state)
{
    for (int i = 0; i<3;i++)
    {
        // Update the joint positions
        qFR_(i) = state.motorState.at(impl_->FR_index_.at(i)).q;
        qFL_(i) = state.motorState.at(impl_->FL_index_.at(i)).q;
        qRL_(i) = state.motorState.at(impl_->RL_index_.at(i)).q;
        qRR_(i) = state.motorState.at(impl_->RR_index_.at(i)).q;

        // Update the joint velocities
        qFR_dot_(i) = state.motorState.at(impl_->FR_index_.at(i)).dq;
        qFL_dot_(i) = state.motorState.at(impl_->FL_index_.at(i)).dq;
        qRL_dot_(i) = state.motorState.at(impl_->RL_index_.at(i)).dq;
        qRR_dot_(i) = state.motorState.at(impl_->RR_index_.at(i)).dq;

        // Update the joint accelerations
        qFR_ddot_(i) = state.motorState.at(impl_->FR_index_.at(i)).ddq;
        qFL_ddot_(i) = state.motorState.at(impl_->FL_index_.at(i)).ddq;
        qRL_ddot_(i) = state.motorState.at(impl_->RL_index_.at(i)).ddq;
        qRR_ddot_(i) = state.motorState.at(impl_->RR_index_.at(i)).ddq;

        // Update the estimated joint torques output
        tauFR_(i) = state.motorState.at(impl_->FR_index_.at(i)).tauEst;
        tauFL_(i) = state.motorState.at(impl_->FL_index_.at(i)).tauEst;
        tauRL_(i) = state.motorState.at(impl_->RL_index_.at(i)).tauEst;
        tauRR_(i) = state.motorState.at(impl_->RR_index_.at(i)).tauEst;

        temperatureFR_(i) = state.motorState.at(impl_->FR_index_.at(i)).temperature;
        temperatureFL_(i) = state.motorState.at(impl_->FL_index_.at(i)).temperature;
        temperatureRL_(i) = state.motorState.at(impl_->RL_index_.at(i)).temperature;
        temperatureRR_(i) = state.motorState.at(impl_->RR_index_.at(i)).temperature;
    }
}

/**
 * @brief DriverUnitreeB1::_update_IMU_data updates the IMU-based data
 * @param state The high-level of low-level structure to store the robot data.
 */
template<typename T>
void DriverUnitreeB1::_update_IMU_data(const T &state)
{
    IMU_orientation_ =   DQ(state.imu.quaternion.at(0),
                          state.imu.quaternion.at(1),
                          state.imu.quaternion.at(2),
                          state.imu.quaternion.at(3)).normalize();

    IMU_gyroscope_ =  state.imu.gyroscope.at(0)*i_+
                      state.imu.gyroscope.at(1)*j_+
                      state.imu.gyroscope.at(2)*k_;

    IMU_accelerometer_  = state.imu.accelerometer.at(0)*i_+
                          state.imu.accelerometer.at(1)*j_+
                          state.imu.accelerometer.at(2)*k_;

    IMU_rpy_ << state.imu.rpy.at(0), state.imu.rpy.at(1), state.imu.rpy.at(2);
}

/**
 * @brief DriverUnitreeB1::_update_battery_data updates the battery data.
 * @param state The high-level or low-level structure to store the robot data.
 */
template<typename T>
void DriverUnitreeB1::_update_battery_data(const T &state)
{
    // Update the battery status. Before the first message of the robot, the state is zero.
    state_of_charge_ = state.bms.SOC;
    if (communication_established_)
        state_of_charge_received_ = true;
}



