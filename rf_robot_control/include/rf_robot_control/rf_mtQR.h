/// @file mtQR.h
///
/// @author Anais Millan Cerezo
/// @date 21.07.22
///
/// @brief
///
/// rf_mtQR.cpp
/// rf_robot_control
///
/// Created by Anais Millan Cerezo on 21.07.2022 for a project thesis at the
/// Institute of Automatic Control (IRT), Leibniz University Hannover.
///

#ifndef RF_MTQR_H
#define RF_MTQR_H

#include "geometry_msgs/PoseStamped.h"
#include "rf_command.h"
#include "rf_robot_control/rf_controller.h"
#include "rf_robot_control/rf_gripper.h"
#include "rf_robot_control/rf_lin.h"
#include "rf_robot_control/rf_mtc.h"
#include "rf_robot_control/rf_ptp.h"
#include <actionlib/client/simple_action_client.h>
#include <ros/ros.h>
#include <std_msgs/Int8.h>
#include <vector>

namespace rf
{
    /**
     * @brief Calculate transformation between End Effector (EE) and Code (i.e. QR- or flashcode)
     *
     */
    class RFMTQR : public RFCommand
    {

    private:
        /**
         * @brief Subscriber for 3D pose of the model
         *
         * The topic /visp_auto_tracker/object_position is provided by the
         * package visp_auto_tracker.
         *
         */
        ros::Subscriber position_sub;

        /**
         * @brief Subscriber for the status of the automatic tracker.
         *
         * The topic /visp_auto_tracker/status is provided by the package
         * visp_auto_tracker.
         *
         * Relevant tracker states:
         * * 1: No pattern detected.
         * * 3: Tracking pattern / pattern detected.
         * * 4: Detecting pattern in a small region around where the pattern was last seen.
         *
         */
        ros::Subscriber status_sub;

        /**
         * @brief Provides feedback from camera whether a QR-code is detected.
         *
         */
        int camera_feedback = 1;

        /**
         * @brief True for successful detect of code.
         *
         */
        bool camera_status;

        /// @name Current position of EE
        /// @{

        /**
         * @brief Current x position.
         *
         */
        double x_current = 0;

        /**
         * @brief Current y position.
         *
         */
        double y_current = 0;

        /**
         * @brief Current z position.
         *
         */
        double z_current = 0;

        /// @}

        /// @name Current orientation of EE in quaternion form.
        /// @{

        /**
         * @brief x component of orientation in quaternion form
         *
         */
        double x_quat = 0;

        /**
         * @brief y component of orientation in quaternion form
         *
         */
        double y_quat = 0;

        /**
         * @brief z component of orientation in quaternion form
         *
         */
        double z_quat = 0;

        /**
         * @brief w component of orientation in quaternion form
         *
         */
        double w_quat = 0;

        /// @}

        /**
         * @brief Translation vector from end effector (EE) to QR-code.
         *
         * Vector elements are x-, y- and z-coordinates and the homogeneous extension (1).
         *
         */
        Eigen::Matrix<double, 4, 1> EE_QR;

    public:
        /**
         * @brief Construct a new RFMTQR object.
         *
         * @param nodeHandle
         */
        RFMTQR(ros::NodeHandle &nodeHandle);

        /**
         * @brief Destroy the RFMTQR object.
         *
         */
        virtual ~RFMTQR();

        void execute() { return; }

        /**
         * @brief Callback function for pose of robot's end effector.
         *
         * @param msg PoseStamped message.
         */
        void PoseCallback(const geometry_msgs::PoseStamped::ConstPtr &msg);

        /**
         * @brief Callback function for status of the automatic tracker.
         *
         * @param status Feedback from camera whether a QR-code is detected.
         */
        void StatusCallback(const std_msgs::Int8 &status);

        /**
         * @brief Use this function to detect a QR- or flashcode.
         *
         */
        void CAMERA_REC();

        /**
         * @brief Get the camera status object.
         *
         * @return true for successful code detection.
         * @return false for no code detection.
         */
        bool get_camera_status();

        /**
         * @brief Calculates transformation from end effector (EE) to QR- or flashcode.
         *
         * Sets transformation parameters needed to move end effector (EE) to
         * detected code. Uses offset values to describe relative position of camera to end effector.
         *
         */
        void EE_T_QR();

        /**
         * @brief Get the x trans object.
         *
         * @return A double for translation along x-axis.
         */
        double get_x_trans();

        /**
         * @brief Get the y trans object.
         *
         * @return A double for translation along y-axis.
         */
        double get_y_trans();

        /**
         * @brief Get the z trans object
         *
         * @return A double for translation along z-axis.
         */
        double get_z_trans();

        /**
         * @brief Get the x rotd object
         *
         * @return A double for rotation around x-axis in degree.
         */
        double get_x_rotd();

        /**
         * @brief Get the y rotd object
         *
         * @return A double for rotation around y-axis in degree.
         */
        double get_y_rotd();

        /**
         * @brief Get the z rotd object
         *
         * @return A double for rotation around z-axis in degree.
         */
        double get_z_rotd();

        /**
         * @brief Rotation around fixed x-axis in degree.
         *
         */
        double roll_deg;

        /**
         * @brief Rotation around fixed y-axis in degree.
         *
         */
        double pitch_deg;

        /**
         * @brief Rotation around fixed z-axis in degree.
         *
         */
        double yaw_deg;

        /**
         * @brief Pose of robot's end effector.
         *
         */
        std::vector<geometry_msgs::PoseStamped::ConstPtr> pose;
    };
} // namespace rf

#endif /*rf_mtQR_h*/